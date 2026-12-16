#include "atd_monitoring/monitor.hpp"
#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <optional>
#include <stdexcept>
#include <tuple>

#include <sys/stat.h>
#include <unistd.h>

#include "atd_control/pure_pursuit.hpp"
#include "atd_control/speed_controller.hpp"
#include "atd_interfaces/msg/drive_command.hpp"
#include "atd_interfaces/msg/pico_telemetry.hpp"
#include "atd_interfaces/msg/planning_status.hpp"
#include "atd_interfaces/msg/speed_control_status.hpp"
#include "atd_interfaces/msg/tuned_speed_control_status.hpp"
#include "atd_interfaces/srv/set_speed_table.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "std_msgs/msg/string.hpp"

namespace atd_control
{
namespace
{
using Json = nlohmann::json;
using Stamp = std::int64_t;
using Clock = std::chrono::steady_clock;
using Pico = atd_interfaces::msg::PicoTelemetry;
using Joy = atd_interfaces::msg::DriveCommand;
using Plan = atd_interfaces::msg::PlanningStatus;
using Status = atd_interfaces::msg::SpeedControlStatus;
using Tuned = atd_interfaces::msg::TunedSpeedControlStatus;
using SetSpeedTable = atd_interfaces::srv::SetSpeedTable;
using String = std_msgs::msg::String;
using Gid = std::array<std::uint8_t, RMW_GID_STORAGE_SIZE>;
using Route = std::array<std::string, 4>;
using Identity = std::tuple<Route, std::string, std::uint32_t>;
namespace fs = std::filesystem;
using namespace std::chrono_literals;

template<typename T>
Stamp stamp_ns(const T & msg)
{
  return Stamp{msg.header.stamp.sec} * 1'000'000'000 + msg.header.stamp.nanosec;
}

template<typename T>
Route route(const T & msg)
{
  return {msg.map_id, msg.map_sha256, msg.hdmap_sha256, msg.line};
}

Gid sender(const rclcpp::MessageInfo & info)
{
  Gid result;
  std::copy_n(info.get_rmw_message_info().publisher_gid.data, result.size(), result.begin());
  return result;
}

template<typename T>
void append(std::deque<T> & fifo, T value)
{
  if (fifo.size() == 512) {fifo.pop_front();}
  fifo.push_back(std::move(value));
}

class TableFile
{
public:
  explicit TableFile(fs::path path) : path_(std::move(path)) {}

  bool refresh()
  {
    struct stat info{};
    Revision revision{};
    if (::stat(path_.c_str(), &info) == 0) {
      revision = {0, static_cast<Stamp>(info.st_dev), static_cast<Stamp>(info.st_ino),
        static_cast<Stamp>(info.st_size), static_cast<Stamp>(info.st_mtim.tv_sec),
        static_cast<Stamp>(info.st_mtim.tv_nsec), static_cast<Stamp>(info.st_ctim.tv_sec),
        static_cast<Stamp>(info.st_ctim.tv_nsec)};
    } else {
      revision[0] = errno;
    }
    if (revision_ == revision) {return false;}
    revision_ = revision;
    table.reset();
    try {
      if (revision[0] == ENOENT) {
        issue = "速度 FF 表が未設定です。Notebook の車両校正から表を選んでください";
        return true;
      }
      std::ifstream file(path_);
      table = SpeedTable::from_json(Json::parse(file));
      issue.clear();
    } catch (const std::exception & error) {
      issue = std::string("速度 FF 表を読み込めません（") + error.what() + "）";
    }
    return true;
  }

  SpeedTable save(const Json & doc)
  {
    auto selected = SpeedTable::from_json(doc);
    if (table == selected) {
      try {
        std::ifstream file(path_);
        if (Json::parse(file) == doc) {return selected;}
      } catch (const Json::exception &) {}
    }
    const auto parent = path_.has_parent_path() ? path_.parent_path() : fs::path(".");
    fs::create_directories(parent);
    auto pending = (parent / ".atd-speed-table-XXXXXX").string();
    int fd = ::mkstemp(pending.data());
    if (fd < 0) {throw std::runtime_error(std::strerror(errno));}
    try {
      const auto bytes = doc.dump() + '\n';
      std::size_t offset = 0;
      while (offset < bytes.size()) {
        const auto count = ::write(fd, bytes.data() + offset, bytes.size() - offset);
        if (count < 0 && errno == EINTR) {continue;}
        if (count <= 0) {throw std::runtime_error("速度 FF 表を書き込めません");}
        offset += count;
      }
      if (::fsync(fd) != 0) {throw std::runtime_error(std::strerror(errno));}
      const auto closed = ::close(fd);
      fd = -1;
      if (closed != 0) {throw std::runtime_error(std::strerror(errno));}
      fs::rename(pending, path_);
    } catch (...) {
      if (fd >= 0) {::close(fd);}
      std::error_code ignored;
      fs::remove(pending, ignored);
      throw;
    }
    revision_.reset();
    return selected;
  }

  std::optional<SpeedTable> table;
  std::string issue;
private:
  using Revision = std::array<std::int64_t, 8>;
  fs::path path_;
  std::optional<Revision> revision_;
};

struct RadioReading
{
  Stamp stamp;
  std::string path;
  std::optional<std::uint16_t> raw;
  std::string reason;
};

RadioReading radio(const Pico & msg, Stamp stamp)
{
  if (msg.header.frame_id != "pico" || msg.instance_id.empty() || msg.serial.empty()) {
    return {stamp, "unknown", {}, "Pico の座標系または接続識別子が不正です"};
  }
  if (msg.active_path > 3) {return {stamp, "unknown", {}, "Pico の操作経路が不明です"};}
  if (msg.active_path == 0) {return {stamp, "standby", {}, "Pico は待機中です"};}
  if (msg.active_path == 3) {return {stamp, "fault", {}, "Pico は異常経路を報告しています"};}
  if (!msg.power_ready || msg.fault_bits) {return {stamp, "unknown", {}, "Pico の電源または異常状態を確認してください"};}
  if (msg.active_path == 2) {return {stamp, "host", {}, "Pico が HOST 経路にあります"};}
  if (!msg.rc_valid || !msg.sbus_fresh || msg.sbus_flags > 15 || (msg.sbus_flags & 12) || msg.sbus_age_ms > 50) {
    return {stamp, "unknown", {}, "プロポの S.BUS 受信状態が無効です"};
  }
  if (msg.channels[1] > 2047) {return {stamp, "unknown", {}, "Pico の CH2 raw が不正です"};}
  return {stamp, "propo", msg.channels[1], ""};
}

struct JoyReading
{
  std::optional<double> throttle;
  bool enable{};
  std::string reason;
  bool operator==(const JoyReading & other) const
  {
    return throttle == other.throttle && enable == other.enable && reason == other.reason;
  }
};
struct JoyEvent {Stamp effective, stamp; JoyReading value;};

class JoyStream
{
public:
  std::optional<JoyEvent> observe(const Joy & msg, Stamp received)
  {
    if (received <= 0) {return std::nullopt;}
    const auto & stamp = msg.header.stamp;
    const auto source = stamp.sec >= 0 && stamp.nanosec < 1'000'000'000 ? stamp_ns(msg) : 0;
    JoyReading value;
    if (msg.source != "joy") {value.reason = "DriveCommand の入力元が Joy 以外です";}
    else if (!msg.valid) {value.reason = "DualSense の運転要求が無効です";}
    else if (!(-1. <= msg.throttle && msg.throttle <= 1.)) {
      value.reason = "DualSense の正規化スロットルまたは enable 要求が不正です";
    } else {
      value.throttle = msg.throttle;
      value.enable = msg.enable_requested;
    }
    if (value.throttle) {
      if (source <= 0 || source > received) {
        value = {{}, false, "DualSense の元入力時刻が不正です"};
      } else if (source <= watermark_) {
        if ((source == watermark_ && last_ == value) || (last_ && !last_->throttle)) {return std::nullopt;}
        value = {{}, false, "DualSense の元入力時刻が逆行または競合しています"};
      } else if (source <= invalid_at_) {return std::nullopt;}
    }
    if (source > 0 && source <= received) {watermark_ = std::max(watermark_, source);}
    if (!value.throttle) {
      invalid_at_ = std::max(invalid_at_, received);
      if (last_ == value) {return std::nullopt;}
    }
    last_ = value;
    return JoyEvent{value.throttle ? source : received, source, std::move(value)};
  }
private:
  Stamp watermark_{}, invalid_at_{};
  std::optional<JoyReading> last_;
};

class DriveFeedback
{
public:
  using Key = std::pair<std::string, std::string>;
  bool matches(const Key & key, Stamp wall, Stamp steady) const
  {
    constexpr Stamp ttl = 300'000'000;
    return route_ == key && 0 <= wall - stamp_ && wall - stamp_ < ttl &&
           0 <= steady - received_ && steady - received_ < ttl;
  }

  bool observe(const Json & data, Stamp wall, Stamp steady)
  {
    if (!data.is_object()) {route_.reset(); return false;}
    const auto session_field = data.find("session_id");
    if (session_field == data.end() || !session_field->is_string() ||
      session_field->get_ref<const std::string &>().empty())
    {
      route_.reset();
      return false;
    }
    const auto & session = session_field->get_ref<const std::string &>();
    const auto previous = route_;
    const bool continuous = previous && matches(*previous, wall, steady) && session_ == session;
    if (session_ != session) {
      session_ = session;
      stamp_ = 0;
    }
    const auto raw = data.value("stamp_ns", Json());
    const Stamp stamp = raw.is_number_integer() ? raw.get<Stamp>() : 0;
    if (stamp <= 0 || stamp > wall || wall - stamp >= 300'000'000 || stamp < stamp_) {
      route_.reset();
      return false;
    }
    std::optional<Key> route;
    const auto map = data.find("map_id"), line = data.find("line");
    if (data.value("active", Json()) == true && data.value("braking", Json()) == false &&
      map != data.end() && line != data.end() && map->is_string() && line->is_string() &&
      !map->get_ref<const std::string &>().empty() && !line->get_ref<const std::string &>().empty())
    {
      route.emplace(map->get_ref<const std::string &>(), line->get_ref<const std::string &>());
    }
    if (stamp == stamp_) {
      if (route != previous || !continuous) {route_.reset();}
      return route_.has_value();
    }
    stamp_ = stamp;
    received_ = steady;
    route_ = route;
    return continuous && route_ && previous == route_;
  }

private:
  std::string session_;
  Stamp stamp_{}, received_{};
  std::optional<Key> route_;
};

template<typename ClockT>
Stamp now_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    ClockT::now().time_since_epoch()).count();
}
}  // namespace

class SpeedMonitor : public rclcpp::Node
{
public:
  explicit SpeedMonitor(const rclcpp::NodeOptions & options)
  : Node("atd_speed_control", options)
  {
    rcl_interfaces::msg::ParameterDescriptor fixed;
    fixed.read_only = true;
    pid_.gains = {declare_parameter("speed_kp", 40., fixed), declare_parameter("speed_ki", 8., fixed),
      declare_parameter("speed_kd", 1., fixed)};
    pid_.limit = declare_parameter("max_target_speed_mps", 0., fixed);
    pid_.validate();
    tables_.emplace(declare_parameter("feedforward_path",
      std::string("/data/results/runs/vehicle/throttle_feedforward.json"), fixed));
    out_ = create_publisher<Status>("/control/speed_status", 10);
    if (declare_parameter("drive_tuning", false, fixed)) {
      if (!pid_.limit) {throw std::invalid_argument("走行設定の反映には正の低速走行上限が必要です");}
      tuned_ = create_publisher<Tuned>("/control/tuned_speed", 10);
      tuning_sub_ = create_subscription<String>(
        "/vehicle/drive_tuning", rclcpp::QoS(1).transient_local(),
        [this](String::ConstSharedPtr msg, const rclcpp::MessageInfo & info) {
          const auto gid = sender(info);
          if (std::any_of(gid.begin(), gid.end(), [](auto byte) {return byte != 0;})) {
            pending_ = std::make_pair(gid, msg->data);
            resolve();
          }
        });
    }
    pico_sub_ = create_subscription<Pico>("/vehicle/pico/telemetry", 20, [this](Pico::ConstSharedPtr msg) {
        const auto stamp = stamp_ns(*msg);
        const auto session = std::make_pair(msg->instance_id, msg->serial);
        if (pico_session_ != session || (!pico_.empty() && stamp < pico_.back().stamp)) {pico_.clear();}
        pico_session_ = session;
        if (stamp <= 0 || pico_sub_->get_publisher_count() != 1) {pico_.clear(); return;}
        if (!pico_.empty() && stamp == pico_.back().stamp) {
          pico_.back() = {stamp, "unknown", {}, "Pico の元時刻が重複しています"};
        } else {append(pico_, radio(*msg, stamp));}
      });
    joy_sub_ = create_subscription<Joy>("/teleop/command", 20,
      [this](Joy::ConstSharedPtr msg, const rclcpp::MessageInfo & info) {
        const auto received = now().nanoseconds();
        const auto gid = sender(info);
        const bool single = joy_sub_->get_publisher_count() == 1;
        if (!single || gid != joy_gid_ || received < joy_received_) {joy_.clear(); joy_stream_ = {};}
        joy_gid_ = gid;
        joy_received_ = received;
        if (single) {
          if (auto reading = joy_stream_.observe(*msg, received)) {append(joy_, std::move(*reading));}
        }
      });
    plan_sub_ = create_subscription<Plan>("/planning/status", 10,
      [this](Plan::ConstSharedPtr msg, const rclcpp::MessageInfo & info) {
        auto scope = input_metric_.receive(msg->header.stamp, info, 0, msg->valid);
        observe(std::move(msg));
      });
    input_metric_ = monitor_.add("speed_input", "receive", plan_sub_->get_topic_name());
    output_metric_ = monitor_.add("speed", "publish", out_->get_topic_name());
    if (pid_.limit) {
      drive_sub_ = create_subscription<String>("/vehicle/auto_drive/status", 10,
        [this](String::ConstSharedPtr msg, const rclcpp::MessageInfo & info) {drive(*msg, sender(info));});
    } else {
      service_ = create_service<SetSpeedTable>("/control/set_speed_table",
        [this](std::shared_ptr<SetSpeedTable::Request> req, std::shared_ptr<SetSpeedTable::Response> response) {
          set_table(*req, *response);
        });
    }
    refresh();
    timer_ = create_wall_timer(100ms, [this]() {watch();});
  }

private:
  atd_monitoring::Monitor monitor_{*this};
  atd_monitoring::Metric input_metric_, output_metric_;

  bool refresh()
  {
    next_check_ = Clock::now() + 1s;
    if (!tables_->refresh()) {return false;}
    pid_.previous.reset();
    return true;
  }

  void set_table(const SetSpeedTable::Request & req, SetSpeedTable::Response & response)
  {
    try {
      auto selected = tables_->save(Json::parse(req.table_json));
      const auto changed = refresh();
      if (changed) {after_table_change();}
      if (tables_->table != selected) {
        throw std::runtime_error(tables_->issue.empty() ? "FF 表の保存結果が他の変更と競合しました" : tables_->issue);
      }
      response.saved = true;
      response.run_id = selected.run_id;
      response.proposal_sha256 = selected.proposal;
      response.message = changed ? "速度プレビュー用の FF 表を保存し、PID を初期化しました" :
        "選択した FF 表は既に速度プレビューに適用されています";
    } catch (const std::exception & error) {
      response.message = error.what();
    }
  }

  bool from_auto_drive(const std::string & topic, const Gid & gid)
  {
    const auto graph = get_publishers_info_by_topic(topic);
    return graph.size() == 1 && graph.front().node_name() == "atd_auto_drive" &&
           graph.front().node_namespace() == "/" && graph.front().endpoint_gid() == gid;
  }

  void drive(const String & msg, const Gid & gid)
  {
    const auto single = drive_sub_->get_publisher_count() == 1;
    if (!single || drive_gid_ != gid) {
      drive_gid_.reset();
      if (single && from_auto_drive("/vehicle/auto_drive/status", gid)) {drive_gid_ = gid;}
      drive_feedback_ = {};
      pid_.previous.reset();
    }
    const auto data = drive_gid_ ? Json::parse(msg.data, nullptr, false) : Json();
    if (!drive_feedback_.observe(data, now_ns<std::chrono::system_clock>(), now_ns<Clock>())) {
      pid_.previous.reset();
    }
  }

  void resolve()
  {
    if (!pending_) {return;}
    const auto graph = get_publishers_info_by_topic("/vehicle/drive_tuning");
    if (graph.size() != 1 || graph.front().endpoint_gid() != pending_->first ||
      graph.front().node_name() == "_NODE_NAME_UNKNOWN_")
    {
      return;
    }
    const auto text = std::move(pending_->second);
    pending_.reset();
    if (graph.front().node_namespace() != "/" || graph.front().node_name() != "atd_auto_drive") {return;}
    try {
      const auto data = Json::parse(text);
      const auto & raw_stamp = data.at("stamp_ns");
      if (!raw_stamp.is_number_integer()) {throw std::invalid_argument("走行設定の時刻が不正です");}
      const auto stamp = raw_stamp.get<Stamp>();
      Route candidate = {data.at("map_id"), data.at("map_sha256"), data.at("hdmap_sha256"), data.at("line")};
      const std::regex hash("[0-9a-f]{64}");
      if (stamp <= 0 || candidate[0].empty() || !std::regex_match(candidate[1], hash) ||
        !std::regex_match(candidate[2], hash) || !known_line(candidate[3]))
      {
        throw std::invalid_argument("走行設定の時刻、地図またはラインが不正です");
      }
      if (stamp <= tuning_stamp_) {return;}
      const auto numeric = [&data](const char * name) {
        const auto & value = data.at(name);
        if (!value.is_number()) {throw std::invalid_argument(std::string("走行設定の数値が不正です: ") + name);}
        return value.get<double>();
      };
      Lookahead lateral{numeric("min_lookahead_m"), numeric("lookahead_time_s"), numeric("max_lookahead_m")};
      lateral.validate();
      SpeedPID next;
      next.limit = numeric("max_speed_mps");
      next.gains = {numeric("speed_kp"), numeric("speed_ki"), numeric("speed_kd")};
      next.validate();
      if (next.limit == 0.) {throw std::invalid_argument("正の低速走行上限が必要です");}
      line_revision_ = data.value("line_revision", std::string{});
      tuning_stamp_ = stamp;
      tuning_route_ = candidate;
      pid_ = next;
      plan_.reset();
      identity_.reset();
      watermark_.reset();
      drive_feedback_ = {};
    } catch (const std::exception & error) {
      RCLCPP_WARN(get_logger(), "%s", error.what());
    }
  }

  template<typename T>
  bool tuned_for(const T & msg) const
  {
    return tuning_route_ == route(msg) && stamp_ns(msg) > tuning_stamp_;
  }

  std::string issue() const
  {
    if (!plan_) {return "planner の速度観測を待っています";}
    if (plan_sub_->get_publisher_count() != 1) {return "planner の配信元が一つに定まりません";}
    if (!plan_->valid) {return plan_->reason.empty() ? "planner の速度観測が無効です" : plan_->reason;}
    if (plan_->header.frame_id != "map" || !known_line(plan_->line) || plan_->map_id.empty() ||
      plan_->map_sha256.empty() || plan_->hdmap_sha256.empty() || plan_->session_id.empty())
    {
      return "速度観測の座標系・地図・ラインまたは追跡区間が不正です";
    }
    if (!(std::isfinite(plan_->validity_s) && plan_->validity_s > 0.)) {return "速度観測の有効期限が不正です";}
    const auto stamp = stamp_ns(*plan_), age = now().nanoseconds() - stamp;
    const auto ttl = std::min(kMaxAgeS, plan_->validity_s);
    if (stamp <= 0 || age < -50'000'000 || age > ttl * 1e9 ||
      (watermark_ == stamp && Clock::now() - arrived_ > std::chrono::duration<double>(ttl)))
    {
      return "速度観測が古いか、元時刻が不正です";
    }
    if (watermark_ && stamp < *watermark_) {return "速度観測の元時刻が逆行しています";}
    return "";
  }

  void invalid(std::string reason)
  {
    pid_.previous.reset();
    publish(std::move(reason));
  }

  void observe(Plan::ConstSharedPtr msg)
  {
    if (tuned_ && (msg->line_revision != line_revision_ || !tuned_for(*msg))) {return;}
    auto key = std::make_tuple(route(*msg), msg->session_id, msg->epoch);
    if (identity_ != key) {
      identity_ = std::move(key);
      watermark_.reset();
      pid_.previous.reset();
    }
    plan_ = std::move(msg);
    const auto problem = issue();
    if (!problem.empty()) {invalid(problem); return;}
    const auto stamp = stamp_ns(*plan_);
    if (watermark_ == stamp) {return;}
    watermark_ = stamp;
    arrived_ = Clock::now();
    if (drive_sub_ && (drive_sub_->get_publisher_count() != 1 || !drive_feedback_.matches(
        {plan_->map_id, plan_->line}, now_ns<std::chrono::system_clock>(), now_ns<Clock>())))
    {
      pid_.previous.reset();
    }
    const auto target = pid_.limit_target(plan_->target_speed_mps);
    if (!tables_->table) {publish(tables_->issue, true); return;}
    try {
      publish("", true, pid_.update(*tables_->table, stamp, target, plan_->estimated_speed_mps));
    } catch (const std::exception & error) {
      pid_.previous.reset();
      publish(error.what(), true);
    }
  }

  void after_table_change()
  {
    const auto problem = issue();
    if (!problem.empty()) {invalid(problem); return;}
    publish(tables_->issue.empty() ? "FF 表を更新しました。次の速度観測を待っています" : tables_->issue, true);
  }

  void watch()
  {
    if (tuned_) {resolve();}
    if (!pid_.limit && Clock::now() >= next_check_ && refresh()) {after_table_change(); return;}
    const auto problem = issue();
    if (!problem.empty()) {invalid(problem);}
  }

  void add_manual(Status & status, Stamp stamp)
  {
    status.manual_source = "unknown";
    status.propo_reason = "この速度観測に対応する Pico 入力がありません";
    status.joy_reason = "この速度観測に対応する DualSense 入力がありません";
    if (pico_sub_->get_publisher_count() != 1) {
      pico_.clear();
      status.propo_reason = "Pico の配信元が一つに定まりません";
    }
    if (joy_sub_->get_publisher_count() != 1) {
      joy_.clear();
      joy_gid_.reset();
      status.joy_reason = "DualSense の運転要求の配信元が一つに定まりません";
    }
    const auto pico = std::find_if(pico_.rbegin(), pico_.rend(), [stamp](auto & p) {return p.stamp <= stamp;});
    if (pico != pico_.rend()) {
      const auto age = stamp - pico->stamp;
      if (age <= 50'000'000) {
        status.manual_source = pico->path;
        status.propo_reason = pico->reason;
        if (pico->raw) {
          status.has_propo = true;
          status.propo_raw = *pico->raw;
          status.propo_age_s = age * 1e-9;
        }
      } else {status.propo_reason = "速度観測の直前 50 ms に Pico の入力がありません";}
    }
    const auto joy = std::find_if(joy_.rbegin(), joy_.rend(), [stamp](auto & p) {return p.effective <= stamp;});
    if (joy != joy_.rend()) {
      const auto age = stamp - joy->stamp;
      if (!joy->value.throttle) {status.joy_reason = joy->value.reason;}
      else if (0 <= age && age <= 250'000'000) {
        status.has_joy = true;
        status.joy_throttle = *joy->value.throttle;
        status.joy_age_s = age * 1e-9;
        status.joy_enable_requested = joy->value.enable;
        status.joy_reason.clear();
        if (!pid_.limit && status.manual_source == "host") {status.manual_source = "host_joy";}
      } else {status.joy_reason = "速度観測の直前 250 ms に新しい DualSense 入力がありません";}
    }
  }

  void publish(std::string reason, bool observation = false, std::optional<SpeedPID::Result> result = {})
  {
    auto status = std::make_unique<Status>();
    status->valid = result.has_value();
    status->reason = std::move(reason);
    status->kp = pid_.gains[0];
    status->ki = pid_.gains[1];
    status->kd = pid_.gains[2];
    status->header.frame_id = "map";
    if (plan_) {
      status->header = plan_->header;
      status->line = plan_->line;
      status->map_id = plan_->map_id;
      status->map_sha256 = plan_->map_sha256;
      status->hdmap_sha256 = plan_->hdmap_sha256;
      status->session_id = plan_->session_id;
      status->epoch = plan_->epoch;
      if (std::isfinite(plan_->validity_s) && plan_->validity_s > 0.) {
        status->validity_s = std::min(kMaxAgeS, plan_->validity_s);
      }
    }
    if (tables_->table) {
      status->calibration_run_id = tables_->table->run_id;
      status->proposal_sha256 = tables_->table->proposal;
      status->normalized = tables_->table->normalized();
    }
    if (observation) {
      const auto target = pid_.limit_target(plan_->target_speed_mps), speed = plan_->estimated_speed_mps;
      if (std::isfinite(target - speed) && target >= 0.) {
        status->has_speeds = true;
        status->target_speed_mps = target;
        status->estimated_speed_mps = speed;
        status->speed_error_mps = target - speed;
      }
      add_manual(*status, stamp_ns(*plan_));
    } else {
      status->manual_source = "unknown";
      status->propo_reason = status->joy_reason = "対応する速度観測を待っています";
    }
    if (result) {
      const auto & table = *tables_->table;
      if (status->normalized) {
        status->feedforward_throttle = result->feedforward;
        status->p_throttle = result->p;
        status->i_throttle = result->i;
        status->d_throttle = result->d;
        status->calculated_throttle = result->output;
      }
      const double to_raw = table.direction / table.gain_scale();
      status->feedforward_raw = table.raw_for(result->feedforward);
      status->p_raw = result->p * to_raw;
      status->i_raw = result->i * to_raw;
      status->d_raw = result->d * to_raw;
      status->calculated_raw = table.raw_for(result->output);
      status->saturated = result->saturated;
    }
    std::unique_ptr<Tuned> tuned;
    if (tuned_ && tuned_for(*status)) {
      tuned = std::make_unique<Tuned>();
      tuned->tuning_stamp_ns = tuning_stamp_;
      tuned->status = *status;
      if (result) {
        tuned->planned_speed_mps = plan_->target_speed_mps;
        tuned->speed_cap_mps = pid_.limit;
        tuned->forward_output_limited = result->forward_output_limited;
      }
    }
    {
      auto scope = output_metric_.start(status->header.stamp, status->valid);
      out_->publish(std::move(status));
    }
    if (tuned) {tuned_->publish(std::move(tuned));}
  }

  SpeedPID pid_;
  std::optional<TableFile> tables_;
  Plan::ConstSharedPtr plan_;
  std::optional<Identity> identity_;
  std::optional<Stamp> watermark_;
  Clock::time_point next_check_, arrived_;
  std::deque<RadioReading> pico_;
  std::deque<JoyEvent> joy_;
  JoyStream joy_stream_;
  std::pair<std::string, std::string> pico_session_;
  std::optional<Gid> joy_gid_, drive_gid_;
  std::string line_revision_;
  Stamp joy_received_{}, tuning_stamp_{};
  DriveFeedback drive_feedback_;
  std::optional<Route> tuning_route_;
  std::optional<std::pair<Gid, std::string>> pending_;
  rclcpp::Publisher<Status>::SharedPtr out_;
  rclcpp::Publisher<Tuned>::SharedPtr tuned_;
  rclcpp::Subscription<Pico>::SharedPtr pico_sub_;
  rclcpp::Subscription<Joy>::SharedPtr joy_sub_;
  rclcpp::Subscription<Plan>::SharedPtr plan_sub_;
  rclcpp::Subscription<String>::SharedPtr drive_sub_, tuning_sub_;
  rclcpp::Service<SetSpeedTable>::SharedPtr service_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace atd_control

RCLCPP_COMPONENTS_REGISTER_NODE(atd_control::SpeedMonitor)
