#pragma once

#include "atd_vehicle_interface/protocol.hpp"
#include "atd_vehicle_interface/serial.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <functional>
#include <optional>
#include <random>

#include <sys/stat.h>
#ifdef __linux__
#include <sys/sysmacros.h>
#endif

namespace atd_vehicle_interface
{
inline int64_t wall_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
}

inline int64_t steady_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

inline std::string session_id()
{
  std::random_device random;
  std::array<unsigned, 16> bytes{};
  for (auto & byte : bytes) {byte = random() & 255U;}
  bytes[6] = 0x40U | (bytes[6] & 15U);
  bytes[8] = 0x80U | (bytes[8] & 63U);
  std::string id;
  for (auto byte : bytes) {
    constexpr char digits[] = "0123456789abcdef";
    id += digits[byte >> 4U];
    id += digits[byte & 15U];
  }
  return id;
}

struct ControlReport
{
  uint32_t sequence{}, rc_steer{}, rc_throttle{}, rc_mode{}, servo{}, esc{}, vbec_mv{};
  uint32_t selector{}, path{}, fault{};
  bool operator==(const ControlReport &) const = default;
};

inline bool receiver_pulse(uint32_t value) {return value >= 1000 && value <= 2000;}

inline bool host_selected(const ControlReport & sample, bool receiverless = false)
{
  if (sample.selector != 1 || sample.fault || (sample.path != 0 && sample.path != 2)) {return false;}
  if (receiverless) {
    // Rev6 only reports HOST permission without RC pulses before its first S.BUS frame.
    return sample.rc_mode == 0 && sample.rc_steer == 0 && sample.rc_throttle == 0;
  }
  return sample.rc_mode >= 1700 && sample.rc_mode <= 2000 &&
         receiver_pulse(sample.rc_steer) && receiver_pulse(sample.rc_throttle);
}

inline ControlReport decode_control_report(std::string_view line)
{
  while (!line.empty() && line.back() == '\r') {line.remove_suffix(1);}
  const auto delimiter = line.rfind(',');
  if (delimiter == std::string_view::npos || line.size() - delimiter != 5) {
    throw std::runtime_error("Pico 状態フレームの CRC が一致しません");
  }
  const auto raw = line.substr(0, delimiter);
  uint16_t checksum{};
  const auto crc = std::from_chars(line.data() + delimiter + 1, line.data() + line.size(), checksum, 16);
  if (crc.ec != std::errc{} || crc.ptr != line.data() + line.size() || checksum != crc16(raw)) {
    throw std::runtime_error("Pico 状態フレームの CRC が一致しません");
  }
  constexpr std::string_view prefix = "JPB1,S,";
  std::array<uint32_t, 10> fields{};
  if (!raw.starts_with(prefix)) {
    throw std::runtime_error("Pico から不正な JPB1 状態フレームを受け取りました");
  }
  auto values = raw.substr(prefix.size());
  for (size_t i = 0; i < fields.size(); ++i) {
    const auto end = values.find(',');
    uint64_t value{};
    const auto item = values.substr(0, end);
    if (((end == std::string_view::npos) != (i + 1 == fields.size())) ||
      item.size() > 10 || !decimal(item, UINT32_MAX, value))
    {
      throw std::runtime_error("Pico から不正な JPB1 状態フレームを受け取りました");
    }
    fields[i] = static_cast<uint32_t>(value);
    if (end != std::string_view::npos) {values.remove_prefix(end + 1);}
  }
  if (!receiver_pulse(fields[4]) || !receiver_pulse(fields[5]) ||
    fields[6] > 65535 || fields[7] > 1 || fields[8] > 3)
  {
    throw std::runtime_error("Pico の状態値が範囲外です");
  }
  return {fields[0], fields[1], fields[2], fields[3], fields[4],
    fields[5], fields[6], fields[7], fields[8], fields[9]};
}

inline int quantize(double value)
{
  const double scaled = value * 1000.;
  // Python round() uses nearest, ties to even. Keep protocol values identical.
  const auto lower = std::floor(scaled);
  const auto fraction = scaled - lower;
  return static_cast<int>(lower + (fraction > .5 || (fraction == .5 && std::fmod(lower, 2.) != 0.) ? 1. : 0.));
}

inline std::string command_frame(uint32_t sequence, double steering, double throttle, bool enabled, bool reverse)
{
  const int request = quantize(throttle);
  const auto negative = std::max(0, -request);
  auto payload = "JPB1,C," + std::to_string(sequence) + "," + std::to_string(quantize(steering)) +
    "," + std::to_string(std::max(0, request)) + "," + std::to_string(reverse ? negative : 0) +
    "," + std::to_string(reverse ? 0 : negative) + "," + (enabled ? "3" : "1");
  char checksum[8];
  std::snprintf(checksum, sizeof(checksum), ",%04X\r\n", static_cast<unsigned>(crc16(payload)));
  return payload + checksum;
}

inline bool equal_serial(std::string_view left, std::string_view right)
{
  const auto lower = [](char c) {return c >= 'A' && c <= 'F' ? c + ('a' - 'A') : c;};
  return left.size() == right.size() && std::equal(left.begin(), left.end(), right.begin(),
      [&](char a, char b) {return lower(a) == lower(b);});
}

inline std::string identify_control_port(int fd)
{
  struct stat info{};
  if (::fstat(fd, &info) != 0 || !S_ISCHR(info.st_mode)) {
    throw std::invalid_argument("Pico Rev6 の CDC0 tty を指定してください");
  }
  const std::string key = std::to_string(major(info.st_rdev)) + ":" + std::to_string(minor(info.st_rdev));
  auto path = std::filesystem::canonical(std::filesystem::path("/sys/dev/char") / key / "device");
  std::string interface;
  for (; path != path.root_path(); path = path.parent_path()) {
    if (interface.empty()) {interface = read_attribute(path / "bInterfaceNumber");}
    const auto vendor = read_attribute(path / "idVendor");
    if (vendor.empty()) {continue;}
    const auto serial = read_attribute(path / "serial");
    if (interface == "00" && equal_serial(vendor, "cafe") && read_attribute(path / "idProduct") == "4002" &&
      read_attribute(path / "product") == "JPBB Rev6 Pico" && serial.size() == 16 &&
      std::all_of(serial.begin(), serial.end(), [](unsigned char c) {return std::isxdigit(c) != 0;}))
    {
      return serial;
    }
    break;
  }
  throw std::invalid_argument("選択したポートは JPBB Rev6 Pico の CDC0 (if00) ではありません");
}

struct BoardSample
{
  ControlReport report;
  int64_t stamp{};
  bool host{};
};

class ManualBoard
{
public:
  static constexpr int64_t kFreshNs = 150000000;
  virtual ~ManualBoard() {close();}

  void open(const std::string & port, const std::string & wanted, bool receiverless = false)
  {
    if (serial_port_.connected()) {throw std::runtime_error("CDC0 は開かれています");}
    auto path = port;
    auto target = wanted;
    if (path.empty()) {
      auto devices = discover("/sys/class/tty", "/dev", "", "", "00");
      std::erase_if(devices, [&](const auto & device) {
          return !target.empty() && !equal_serial(target, device.serial);
        });
      if (devices.size() != 1) {
        throw std::runtime_error("対象の Pico Rev6 CDC0 は " + std::to_string(devices.size()) +
              " 件です。接続または固有 ID を確認してください");
      }
      path = devices.front().path;
      target = devices.front().serial;
    }
    serial_port_.open(path, [&](int fd) {
        serial_ = identify_control_port(fd);
        if (!target.empty() && !equal_serial(serial_, target)) {
          throw std::invalid_argument("選択した CDC0 の Pico 固有 ID が一致しません");
        }
      });
    buffer_.clear();
    settings_.reset();
    sample_.reset();
    sequence_ = 0;
    receiverless_ = receiverless;
    short_write_ = false;
    phase_ = Phase::disarming;
    try {
      write(0., 0., false, false);
      received_ = sent_;
      reread_on_power_ = false;
      request_settings();
    } catch (...) {
      close();
      throw;
    }
  }

private:
  void request_settings()
  {
    settings_.reset();
    requested_at_ = steady_ns();
    constexpr std::string_view request = "STATUS\r\n";
    if (serial_port_.write(request.data(), request.size()) != static_cast<ssize_t>(request.size())) {
      throw std::runtime_error("Pico に設定確認を送信できません");
    }
  }

public:
  int straight_us(int yaml_center) const
  {
    return settings_ && settings_->pwm_limits ? settings_->servo_neutral_us : yaml_center;
  }
  int forward_min_us() const {return settings_ ? settings_->esc_min() : 1000;}

  bool connected() const {return serial_port_.connected();}
  const std::string & serial() const {return serial_;}
  const std::optional<BoardSample> & latest_report() const {return sample_;}

  virtual std::optional<BoardSample> poll()
  {
    if (!connected()) {throw std::runtime_error("Pico CDC0 が開いていません");}
    try {
      const auto now = steady_ns();
      if (!settings_ && now - requested_at_ >= kFreshNs) {
        throw std::runtime_error("Pico の操作権チャンネルとサーボ中立設定を確認できません");
      }
      if (now - received_ >= kFreshNs || (requesting() && now - sent_ >= kFreshNs)) {
        throw std::runtime_error("Pico の状態または Joy の指令が古くなりました");
      }
      std::array<char, 4096> data{};
      const auto read = serial_port_.read(data.data(), data.size(), false);
      const auto received_wall = wall_ns();
      buffer_.append(data.data(), read);
      bool lost{};
      size_t count{};
      size_t newline;
      while ((newline = buffer_.find('\n')) != std::string::npos) {
        const auto line = std::string_view(buffer_).substr(0, newline);
        if (!settings_ && line.starts_with("STATUS mode=")) {
          settings_ = parse_drive_settings(line);
          if (!settings_) {throw std::runtime_error("Pico の操作権・中立設定が範囲外です");}
          buffer_.erase(0, newline + 1);
          continue;
        }
        const auto report = decode_control_report(line);
        buffer_.erase(0, newline + 1);
        if (sample_ && report.sequence != sample_->report.sequence + uint32_t(1)) {
          throw std::runtime_error("Pico の状態シーケンスが途切れました");
        }
        received_ = steady_ns();
        // 校正可能な電圧を経たら、次の HOST 許可前に現在の RAM を再取得する。
        if (report.vbec_mv < 1000) {
          reread_on_power_ = true;
        } else if (reread_on_power_ && settings_) {
          reread_on_power_ = false;
          if (settings_->pwm_limits) {request_settings();}
        }
        const bool host = host_selected(report, receiverless_) && report.vbec_mv >= 1000 && settings_.has_value();
        sample_ = BoardSample{report, received_wall, host};
        if (++count > 3) {throw std::runtime_error("CDC0 に古い Pico 状態フレームが滞留しています");}
        lost = lost || !host;
        if (!host && requesting()) {
          if ((report.fault != 0 && report.fault != (1U << 3)) ||
              !receiver_pulse(report.rc_mode) || !receiver_pulse(report.rc_steer) ||
              !receiver_pulse(report.rc_throttle))
          {
            throw std::runtime_error("プロポの受信が無効か、Pico が異常を報告しました");
          }
          disarm();
        }
        if (phase_ == Phase::active && report.path != 2) {
          throw std::runtime_error("Pico の HOST 経路が解除されました");
        }
        if (phase_ == Phase::arming && report.path == 2) {
          if (report.servo != 1500 || report.esc != 1500) {
            throw std::runtime_error("Pico の arm 時に中立出力を確認できません");
          }
          phase_ = Phase::active;
        } else if (phase_ == Phase::disarming && report.path != 2) {
          phase_ = Phase::idle;
        }
      }
      if (buffer_.size() > 511) {throw std::runtime_error("Pico 状態フレームが長すぎます");}
      auto result = sample_;
      if (result) {result->host = result->host && !lost && settings_.has_value();}
      return result;
    } catch (...) {
      close();
      throw;
    }
  }

  bool arm()
  {
    const auto sample = poll();
    if (!settings_ || (sample && !sample->host)) {return false;}
    if (phase_ != Phase::idle || !sample || sample->report.path != 0 ||
      sample->report.servo != 1500 || sample->report.esc != 1500)
    {
      throw std::runtime_error("操作権スイッチの HOST 許可と Pico の中立待機を確認してください");
    }
    phase_ = Phase::arming;
    try {
      write(0., 0., true, false);
    } catch (...) {
      close();
      throw;
    }
    return true;
  }

  virtual bool drive(double steering, double throttle)
  {
    return drive_normalized(steering, throttle, true);
  }

  virtual void disarm()
  {
    if (connected() && requesting()) {
      write(0., 0., false, false);
      phase_ = Phase::disarming;
    }
  }

  void close() noexcept
  {
    try {
      disarm();
    } catch (const std::exception &) {
      // The Pico hardware watchdog removes HOST authority after a disconnect.
    }
    serial_port_.close();
    phase_ = Phase::idle;
    sample_.reset();
    serial_.clear();
    settings_.reset();
  }

protected:
  int esc_pulse(int milli) const {return settings_ ? settings_->esc_pulse(milli) : 1500 - milli / 2;}
  enum class Phase {idle, disarming, arming, active};
  bool requesting() const {return phase_ == Phase::arming || phase_ == Phase::active;}

  bool drive_normalized(double steering, double throttle, bool manual)
  {
    const auto sample = poll();
    if (!settings_ || (sample && !sample->host)) {return false;}
    try {
      if (phase_ != Phase::active) {throw std::runtime_error("Pico の中立 arm 確認を待っています");}
      if (!std::isfinite(steering) || std::abs(steering) > 1. ||
          !std::isfinite(throttle) || std::abs(throttle) > 1.)
      {
        throw std::invalid_argument("Joy の操舵・スロットルは −1〜1 を指定してください");
      }
      if (settings_->pwm_limits || (manual && settings_->servo_neutral_us != 1500)) {
        const int center = manual ? settings_->servo_neutral_us : 1500;
        const int pulse = std::clamp(center + quantize(steering) / 2,
          settings_->servo_min(), settings_->servo_max());
        steering = (pulse - 1500) / 500.;
      }
      write(steering, throttle, true, throttle < 0.);
    } catch (...) {
      close();
      throw;
    }
    return true;
  }

  Phase phase() const {return phase_;}
  uint32_t outgoing_sequence() const {return sequence_;}
  int64_t sent_ns() const {return sent_;}

  virtual void write(double steering, double throttle, bool enabled, bool reverse)
  {
    auto frame = command_frame(sequence_, steering, throttle, enabled, reverse);
    if (short_write_) {frame.insert(0, "\x00\n", 2);}
    const auto written = serial_port_.write(frame.data(), frame.size());
    if (written < 0) {throw std::system_error(errno, std::generic_category(), "Pico CDC0 write");}
    if (static_cast<size_t>(written) != frame.size()) {
      short_write_ = true;
      throw std::runtime_error("Pico に制御フレーム全体を書き込めませんでした");
    }
    short_write_ = false;
    ++sequence_;
    sent_ = steady_ns();
  }

private:
  Serial serial_port_;
  std::string serial_, buffer_;
  Phase phase_{Phase::idle};
  std::optional<BoardSample> sample_;
  std::optional<DriveSettings> settings_;
  int64_t received_{}, sent_{}, requested_at_{};
  bool reread_on_power_{};
  uint32_t sequence_{};
  bool short_write_{};
  bool receiverless_{};
};
}  // namespace atd_vehicle_interface
