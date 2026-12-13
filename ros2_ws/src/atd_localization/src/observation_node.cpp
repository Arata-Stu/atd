#include <chrono>
#include <cstdint>
#include <functional>
#include <iostream>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "atd_interfaces/srv/pico_settings.hpp"
#include "atd_interfaces/srv/set_speed_table.hpp"
#include "isaac_ros_visual_slam_interfaces/srv/get_all_poses.hpp"
#include "isaac_ros_visual_slam_interfaces/srv/localize_in_map.hpp"
#include "nlohmann/json.hpp"
#include "rcl_interfaces/srv/describe_parameters.hpp"
#include "rcl_interfaces/srv/get_parameters.hpp"
#include "rcl_interfaces/srv/list_parameters.hpp"
#include "rcl_interfaces/srv/set_parameters_atomically.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/serialization.hpp"
#include "rosbag2_interfaces/srv/is_paused.hpp"
#include "rosbag2_interfaces/srv/resume.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace
{
using Json = nlohmann::json;

std::string hex(const uint8_t * bytes, std::size_t len)
{
  constexpr char chars[] = "0123456789abcdef";
  std::string text(len * 2, '0');
  for (std::size_t i = 0; i < len; ++i) {
    text[2 * i] = chars[bytes[i] >> 4];
    text[2 * i + 1] = chars[bytes[i] & 0x0f];
  }
  return text;
}

std::string hex(const rclcpp::SerializedMessage & msg)
{
  const auto & raw = msg.get_rcl_serialized_message();
  return hex(raw.buffer, raw.buffer_length);
}

uint8_t digit(unsigned char c)
{
  if (c >= '0' && c <= '9') {return c - '0';}
  if (c >= 'a' && c <= 'f') {return c - 'a' + 10;}
  throw std::invalid_argument("不正な CDR hex 値です");
}

rclcpp::SerializedMessage cdr(const std::string & value)
{
  if (value.size() % 2) {throw std::invalid_argument("不正な CDR hex 長です");}
  rclcpp::SerializedMessage result(value.size() / 2);
  auto & raw = result.get_rcl_serialized_message();
  raw.buffer_length = value.size() / 2;
  for (std::size_t i = 0; i < raw.buffer_length; ++i) {
    raw.buffer[i] = static_cast<uint8_t>(16 * digit(value[2 * i]) + digit(value[2 * i + 1]));
  }
  return result;
}

Json duration(const rmw_time_t & value) {return {value.sec, value.nsec};}

rmw_time_t duration(const Json & value)
{
  return {value.at(0).get<uint64_t>(), value.at(1).get<uint64_t>()};
}

Json profile(const rmw_qos_profile_t & qos)
{
  return {{"history", qos.history}, {"depth", qos.depth}, {"reliability", qos.reliability},
    {"durability", qos.durability}, {"liveliness", qos.liveliness},
    {"deadline", duration(qos.deadline)}, {"lifespan", duration(qos.lifespan)},
    {"liveliness_lease_duration", duration(qos.liveliness_lease_duration)},
    {"avoid_ros_namespace_conventions", qos.avoid_ros_namespace_conventions}};
}

rclcpp::QoS profile(const Json & value)
{
  auto qos = rmw_qos_profile_default;
  qos.history = value.at("history").get<rmw_qos_history_policy_t>();
  qos.depth = value.at("depth").get<std::size_t>();
  qos.reliability = value.at("reliability").get<rmw_qos_reliability_policy_t>();
  qos.durability = value.at("durability").get<rmw_qos_durability_policy_t>();
  qos.liveliness = value.at("liveliness").get<rmw_qos_liveliness_policy_t>();
  qos.deadline = duration(value.at("deadline"));
  qos.lifespan = duration(value.at("lifespan"));
  qos.liveliness_lease_duration = duration(value.at("liveliness_lease_duration"));
  qos.avoid_ros_namespace_conventions = value.at("avoid_ros_namespace_conventions").get<bool>();
  return rclcpp::QoS(rclcpp::QoSInitialization::from_rmw(qos), qos);
}

Json endpoints(const std::vector<rclcpp::TopicEndpointInfo> & items)
{
  auto result = Json::array();
  for (const auto & endpoint : items) {
    result.push_back({{"node_name", endpoint.node_name()}, {"node_namespace", endpoint.node_namespace()},
      {"topic_type", endpoint.topic_type()}, {"endpoint_gid", endpoint.endpoint_gid()},
      {"endpoint_type", endpoint.endpoint_type()}, {"qos_profile", profile(endpoint.qos_profile().get_rmw_qos_profile())}});
  }
  return result;
}

rclcpp::ParameterValue parameter(const Json & value)
{
  if (value.is_boolean()) {return rclcpp::ParameterValue(value.get<bool>());}
  if (value.is_number_integer()) {return rclcpp::ParameterValue(value.get<int64_t>());}
  if (value.is_number_float()) {return rclcpp::ParameterValue(value.get<double>());}
  if (value.is_string()) {return rclcpp::ParameterValue(value.get<std::string>());}
  if (value.is_array()) {
    if (value.empty() || value[0].is_string()) {
      return rclcpp::ParameterValue(value.get<std::vector<std::string>>());
    }
    if (value[0].is_boolean()) {return rclcpp::ParameterValue(value.get<std::vector<bool>>());}
    if (value[0].is_number_integer()) {return rclcpp::ParameterValue(value.get<std::vector<int64_t>>());}
    if (value[0].is_number_float()) {return rclcpp::ParameterValue(value.get<std::vector<double>>());}
  }
  throw std::invalid_argument("未対応の観測ノードパラメータです");
}

Json parameter(const rclcpp::ParameterValue & value)
{
  switch (value.get_type()) {
    case rclcpp::PARAMETER_BOOL: return value.get<bool>();
    case rclcpp::PARAMETER_INTEGER: return value.get<int64_t>();
    case rclcpp::PARAMETER_DOUBLE: return value.get<double>();
    case rclcpp::PARAMETER_STRING: return value.get<std::string>();
    case rclcpp::PARAMETER_BOOL_ARRAY: return value.get<std::vector<bool>>();
    case rclcpp::PARAMETER_INTEGER_ARRAY: return value.get<std::vector<int64_t>>();
    case rclcpp::PARAMETER_DOUBLE_ARRAY: return value.get<std::vector<double>>();
    case rclcpp::PARAMETER_STRING_ARRAY: return value.get<std::vector<std::string>>();
    default: throw std::invalid_argument("未対応の観測ノードパラメータです");
  }
}

struct Client
{
  rclcpp::ClientBase::SharedPtr handle;
  std::function<void(int64_t, const std::string &)> send;
  std::function<bool(int64_t)> cancel;
};

class ObservationNode : public rclcpp::Node
{
public:
  explicit ObservationNode(const std::string & name) : Node(name)
  {
  }

  int64_t now_ns() const {return get_clock()->now().nanoseconds();}

  Json events()
  {
    auto result = std::move(events_);
    events_ = Json::array();
    return result;
  }

  Json request(const Json & request)
  {
    const auto & op = request.at("op");
    if (op == "now") {return now_ns();}
    if (op == "qualified_name") {return get_fully_qualified_name();}
    if (op == "node_names") {return get_node_graph_interface()->get_node_names_and_namespaces();}
    if (op == "services") {return get_service_names_and_types();}
    if (op == "get_parameter") {
      return parameter(get_parameter(request.at("name").get<std::string>()).get_parameter_value());
    }
    if (op == "declare_parameter") {
      rcl_interfaces::msg::ParameterDescriptor descriptor;
      descriptor.read_only = request.value("read_only", false);
      descriptor.description = request.value("description", "");
      return parameter(declare_parameter(request.at("name").get<std::string>(),
          parameter(request.at("value")), descriptor));
    }
    if (op == "subscribe") {
      const auto id = request.at("id").get<int64_t>();
      auto callback = [this, id](const rclcpp::SerializedMessage & msg,
          const rclcpp::MessageInfo & info) {
          const auto receipt = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
          const auto & raw = info.get_rmw_message_info();
          const auto & bytes = raw.publisher_gid.data;
          events_.push_back({{"kind", "message"}, {"id", id}, {"payload", hex(msg)},
            {"info", {{"source_timestamp", raw.source_timestamp}, {"received_timestamp", raw.received_timestamp},
                {"received_monotonic_ns", receipt}, {"publication_sequence_number", raw.publication_sequence_number},
                {"reception_sequence_number", raw.reception_sequence_number},
                {"publisher_gid", {{"data", hex(bytes, sizeof(bytes))}}}}}});
        };
      subscriptions_.emplace(id, create_generic_subscription(
        request.at("topic").get<std::string>(), request.at("type").get<std::string>(),
        profile(request.at("qos")), std::move(callback)));
      return nullptr;
    }
    if (op == "unsubscribe") {return subscriptions_.erase(request.at("id").get<int64_t>());}
    if (op == "advertise") {
      publishers_.emplace(request.at("id").get<int64_t>(), create_generic_publisher(
        request.at("topic").get<std::string>(), request.at("type").get<std::string>(),
        profile(request.at("qos"))));
      return nullptr;
    }
    if (op == "unadvertise") {return publishers_.erase(request.at("id").get<int64_t>());}
    if (op == "publish") {
      publisher(request)->publish(cdr(request.at("payload").get<std::string>()));
      return nullptr;
    }
    if (op == "publisher_readers") {return publisher(request)->get_subscription_count();}
    if (op == "publisher_ack") {
      return publisher(request)->wait_for_all_acked(
        std::chrono::nanoseconds(request.at("timeout_ns").get<int64_t>()));
    }
    if (op == "subscription_writers") {
      return subscriptions_.at(request.at("id").get<int64_t>())->get_publisher_count();
    }
    if (op == "publishers") {return endpoints(get_publishers_info_by_topic(request.at("topic")));}
    if (op == "subscriptions") {return endpoints(get_subscriptions_info_by_topic(request.at("topic")));}
    if (op == "count_publishers") {return count_publishers(request.at("topic"));}
    if (op == "count_subscriptions") {return count_subscribers(request.at("topic"));}
    if (op == "count_services") {return count_services(request.at("topic"));}
    if (op == "client") {
      clients_.emplace(request.at("id").get<int64_t>(),
        make_client(request.at("topic"), request.at("type")));
      return nullptr;
    }
    if (op == "drop_client") {return clients_.erase(request.at("id").get<int64_t>());}
    if (op == "service_ready") {return client(request).handle->service_is_ready();}
    if (op == "cancel_call") {return client(request).cancel(request.at("call_id"));}
    if (op == "call") {
      client(request).send(request.at("call_id"), request.at("payload"));
      return nullptr;
    }
    throw std::invalid_argument("観測ノードの IPC 要求が不正です");
  }

private:
  const rclcpp::GenericPublisher::SharedPtr & publisher(const Json & request) const
  {
    return publishers_.at(request.at("id").get<int64_t>());
  }

  const Client & client(const Json & request) const
  {
    return clients_.at(request.at("id").get<int64_t>());
  }

  template<typename Service>
  Client make_client(const std::string & name)
  {
    auto client = create_client<Service>(name);
    auto requests = std::make_shared<std::map<int64_t, int64_t>>();
    auto call = [this, client, requests](int64_t id, const std::string & payload) {
        auto request = std::make_shared<typename Service::Request>();
        auto wire = cdr(payload);
        rclcpp::Serialization<typename Service::Request>().deserialize_message(&wire, request.get());
        const auto sent = client->async_send_request(
          request, [this, id, requests](typename rclcpp::Client<Service>::SharedFuture response) {
          requests->erase(id);
          try {
            rclcpp::SerializedMessage data;
            rclcpp::Serialization<typename Service::Response>().serialize_message(response.get().get(), &data);
            events_.push_back({{"kind", "response"}, {"id", id}, {"payload", hex(data)}});
          } catch (const std::exception & error) {
            events_.push_back({{"kind", "response"}, {"id", id}, {"error", error.what()}});
          }
        });
        requests->emplace(id, sent.request_id);
      };
    auto cancel = [client, requests](int64_t id) {
        const auto request = requests->find(id);
        if (request == requests->end()) {return false;}
        const bool removed = client->remove_pending_request(request->second);
        requests->erase(request);
        return removed;
      };
    return {client, call, cancel};
  }

  Client make_client(const std::string & name, const std::string & type)
  {
    using namespace isaac_ros_visual_slam_interfaces::srv;
    if (type == "std_srvs/srv/Trigger") {return make_client<std_srvs::srv::Trigger>(name);}
    if (type == "std_srvs/srv/SetBool") {return make_client<std_srvs::srv::SetBool>(name);}
    if (type == "rosbag2_interfaces/srv/IsPaused") {return make_client<rosbag2_interfaces::srv::IsPaused>(name);}
    if (type == "rosbag2_interfaces/srv/Resume") {return make_client<rosbag2_interfaces::srv::Resume>(name);}
    if (type == "isaac_ros_visual_slam_interfaces/srv/LocalizeInMap") {return make_client<LocalizeInMap>(name);}
    if (type == "isaac_ros_visual_slam_interfaces/srv/GetAllPoses") {return make_client<GetAllPoses>(name);}
    if (type == "atd_interfaces/srv/PicoSettings") {return make_client<atd_interfaces::srv::PicoSettings>(name);}
    if (type == "atd_interfaces/srv/SetSpeedTable") {return make_client<atd_interfaces::srv::SetSpeedTable>(name);}
    if (type == "rcl_interfaces/srv/GetParameters") {return make_client<rcl_interfaces::srv::GetParameters>(name);}
    if (type == "rcl_interfaces/srv/ListParameters") {return make_client<rcl_interfaces::srv::ListParameters>(name);}
    if (type == "rcl_interfaces/srv/DescribeParameters") {return make_client<rcl_interfaces::srv::DescribeParameters>(name);}
    if (type == "rcl_interfaces/srv/SetParametersAtomically") {
      return make_client<rcl_interfaces::srv::SetParametersAtomically>(name);
    }
    throw std::invalid_argument("未対応の ROS サービス型: " + type);
  }

  Json events_ = Json::array();
  std::map<int64_t, rclcpp::GenericSubscription::SharedPtr> subscriptions_;
  std::map<int64_t, rclcpp::GenericPublisher::SharedPtr> publishers_;
  std::map<int64_t, Client> clients_;
};
}  // namespace

int main(int argc, char ** argv)
{
  const auto args = rclcpp::init_and_remove_ros_arguments(argc, argv);
  if (args.size() != 2) {
    std::cerr << "observation_node: node name が必要です\n";
    rclcpp::shutdown();
    return 1;
  }
  auto node = std::make_shared<ObservationNode>(args[1]);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::string line;
  while (rclcpp::ok() && std::getline(std::cin, line)) {
    try {
      const auto request = Json::parse(line);
      Json result;
      if (request.at("op") == "spin") {
        const auto timeout = request.at("timeout_ns").get<int64_t>();
        if (timeout < 0 || timeout > 1000000000) {throw std::invalid_argument("観測ノードの待機時間が不正です");}
        executor.spin_once(std::chrono::nanoseconds(timeout));
        result = {{"events", node->events()}, {"now_ns", node->now_ns()}};
      } else {
        result = node->request(request);
      }
      std::cout << Json{{"value", std::move(result)}}.dump() << std::endl;
    } catch (const std::exception & error) {
      std::cout << Json{{"error", error.what()}}.dump() << std::endl;
    }
  }
  rclcpp::shutdown();
  return 0;
}
