#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include "drone_health_interfaces/msg/health_status.hpp"
#include "drone_health_monitoring/string_health_status.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"

class HealthMonitorNode : public rclcpp::Node
{
public:
  HealthMonitorNode()
  : Node("health_monitor_node")
  {
    declare_base_parameters();
    read_base_parameters();
    declare_monitor_parameters();
    read_monitor_parameters();
    setup_publisher();
    setup_subscriptions();
    setup_timer();

    RCLCPP_INFO(get_logger(), "Health monitor node started");
  }

private:
  using HealthStatus = drone_health_interfaces::msg::HealthStatus;

  struct MonitorConfig
  {
    std::string id;
    std::string node_name;
    std::string topic_name;
    std::string kind;
    std::string message_type;
    std::string reliability;
    int deadline_ms;
    int liveliness_ms;
    int timeout_ms;
    bool has_liveliness;
    uint8_t current_status{HealthStatus::OK};
    uint8_t current_reason{HealthStatus::REASON_NONE};
    std::string current_message{"OK"};
    bool seen{false};
    rclcpp::Time last_update{0, 0, RCL_ROS_TIME};
    rclcpp::Time last_status_publish{0, 0, RCL_ROS_TIME};
  };

  void declare_base_parameters()
  {
    declare_parameter<int>("check_period_ms", 100);
    declare_parameter<int>("status_publish_period_ms", 1000);
    declare_parameter<std::vector<std::string>>("monitor_ids", std::vector<std::string>{});
  }

  void read_base_parameters()
  {
    check_period_ms_ = get_parameter("check_period_ms").as_int();
    status_publish_period_ms_ = get_parameter("status_publish_period_ms").as_int();
    monitor_ids_ = get_parameter("monitor_ids").as_string_array();

    if (check_period_ms_ <= 0 || status_publish_period_ms_ <= 0) {
      throw std::runtime_error("check_period_ms and status_publish_period_ms must be greater than 0");
    }

    if (monitor_ids_.empty()) {
      throw std::runtime_error("monitor_ids must not be empty");
    }
  }

  void declare_monitor_parameters()
  {
    for (const auto & id : monitor_ids_) {
      declare_parameter<std::string>(id + ".node_name", "");
      declare_parameter<std::string>(id + ".topic_name", "");
      declare_parameter<std::string>(id + ".kind", "data");
      declare_parameter<std::string>(id + ".message_type", "");
      declare_parameter<std::string>(id + ".reliability", "reliable");
      declare_parameter<int>(id + ".deadline_ms", 0);
      declare_parameter<int>(id + ".liveliness_ms", 0);
      declare_parameter<int>(id + ".timeout_ms", 0);
    }
  }

  void read_monitor_parameters()
  {
    for (const auto & id : monitor_ids_) {
      MonitorConfig config;
      config.id = id;
      config.node_name = get_parameter(id + ".node_name").as_string();
      config.topic_name = get_parameter(id + ".topic_name").as_string();
      config.kind = get_parameter(id + ".kind").as_string();
      config.message_type = get_parameter(id + ".message_type").as_string();
      config.reliability = get_parameter(id + ".reliability").as_string();
      config.deadline_ms = get_parameter(id + ".deadline_ms").as_int();
      config.liveliness_ms = get_parameter(id + ".liveliness_ms").as_int();
      config.timeout_ms = get_parameter(id + ".timeout_ms").as_int();
      config.has_liveliness = config.liveliness_ms > 0;

      validate_monitor_config(config);
      monitors_.emplace(id, config);
    }
  }

  void validate_monitor_config(const MonitorConfig & config) const
  {
    if (config.node_name.empty() || config.topic_name.empty() || config.message_type.empty()) {
      throw std::runtime_error("monitor " + config.id + " has empty required fields");
    }

    if (config.kind != "heartbeat" && config.kind != "data") {
      throw std::runtime_error("monitor " + config.id + " has invalid kind");
    }

    if (config.reliability != "reliable" && config.reliability != "best_effort") {
      throw std::runtime_error("monitor " + config.id + " has invalid reliability");
    }

   if (config.deadline_ms < 0 ||
      config.liveliness_ms < 0 ||
      config.timeout_ms <= 0)
  {
    throw std::runtime_error(
      "monitor " + config.id + " has invalid QoS/timeout values");
  }

  if (config.deadline_ms > 0 &&
      config.timeout_ms <= config.deadline_ms)
  {
    throw std::runtime_error(
      "monitor " + config.id + " timeout must be greater than deadline");
  }


    if (config.has_liveliness && config.timeout_ms <= config.liveliness_ms) {
      throw std::runtime_error("monitor " + config.id + " timeout must be greater than liveliness");
    }
  }

  rclcpp::QoS make_qos(const MonitorConfig & config) const
  {
    auto qos = rclcpp::QoS(rclcpp::KeepLast(10));

    if (config.reliability == "best_effort") {
      qos.best_effort();
    } else {
      qos.reliable();
    }

if (config.deadline_ms > 0) {
    qos.deadline(std::chrono::milliseconds(config.deadline_ms));
  }


    if (config.has_liveliness) {
      qos.liveliness(RMW_QOS_POLICY_LIVELINESS_MANUAL_BY_TOPIC)
        .liveliness_lease_duration(std::chrono::milliseconds(config.liveliness_ms));
    }

    return qos;
  }

  rclcpp::SubscriptionOptions make_subscription_options(const std::string & id)
  {
    rclcpp::SubscriptionOptions options;

    const auto & config = monitors_.at(id);

  if (config.deadline_ms > 0) {
    options.event_callbacks.deadline_callback =
      [this, id](rclcpp::QOSDeadlineRequestedInfo &) {
        publish_event_status(
          id,
          HealthStatus::STALE,
          HealthStatus::REASON_DEADLINE_MISSED,
          "deadline missed");
      };
  }

   options.event_callbacks.incompatible_qos_callback = [this, id](rclcpp::QOSRequestedIncompatibleQoSInfo &) {
      publish_event_status(id, HealthStatus::ERROR, HealthStatus::REASON_QOS_INCOMPATIBLE, "QoS incompatible");
    };


    if (config.has_liveliness) {
      options.event_callbacks.liveliness_callback = [this, id](rclcpp::QOSLivelinessChangedInfo & event) {
      if (event.not_alive_count_change > 0) {
        publish_event_status(id, HealthStatus::ERROR, HealthStatus::REASON_LIVELINESS_LOST, "liveliness lost");
        }
      };
    }

    return options;
  }

  void setup_publisher()
  {
    health_status_publisher_ = create_publisher<HealthStatus>(
      "/health/status",
      rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  }

  void setup_subscriptions()
  {
    for (const auto & id : monitor_ids_) {
      const auto & config = monitors_.at(id);
      const auto qos = make_qos(config);
      auto options = make_subscription_options(id);

      if (config.message_type == "string") {
        string_subscriptions_.push_back(create_subscription<std_msgs::msg::String>(
          config.topic_name, qos,
          [this, id](const std_msgs::msg::String::SharedPtr msg) { handle_string_message(id, msg->data); },
          options));
      } else if (config.message_type == "float32") {
        float_subscriptions_.push_back(create_subscription<std_msgs::msg::Float32>(
          config.topic_name, qos,
          [this, id](const std_msgs::msg::Float32::SharedPtr) { handle_message(id); },
          options));
      } else if (config.message_type == "twist_stamped") {
        twist_subscriptions_.push_back(create_subscription<geometry_msgs::msg::TwistStamped>(
          config.topic_name, qos,
          [this, id](const geometry_msgs::msg::TwistStamped::SharedPtr) { handle_message(id); },
          options));
      } else if (config.message_type == "laser_scan") {
        scan_subscriptions_.push_back(create_subscription<sensor_msgs::msg::LaserScan>(
          config.topic_name, qos,
          [this, id](const sensor_msgs::msg::LaserScan::SharedPtr) { handle_message(id); },
          options));
      } else {
        throw std::runtime_error("unsupported message_type for monitor " + id);
      }
    }
  }

  void setup_timer()
  {
    check_timer_ = create_wall_timer(
      std::chrono::milliseconds(check_period_ms_),
      std::bind(&HealthMonitorNode::check_fallback_timeouts, this));
  }

  void handle_message(const std::string & id)
  {
    auto & config = monitors_.at(id);
    config.current_status = HealthStatus::OK;
    config.current_reason = HealthStatus::REASON_NONE;
    config.current_message = "OK";
    update_received_monitor(config);
  }

  void handle_string_message(const std::string & id, const std::string & data)
  {
    auto & config = monitors_.at(id);
    const auto status = drone_health_monitoring::string_health_status(data);
    config.current_status = status.status;
    config.current_reason = status.reason;
    config.current_message = status.message;
    update_received_monitor(config);
  }

  void update_received_monitor(MonitorConfig & config)
  {
    config.seen = true;
    config.last_update = now();

    if (should_publish_periodic_status(config)) {
      publish_status(
        config,
        config.current_status,
        config.current_reason,
        config.current_message,
        0.0F);
      config.last_status_publish = now();
    }
  }

  void check_fallback_timeouts()
  {
    for (const auto & id : monitor_ids_) {
      auto & config = monitors_.at(id);

      if (!config.seen) {
        if (should_publish_periodic_status(config)) {
          publish_status(config, HealthStatus::UNKNOWN, HealthStatus::REASON_HEARTBEAT_TIMEOUT, "waiting for first message", 0.0F);
          config.last_status_publish = now();
        }
        continue;
      }

      const double age_s = (now() - config.last_update).seconds();
      const double timeout_s = static_cast<double>(config.timeout_ms) / 1000.0;

      if (age_s > timeout_s) {
    if (should_publish_periodic_status(config)) {
      const uint8_t reason = config.kind == "heartbeat"
        ? HealthStatus::REASON_HEARTBEAT_TIMEOUT
        : HealthStatus::REASON_MESSAGE_TIMEOUT;

      publish_status(
        config,
        HealthStatus::STALE,
        reason,
        "message timeout fallback",
        static_cast<float>(age_s));

      config.last_status_publish = now();
    }

    continue;
  }

      if (should_publish_periodic_status(config)) {
        publish_status(
          config,
          config.current_status,
          config.current_reason,
          config.current_message,
          static_cast<float>(age_s));
        config.last_status_publish = now();
      }
    }
  }

  bool should_publish_periodic_status(const MonitorConfig & config) const
  {
    if (config.last_status_publish.nanoseconds() == 0) {
      return true;
    }

    const double age_s = (now() - config.last_status_publish).seconds();
    const double period_s = static_cast<double>(status_publish_period_ms_) / 1000.0;
    return age_s >= period_s;
  }

  void publish_event_status(const std::string & id, uint8_t status, uint8_t reason, const std::string & message)
  {
    const auto & config = monitors_.at(id);
    float age_s = 0.0F;

    if (config.seen) {
      age_s = static_cast<float>((now() - config.last_update).seconds());
    }

    publish_status(config, status, reason, message, age_s);
  }

  void publish_status(
    const MonitorConfig & config,
    uint8_t status,
    uint8_t reason,
    const std::string & message,
    float last_update_age_s)
  {
    HealthStatus health;
    health.header.stamp = now();
    health.node_name = config.node_name;
    health.topic_name = config.topic_name;
    health.status = status;
    health.reason = reason;
    health.message = message;
    health.last_update_age_s = last_update_age_s;
    health_status_publisher_->publish(health);
  }

  int check_period_ms_;
  int status_publish_period_ms_;
  std::vector<std::string> monitor_ids_;
  std::unordered_map<std::string, MonitorConfig> monitors_;

  rclcpp::Publisher<HealthStatus>::SharedPtr health_status_publisher_;
  rclcpp::TimerBase::SharedPtr check_timer_;

  std::vector<rclcpp::Subscription<std_msgs::msg::String>::SharedPtr> string_subscriptions_;
  std::vector<rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr> float_subscriptions_;
  std::vector<rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr> twist_subscriptions_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr> scan_subscriptions_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<HealthMonitorNode>());
  rclcpp::shutdown();
  return 0;
}
