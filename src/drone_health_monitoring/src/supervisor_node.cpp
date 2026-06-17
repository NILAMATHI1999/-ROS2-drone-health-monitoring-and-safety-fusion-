#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include "drone_health_interfaces/msg/health_status.hpp"
#include "drone_health_interfaces/msg/safety_status.hpp"
#include "drone_health_interfaces/msg/supervisor_status.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"

class SupervisorNode : public rclcpp::Node
{
public:
  SupervisorNode()
  : Node("supervisor_node")
  {
    declare_parameters();
    read_parameters();
    validate_parameters();
    setup_heartbeat_qos();
    setup_communication();

    RCLCPP_INFO(get_logger(), "Supervisor node started");
  }

private:
  using HealthStatus = drone_health_interfaces::msg::HealthStatus;
  using SafetyStatus = drone_health_interfaces::msg::SafetyStatus;
  using SupervisorStatus = drone_health_interfaces::msg::SupervisorStatus;

  void declare_parameters()
  {
    declare_parameter<std::string>("safety_status_topic", "/safety/status");
    declare_parameter<std::string>("health_status_topic", "/health/status");
    declare_parameter<std::string>("supervisor_status_topic", "/supervisor/status");
    declare_parameter<std::string>("heartbeat_topic", "/supervisor/heartbeat");
    declare_parameter<std::string>("battery_percentage_topic", "/battery_percentage");

    declare_parameter<int>("evaluation_period_ms", 100);
    declare_parameter<int>("safety_status_timeout_ms", 500);
    declare_parameter<int>("health_status_timeout_ms", 1500);
    declare_parameter<double>("battery_saving_threshold_pct", 20.0);
    declare_parameter<double>("return_to_base_threshold_pct", 10.0);
    declare_parameter<double>("critical_battery_threshold_pct", 5.0);
    declare_parameter<std::vector<std::string>>(
      "required_health_topics",
      std::vector<std::string>{});

    declare_parameter<int>("heartbeat_period_ms", 500);
    declare_parameter<int>("heartbeat_deadline_ms", 700);
    declare_parameter<int>("heartbeat_liveliness_ms", 1500);
  }

  void read_parameters()
  {
    safety_status_topic_ = get_parameter("safety_status_topic").as_string();
    health_status_topic_ = get_parameter("health_status_topic").as_string();
    supervisor_status_topic_ = get_parameter("supervisor_status_topic").as_string();
    heartbeat_topic_ = get_parameter("heartbeat_topic").as_string();
    battery_percentage_topic_ = get_parameter("battery_percentage_topic").as_string();

    evaluation_period_ms_ = get_parameter("evaluation_period_ms").as_int();
    safety_status_timeout_ms_ = get_parameter("safety_status_timeout_ms").as_int();
    health_status_timeout_ms_ = get_parameter("health_status_timeout_ms").as_int();
    battery_saving_threshold_pct_ = get_parameter("battery_saving_threshold_pct").as_double();
    return_to_base_threshold_pct_ = get_parameter("return_to_base_threshold_pct").as_double();
    critical_battery_threshold_pct_ = get_parameter("critical_battery_threshold_pct").as_double();
    required_health_topics_ = get_parameter("required_health_topics").as_string_array();

    heartbeat_period_ms_ = get_parameter("heartbeat_period_ms").as_int();
    heartbeat_deadline_ms_ = get_parameter("heartbeat_deadline_ms").as_int();
    heartbeat_liveliness_ms_ = get_parameter("heartbeat_liveliness_ms").as_int();
  }

  void validate_parameters() const
  {
    if (safety_status_topic_.empty() ||
      health_status_topic_.empty() ||
      supervisor_status_topic_.empty() ||
      heartbeat_topic_.empty() ||
      battery_percentage_topic_.empty())
    {
      throw std::runtime_error("supervisor topic parameters must not be empty");
    }

    if (evaluation_period_ms_ <= 0 ||
      safety_status_timeout_ms_ <= 0 ||
      health_status_timeout_ms_ <= 0)
    {
      throw std::runtime_error("supervisor timing parameters must be greater than 0");
    }

    if (required_health_topics_.empty()) {
      throw std::runtime_error("required_health_topics must not be empty");
    }

    if (critical_battery_threshold_pct_ < 0.0 ||
      return_to_base_threshold_pct_ <= critical_battery_threshold_pct_ ||
      battery_saving_threshold_pct_ <= return_to_base_threshold_pct_)
    {
      throw std::runtime_error(
        "battery thresholds must satisfy 0 <= critical < return_to_base < saving");
    }

    if (heartbeat_period_ms_ <= 0 ||
      heartbeat_deadline_ms_ <= heartbeat_period_ms_ ||
      heartbeat_liveliness_ms_ <= heartbeat_deadline_ms_)
    {
      throw std::runtime_error(
        "heartbeat timing must satisfy period < deadline < liveliness");
    }
  }

  void setup_heartbeat_qos()
  {
    heartbeat_qos_ = rclcpp::QoS(rclcpp::KeepLast(10))
      .reliable()
      .deadline(std::chrono::milliseconds(heartbeat_deadline_ms_))
      .liveliness(RMW_QOS_POLICY_LIVELINESS_MANUAL_BY_TOPIC)
      .liveliness_lease_duration(
        std::chrono::milliseconds(heartbeat_liveliness_ms_));
  }

  void setup_communication()
  {
    safety_subscription_ = create_subscription<SafetyStatus>(
      safety_status_topic_,
      rclcpp::QoS(rclcpp::KeepLast(10)).reliable(),
      std::bind(&SupervisorNode::handle_safety_status, this, std::placeholders::_1));

    health_subscription_ = create_subscription<HealthStatus>(
      health_status_topic_,
      rclcpp::QoS(rclcpp::KeepLast(10)).reliable(),
      std::bind(&SupervisorNode::handle_health_status, this, std::placeholders::_1));

    battery_percentage_subscription_ = create_subscription<std_msgs::msg::Float32>(
      battery_percentage_topic_,
      rclcpp::QoS(rclcpp::KeepLast(10)).reliable(),
      std::bind(&SupervisorNode::handle_battery_percentage, this, std::placeholders::_1));

    supervisor_publisher_ = create_publisher<SupervisorStatus>(
      supervisor_status_topic_,
      rclcpp::QoS(rclcpp::KeepLast(10)).reliable());

    heartbeat_publisher_ = create_publisher<std_msgs::msg::String>(
      heartbeat_topic_,
      heartbeat_qos_);

    evaluation_timer_ = create_wall_timer(
      std::chrono::milliseconds(evaluation_period_ms_),
      std::bind(&SupervisorNode::evaluate_supervisor_state, this));

    heartbeat_timer_ = create_wall_timer(
      std::chrono::milliseconds(heartbeat_period_ms_),
      std::bind(&SupervisorNode::publish_heartbeat, this));
  }

  void handle_safety_status(const SafetyStatus::SharedPtr msg)
  {
    latest_safety_status_ = *msg;
    has_safety_status_ = true;
    last_safety_status_time_ = now();
  }

  void handle_health_status(const HealthStatus::SharedPtr msg)
  {
    has_health_status_ = true;
    last_health_status_time_ = now();
    latest_health_by_topic_[msg->topic_name] = *msg;
  }

  void handle_battery_percentage(const std_msgs::msg::Float32::SharedPtr msg)
  {
    latest_battery_percentage_ = msg->data;
    has_battery_percentage_ = true;
  }

  void evaluate_supervisor_state()
  {
    SupervisorStatus status;
    status.header.stamp = now();
    status.header.frame_id = "base_link";

    if (!has_safety_status_) {
      status.mode = SupervisorStatus::UNKNOWN;
      status.reason = SupervisorStatus::REASON_WAITING_FOR_SAFETY;
      status.command_allowed = false;
      status.message = "waiting for safety status";
      supervisor_publisher_->publish(status);
      return;
    }

    if (!safety_status_fresh()) {
      status.mode = SupervisorStatus::FAILSAFE;
      status.reason = SupervisorStatus::REASON_SAFETY_STATUS_STALE;
      status.command_allowed = false;
      status.message = "safety status stale";
      supervisor_publisher_->publish(status);
      return;
    }

    if (!health_status_fresh()) {
      status.mode = SupervisorStatus::FAILSAFE;
      status.reason = SupervisorStatus::REASON_HEALTH_UNSAFE;
      status.command_allowed = false;
      status.message = "health status is stale";
      supervisor_publisher_->publish(status);
      return;
    }

    if (latest_safety_status_.state == SafetyStatus::UNSAFE &&
      latest_safety_status_.reason == SafetyStatus::REASON_INSUFFICIENT_BRAKING_DISTANCE)
    {
      status.mode = SupervisorStatus::EMERGENCY_STOP;
      status.reason = SupervisorStatus::REASON_OBSTACLE_TOO_CLOSE;
      status.command_allowed = false;
      status.message = "obstacle too close for braking distance";
      supervisor_publisher_->publish(status);
      return;
    }

    std::string failed_health_message;
    if (!required_health_topics_ok(failed_health_message)) {
      status.mode = SupervisorStatus::FAILSAFE;
      status.reason = SupervisorStatus::REASON_REQUIRED_HEALTH_FAILED;
      status.command_allowed = false;
      status.message = failed_health_message;
      supervisor_publisher_->publish(status);
      return;
    }

    if (has_battery_percentage_ && latest_battery_percentage_ < critical_battery_threshold_pct_) {
      status.mode = SupervisorStatus::FAILSAFE;
      status.reason = SupervisorStatus::REASON_HEALTH_UNSAFE;
      status.command_allowed = false;
      status.message = "battery is below 5%";
    } else if (has_battery_percentage_ && latest_battery_percentage_ < return_to_base_threshold_pct_) {
      status.mode = SupervisorStatus::HOLD;
      status.reason = SupervisorStatus::REASON_NONE;
      status.command_allowed = false;
      status.message = "return to base: battery below 10%";
    } else if (has_battery_percentage_ && latest_battery_percentage_ < battery_saving_threshold_pct_) {
      status.mode = SupervisorStatus::HOLD;
      status.reason = SupervisorStatus::REASON_NONE;
      status.command_allowed = true;
      status.message = "battery saving mode: battery below 20%";
    } else if (latest_safety_status_.state == SafetyStatus::UNSAFE &&
      latest_safety_status_.reason == SafetyStatus::REASON_HEALTH_UNSAFE)
    {
      status.mode = SupervisorStatus::FAILSAFE;
      status.reason = SupervisorStatus::REASON_HEALTH_UNSAFE;
      status.command_allowed = false;
      status.message = "required system health is unsafe";
    } else if (latest_safety_status_.state == SafetyStatus::UNKNOWN &&
      latest_safety_status_.reason == SafetyStatus::REASON_INVALID_INPUT)
    {
      status.mode = SupervisorStatus::HOLD;
      status.reason = SupervisorStatus::REASON_INVALID_SAFETY_INPUT;
      status.command_allowed = false;
      status.message = "invalid safety input";
    } else if (latest_safety_status_.state == SafetyStatus::UNKNOWN) {
      status.mode = SupervisorStatus::HOLD;
      status.reason = SupervisorStatus::REASON_SAFETY_UNKNOWN;
      status.command_allowed = false;
      status.message = "safety status unknown";
    } else if (latest_safety_status_.state == SafetyStatus::SAFE) {
      status.mode = SupervisorStatus::NORMAL;
      status.reason = SupervisorStatus::REASON_NONE;
      status.command_allowed = true;
      status.message = "system normal";
    } else {
      status.mode = SupervisorStatus::HOLD;
      status.reason = SupervisorStatus::REASON_INVALID_SAFETY_INPUT;
      status.command_allowed = false;
      status.message = "unhandled safety status";
    }

    supervisor_publisher_->publish(status);
  }

  bool safety_status_fresh() const
  {
    if (!has_safety_status_) {
      return false;
    }

    const double age_s = (now() - last_safety_status_time_).seconds();
    const double timeout_s = static_cast<double>(safety_status_timeout_ms_) / 1000.0;

    return age_s <= timeout_s;
  }

  bool health_status_fresh() const
  {
    if (!has_health_status_) {
      return false;
    }

    const double age_s = (now() - last_health_status_time_).seconds();
    const double timeout_s = static_cast<double>(health_status_timeout_ms_) / 1000.0;

    return age_s <= timeout_s;
  }

  bool required_health_topics_ok(std::string & failure_message) const
  {
    int failed_count = 0;
    std::string first_failure;

    for (const auto & topic : required_health_topics_) {
      const auto item = latest_health_by_topic_.find(topic);

      if (item == latest_health_by_topic_.end()) {
        ++failed_count;

        if (first_failure.empty()) {
          first_failure = "waiting for required health topic " + topic;
        }

        continue;
      }

      const auto & health = item->second;
      if (health.status != HealthStatus::OK) {
        ++failed_count;

        if (first_failure.empty()) {
          first_failure =
            "required health failed: " + topic + " - " + health.message;
        }
      }
    }

    if (failed_count == 0) {
      return true;
    }

    if (failed_count == 1) {
      failure_message = first_failure;
    } else {
      failure_message =
        std::to_string(failed_count) + " required health topics failed";
    }

    return false;
  }

  void publish_heartbeat()
  {
    std_msgs::msg::String heartbeat;
    heartbeat.data = "supervisor_node alive";
    heartbeat_publisher_->publish(heartbeat);
    heartbeat_publisher_->assert_liveliness();
  }

  std::string safety_status_topic_;
  std::string health_status_topic_;
  std::string supervisor_status_topic_;
  std::string heartbeat_topic_;
  std::string battery_percentage_topic_;

  int evaluation_period_ms_;
  int safety_status_timeout_ms_;
  int health_status_timeout_ms_;
  double battery_saving_threshold_pct_;
  double return_to_base_threshold_pct_;
  double critical_battery_threshold_pct_;
  std::vector<std::string> required_health_topics_;

  int heartbeat_period_ms_;
  int heartbeat_deadline_ms_;
  int heartbeat_liveliness_ms_;

  bool has_safety_status_{false};
  bool has_health_status_{false};
  bool has_battery_percentage_{false};

  float latest_battery_percentage_{100.0F};
  SafetyStatus latest_safety_status_;
  std::unordered_map<std::string, HealthStatus> latest_health_by_topic_;

  rclcpp::Time last_safety_status_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_health_status_time_{0, 0, RCL_ROS_TIME};

  rclcpp::QoS heartbeat_qos_{rclcpp::KeepLast(10)};

  rclcpp::Subscription<SafetyStatus>::SharedPtr safety_subscription_;
  rclcpp::Subscription<HealthStatus>::SharedPtr health_subscription_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr battery_percentage_subscription_;

  rclcpp::Publisher<SupervisorStatus>::SharedPtr supervisor_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr heartbeat_publisher_;

  rclcpp::TimerBase::SharedPtr evaluation_timer_;
  rclcpp::TimerBase::SharedPtr heartbeat_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SupervisorNode>());
  rclcpp::shutdown();
  return 0;
}
