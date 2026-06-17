#include <array>
#include <chrono>
#include <cstdio>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include "rclcpp/executors/multi_threaded_executor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;

class NetworkMonitorNode : public rclcpp::Node
{
public:
  NetworkMonitorNode() : Node("network_monitor_node")
  {
    network_status_pub_ =
      this->create_publisher<std_msgs::msg::String>("/network_status", 10);

    network_reason_pub_ =
      this->create_publisher<std_msgs::msg::String>("/network_reason", 10);
    wifi_available_ssids_pub_ =
      this->create_publisher<std_msgs::msg::String>("/network/wifi/available_ssids", 10);
    wifi_connected_ssid_pub_ =
      this->create_publisher<std_msgs::msg::String>("/network/wifi/connected_ssid", 10);
    wifi_link_speed_mbps_pub_ =
      this->create_publisher<std_msgs::msg::Int32>("/network/wifi/link_speed_mbps", 10);
    wifi_state_pub_ =
      this->create_publisher<std_msgs::msg::String>("/network/wifi/state", 10);
    lte_operator_pub_ =
      this->create_publisher<std_msgs::msg::String>("/network/lte/operator", 10);
    lte_rat_pub_ =
      this->create_publisher<std_msgs::msg::String>("/network/lte/rat", 10);
    lte_rssi_pub_ =
      this->create_publisher<std_msgs::msg::String>("/network/lte/rssi_dbm", 10);
    lte_rsrp_pub_ =
      this->create_publisher<std_msgs::msg::String>("/network/lte/rsrp_dbm", 10);
    lte_rsrq_pub_ =
      this->create_publisher<std_msgs::msg::String>("/network/lte/rsrq_db", 10);
    lte_sinr_pub_ =
      this->create_publisher<std_msgs::msg::String>("/network/lte/sinr_db", 10);
    lte_plmn_pub_ =
      this->create_publisher<std_msgs::msg::String>("/network/lte/plmn", 10);

    auto heartbeat_qos = rclcpp::QoS(rclcpp::KeepLast(10));
    heartbeat_qos.reliable();
    heartbeat_qos.deadline(5000ms);
    heartbeat_qos.liveliness(RMW_QOS_POLICY_LIVELINESS_MANUAL_BY_TOPIC);
    heartbeat_qos.liveliness_lease_duration(8000ms);

    heartbeat_pub_ =
      this->create_publisher<std_msgs::msg::String>("/network/heartbeat", heartbeat_qos);

    cached_state_ = get_real_network_state();

    poll_callback_group_ =
      this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    publish_callback_group_ =
      this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    poll_timer_ = this->create_wall_timer(
      1000ms,
      std::bind(&NetworkMonitorNode::poll_network_state, this),
      poll_callback_group_);

    publish_timer_ = this->create_wall_timer(
      400ms,
      std::bind(&NetworkMonitorNode::publish_cached_state, this),
      publish_callback_group_);

    RCLCPP_INFO(this->get_logger(), "Network Monitor node started");
  }

private:
  struct NetworkDevice
  {
    std::string device;
    std::string type;
    std::string state;
    std::string connection;
  };

  struct NetworkState
  {
    std::string wifi;
    std::string lte;
    std::string active;
    std::string status;
    std::string wifi_available_ssids;
    std::string wifi_connected_ssid;
    std::string wifi_state;
    int wifi_link_speed_mbps{-1};
    std::string lte_operator;
    std::string lte_rat;
    std::string lte_rssi;
    std::string lte_rsrp;
    std::string lte_rsrq;
    std::string lte_sinr;
    std::string lte_plmn;
  };

  void poll_network_state()
  {
    const NetworkState latest_state = get_real_network_state();

    std::string cached_status;
    {
      std::lock_guard<std::mutex> lock(cached_state_mutex_);
      cached_status = cached_state_.status;
    }

    if (latest_state.status == "NETWORK_UNHEALTHY" &&
      cached_status != "NETWORK_UNHEALTHY")
    {
      ++consecutive_unhealthy_polls_;
      if (consecutive_unhealthy_polls_ < 2) {
        return;
      }
    } else {
      consecutive_unhealthy_polls_ = 0;
    }

    {
      std::lock_guard<std::mutex> lock(cached_state_mutex_);
      cached_state_ = latest_state;
    }
  }

  void publish_cached_state()
  {
    std_msgs::msg::String status_msg;
    std_msgs::msg::String reason_msg;
    std_msgs::msg::String heartbeat_msg;
    std_msgs::msg::String wifi_available_ssids_msg;
    std_msgs::msg::String wifi_connected_ssid_msg;
    std_msgs::msg::Int32 wifi_link_speed_mbps_msg;
    std_msgs::msg::String wifi_state_msg;
    std_msgs::msg::String lte_operator_msg;
    std_msgs::msg::String lte_rat_msg;
    std_msgs::msg::String lte_rssi_msg;
    std_msgs::msg::String lte_rsrp_msg;
    std_msgs::msg::String lte_rsrq_msg;
    std_msgs::msg::String lte_sinr_msg;
    std_msgs::msg::String lte_plmn_msg;

    NetworkState state;
    {
      std::lock_guard<std::mutex> lock(cached_state_mutex_);
      state = cached_state_;
    }

    status_msg.data = state.status;

    reason_msg.data =
      "WIFI=" + state.wifi +
      ",LTE=" + state.lte +
      ",ACTIVE_CONNECTION=" + state.active;

    heartbeat_msg.data = "network_monitor_node alive";
    wifi_available_ssids_msg.data = state.wifi_available_ssids;
    wifi_connected_ssid_msg.data = state.wifi_connected_ssid;
    wifi_link_speed_mbps_msg.data = state.wifi_link_speed_mbps;
    wifi_state_msg.data = state.wifi_state;
    lte_operator_msg.data = state.lte_operator;
    lte_rat_msg.data = state.lte_rat;
    lte_rssi_msg.data = state.lte_rssi;
    lte_rsrp_msg.data = state.lte_rsrp;
    lte_rsrq_msg.data = state.lte_rsrq;
    lte_sinr_msg.data = state.lte_sinr;
    lte_plmn_msg.data = state.lte_plmn;

    network_status_pub_->publish(status_msg);
    network_reason_pub_->publish(reason_msg);
    wifi_available_ssids_pub_->publish(wifi_available_ssids_msg);
    wifi_connected_ssid_pub_->publish(wifi_connected_ssid_msg);
    wifi_link_speed_mbps_pub_->publish(wifi_link_speed_mbps_msg);
    wifi_state_pub_->publish(wifi_state_msg);
    lte_operator_pub_->publish(lte_operator_msg);
    lte_rat_pub_->publish(lte_rat_msg);
    lte_rssi_pub_->publish(lte_rssi_msg);
    lte_rsrp_pub_->publish(lte_rsrp_msg);
    lte_rsrq_pub_->publish(lte_rsrq_msg);
    lte_sinr_pub_->publish(lte_sinr_msg);
    lte_plmn_pub_->publish(lte_plmn_msg);
    heartbeat_pub_->publish(heartbeat_msg);

    if (!heartbeat_pub_->assert_liveliness()) {
      RCLCPP_WARN(this->get_logger(), "Failed to assert network monitor liveliness");
    }

    RCLCPP_INFO(
      this->get_logger(),
      "Network=%s | %s",
      status_msg.data.c_str(),
      reason_msg.data.c_str());
  }

  NetworkState get_real_network_state()
  {
    const std::vector<NetworkDevice> devices = read_network_devices();
    const NetworkDevice wifi = find_device(devices, wifi_interface_);
    const NetworkDevice lte = find_device(devices, lte_interface_);

    const bool wifi_connected = is_connected(wifi);
    const bool lte_connected = is_connected(lte);

    NetworkState state;
    state.wifi = describe_link(wifi, "Wi-Fi");
    state.lte = describe_link(lte, "LTE");
    add_wifi_details(state);
    add_lte_details(state);

    if (wifi_connected) {
      state.active = "WIFI";
      state.status = "NETWORK_HEALTHY";
      return state;
    }

    if (lte_connected) {
      state.active = "LTE";
      state.status = "NETWORK_BACKUP";
      return state;
    }

    state.active = "NONE";
    state.status = "NETWORK_UNHEALTHY";
    return state;
  }

  void add_wifi_details(NetworkState & state)
  {
    const std::string output = run_command(
      "nmcli -t -f ACTIVE,SSID,RATE,SECURITY dev wifi");

    std::stringstream stream(output);
    std::string line;
    bool first_ssid = true;

    state.wifi_state = "DISCONNECTED";
    state.wifi_connected_ssid = "";
    state.wifi_link_speed_mbps = -1;
    state.wifi_available_ssids = "";

    while (std::getline(stream, line)) {
      if (line.empty()) {
        continue;
      }

      std::stringstream line_stream(line);
      std::string active;
      std::string ssid;
      std::string rate;
      std::string security;

      std::getline(line_stream, active, ':');
      std::getline(line_stream, ssid, ':');
      std::getline(line_stream, rate, ':');
      std::getline(line_stream, security);

      if (!ssid.empty()) {
        if (!first_ssid) {
          state.wifi_available_ssids += ", ";
        }
        state.wifi_available_ssids += ssid;
        first_ssid = false;
      }

      if (active == "yes") {
        state.wifi_state = "CONNECTED";
        state.wifi_connected_ssid = ssid;
        try {
          state.wifi_link_speed_mbps = std::stoi(rate);
        } catch (const std::exception &) {
          state.wifi_link_speed_mbps = -1;
        }
      }
    }
  }

  void add_lte_details(NetworkState & state)
  {
    const std::string signal = run_command(
      "curl --connect-timeout 0.3 --max-time 0.8 -s http://192.168.8.1/api/device/signal",
      false);
    const std::string plmn = run_command(
      "curl --connect-timeout 0.3 --max-time 0.8 -s http://192.168.8.1/api/net/current-plmn",
      false);

    state.lte_operator = xml_value(plmn, "FullName");
    state.lte_plmn = xml_value(plmn, "Numeric");
    state.lte_rat = rat_text(xml_value(plmn, "Rat"));
    state.lte_rssi = xml_value(signal, "rssi");
    state.lte_rsrp = xml_value(signal, "rsrp");
    state.lte_rsrq = xml_value(signal, "rsrq");
    state.lte_sinr = xml_value(signal, "sinr");

    if (state.lte_operator.empty()) {
      state.lte_operator = "--";
    }
    if (state.lte_rat.empty()) {
      state.lte_rat = "--";
    }
    if (state.lte_plmn.empty()) {
      state.lte_plmn = "--";
    }
  }

  std::string xml_value(const std::string & xml, const std::string & tag) const
  {
    const std::string open = "<" + tag + ">";
    const std::string close = "</" + tag + ">";
    const auto start = xml.find(open);
    if (start == std::string::npos) {
      return "";
    }
    const auto value_start = start + open.size();
    const auto end = xml.find(close, value_start);
    if (end == std::string::npos) {
      return "";
    }
    return xml.substr(value_start, end - value_start);
  }

  std::string rat_text(const std::string & rat) const
  {
    if (rat == "7") {
      return "LTE/4G";
    }
    if (rat.empty()) {
      return "";
    }
    return "RAT " + rat;
  }

  std::vector<NetworkDevice> read_network_devices()
  {
    const std::string output = run_command(
      "nmcli -t -f DEVICE,TYPE,STATE,CONNECTION device status");

    std::vector<NetworkDevice> devices;
    std::stringstream stream(output);
    std::string line;

    while (std::getline(stream, line)) {
      if (line.empty()) {
        continue;
      }

      NetworkDevice device;
      std::stringstream line_stream(line);

      std::getline(line_stream, device.device, ':');
      std::getline(line_stream, device.type, ':');
      std::getline(line_stream, device.state, ':');
      std::getline(line_stream, device.connection);

      devices.push_back(device);
    }

    return devices;
  }

  NetworkDevice find_device(
    const std::vector<NetworkDevice> & devices,
    const std::string & interface_name)
  {
    for (const auto & device : devices) {
      if (device.device == interface_name) {
        return device;
      }
    }

    return {interface_name, "unknown", "missing", "--"};
  }

  bool is_connected(const NetworkDevice & device)
  {
    return device.state == "connected" || device.state.rfind("connected ", 0) == 0;
  }

  std::string describe_link(const NetworkDevice & device, const std::string & label)
  {
    if (!is_connected(device)) {
      return "DISCONNECTED";
    }

    if (device.connection.empty() || device.connection == "--") {
      return "CONNECTED:" + label;
    }

    return "CONNECTED:" + device.connection;
  }

  std::string run_command(const std::string & command, const bool warn_on_failure = true)
  {
    std::array<char, 256> buffer{};
    std::string result;

    FILE * pipe = popen(command.c_str(), "r");
    if (pipe == nullptr) {
      RCLCPP_WARN(this->get_logger(), "Failed to run command: %s", command.c_str());
      return result;
    }

    while (fgets(buffer.data(), static_cast<int>(buffer.size()), pipe) != nullptr) {
      result += buffer.data();
    }

    const int exit_code = pclose(pipe);
    if (exit_code != 0 && warn_on_failure) {
      RCLCPP_WARN(
        this->get_logger(),
        "Command failed with code %d: %s",
        exit_code,
        command.c_str());
    }

    return result;
  }

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr network_status_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr network_reason_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr wifi_available_ssids_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr wifi_connected_ssid_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr wifi_link_speed_mbps_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr wifi_state_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr lte_operator_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr lte_rat_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr lte_rssi_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr lte_rsrp_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr lte_rsrq_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr lte_sinr_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr lte_plmn_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr heartbeat_pub_;

  rclcpp::CallbackGroup::SharedPtr poll_callback_group_;
  rclcpp::CallbackGroup::SharedPtr publish_callback_group_;
  rclcpp::TimerBase::SharedPtr poll_timer_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
  NetworkState cached_state_;
  std::mutex cached_state_mutex_;
  int consecutive_unhealthy_polls_{0};

  const std::string wifi_interface_ = "wlo1";
  const std::string lte_interface_ = "enx001e101f0000";
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::executors::MultiThreadedExecutor executor;
  const auto node = std::make_shared<NetworkMonitorNode>();
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
