#ifndef DRONE_HEALTH_MONITORING_STRING_HEALTH_STATUS_HPP_
#define DRONE_HEALTH_MONITORING_STRING_HEALTH_STATUS_HPP_

#include <string>

#include "drone_health_interfaces/msg/health_status.hpp"

namespace drone_health_monitoring
{

struct StringHealthStatus
{
  uint8_t status;
  uint8_t reason;
  std::string message;
};

inline StringHealthStatus string_health_status(const std::string & value)
{
  using drone_health_interfaces::msg::HealthStatus;

  if (value == "NETWORK_UNHEALTHY") {
    return {HealthStatus::ERROR, HealthStatus::REASON_MESSAGE_TIMEOUT, value};
  }

  return {HealthStatus::OK, HealthStatus::REASON_NONE, "OK"};
}

}  // namespace drone_health_monitoring

#endif  // DRONE_HEALTH_MONITORING_STRING_HEALTH_STATUS_HPP_
