#include "drone_health_monitoring/string_health_status.hpp"

#include <gtest/gtest.h>

#include "drone_health_interfaces/msg/health_status.hpp"

namespace
{
using drone_health_interfaces::msg::HealthStatus;
}

TEST(StringHealthStatus, MapsNetworkUnhealthyToError)
{
  const auto status = drone_health_monitoring::string_health_status("NETWORK_UNHEALTHY");

  EXPECT_EQ(status.status, HealthStatus::ERROR);
  EXPECT_EQ(status.reason, HealthStatus::REASON_MESSAGE_TIMEOUT);
  EXPECT_EQ(status.message, "NETWORK_UNHEALTHY");
}
