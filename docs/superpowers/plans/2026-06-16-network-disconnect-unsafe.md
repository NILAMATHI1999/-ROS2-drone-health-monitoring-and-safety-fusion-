# Network Disconnect Unsafe Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make the dashboard safety state become unsafe when WiFi and LTE are disconnected at the same time.

**Architecture:** Keep the dashboard as a display-only client. Convert `NETWORK_UNHEALTHY` from `/network_status` into `HealthStatus::ERROR` in the health monitor, then make network health required by safety fusion and supervisor config.

**Tech Stack:** ROS 2 Jazzy, C++, ament_cmake, ament_cmake_gtest, YAML node parameters.

---

### Task 1: String Health Status Mapping

**Files:**
- Create: `src/drone_health_monitoring/include/drone_health_monitoring/string_health_status.hpp`
- Create: `src/drone_health_monitoring/test/test_string_health_status.cpp`
- Modify: `src/drone_health_monitoring/src/health_monitor_node.cpp`
- Modify: `src/drone_health_monitoring/CMakeLists.txt`
- Modify: `src/drone_health_monitoring/package.xml`

- [ ] **Step 1: Write the failing test**

```cpp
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
```

- [ ] **Step 2: Run test to verify it fails**

Run: `colcon test --packages-select drone_health_monitoring --ctest-args -R test_string_health_status --output-on-failure`

Expected: FAIL because `drone_health_monitoring/string_health_status.hpp` does not exist yet.

- [ ] **Step 3: Write minimal implementation**

Add `string_health_status.hpp` with a pure helper that returns OK for normal strings and ERROR for `NETWORK_UNHEALTHY`. Update `health_monitor_node.cpp` string subscriptions to pass `msg->data` into `handle_string_message`, and publish the helper result.

- [ ] **Step 4: Run test to verify it passes**

Run: `colcon test --packages-select drone_health_monitoring --ctest-args -R test_string_health_status --output-on-failure`

Expected: PASS.

### Task 2: Required Network Health

**Files:**
- Modify: `src/drone_health_monitoring/config/safety_fusion.yaml`
- Modify: `src/drone_health_monitoring/config/supervisor.yaml`

- [ ] **Step 1: Add network status to safety fusion required health**

```yaml
      required_health_topics:
        - /lidar/nearest_obstacle
        - /vehicle/velocity
        - /network_status
```

- [ ] **Step 2: Add network status and heartbeat to supervisor required health**

```yaml
      required_health_topics:
          - /lidar/scan
          - /lidar/heartbeat
          - /lidar/nearest_obstacle
          - /lidar_obstacle_processor/heartbeat
          - /vehicle/velocity
          - /flow/heartbeat
          - /safety_fusion/heartbeat
          - /network_status
          - /node8/heartbeat
```

- [ ] **Step 3: Build and run package tests**

Run: `colcon build --packages-select drone_health_interfaces drone_health_monitoring`

Run: `colcon test --packages-select drone_health_monitoring --ctest-args --output-on-failure`

Expected: build succeeds and tests pass.
