# ROS2 Drone Health Monitoring and Safety Fusion

This project is a ROS2 Jazzy-based drone health monitoring, safety fusion, supervisor, and dashboard framework. It currently uses simulated sensor nodes, but the ROS interfaces are designed so real hardware drivers can replace the internal simulated data sources later.

Current version: v2 checkpoint.

## Current Scope

This project demonstrates:

- Simulated 2D LiDAR publishing ROS-style scan data.
- Simulated flow/velocity sensor publishing drone body-frame velocity.
- LiDAR obstacle processing to extract nearest obstacle distance.
- Health monitoring using ROS2 QoS events, heartbeat topics, and YAML configuration.
- Safety fusion using obstacle distance, velocity, braking distance, reaction distance, and health status.
- Supervisor v2 that combines safety status and health status into a final system decision.
- Web dashboard for live system, safety, command, health, and event visualization.

This is not yet connected to real drone hardware. It is a realistic ROS2 architecture simulation intended to support later real LiDAR, flow, battery, network, PX4, ArduPilot, or BMS integration.

## Environment

Tested with:

- Ubuntu 24.04
- ROS2 Jazzy
- `ament_cmake`
- C++ ROS2 nodes
- Python dashboard bridge
- HTML/CSS/JavaScript frontend

## Packages

```text
drone_health_interfaces
  Custom project messages for health, safety, and supervisor status.

drone_health_monitoring
  Simulated sensor nodes, processing nodes, health monitor, safety fusion,
  supervisor, dashboard bridge, and dashboard frontend.
```

## Main Nodes

| Node | Purpose |
|---|---|
| `simulated_lidar_driver_node` | Publishes simulated 2D LiDAR scan and heartbeat. |
| `lidar_obstacle_processor_node` | Reads `/lidar/scan` and publishes nearest obstacle distance. |
| `simulated_flow_sensor_node` | Publishes simulated drone velocity and heartbeat. |
| `health_monitor_node` | Monitors topic/node health using QoS events, heartbeat, and fallback timeout. |
| `safety_fusion_node` | Calculates safety using obstacle distance, speed, braking distance, and health. |
| `supervisor_node` | Publishes final system mode/action using safety and health status. |
| `dashboard_bridge.py` | Bridges ROS topics to the browser dashboard using HTTP/SSE. |

## Main Topics

### Sensor and Processing Topics

```text
/lidar/scan                         sensor_msgs/msg/LaserScan
/lidar/heartbeat                    std_msgs/msg/String
/lidar/nearest_obstacle             std_msgs/msg/Float32
/lidar_obstacle_processor/heartbeat std_msgs/msg/String
/vehicle/velocity                   geometry_msgs/msg/TwistStamped
/flow/heartbeat                     std_msgs/msg/String
```

### Status Topics

```text
/health/status          drone_health_interfaces/msg/HealthStatus
/safety/status          drone_health_interfaces/msg/SafetyStatus
/safety_fusion/heartbeat std_msgs/msg/String
/supervisor/status      drone_health_interfaces/msg/SupervisorStatus
/supervisor/heartbeat   std_msgs/msg/String
```

## Architecture

```text
Simulated Sensors
  LiDAR, flow velocity
        ↓
Processing
  nearest obstacle processor
        ↓
Health Monitor
  QoS events, heartbeat, topic freshness, health status
        ↓
Safety Fusion
  obstacle distance + velocity + braking clearance + health
        ↓
Supervisor v2
  final system mode/action using safety and health status
        ↓
Dashboard Bridge
  ROS to browser stream
        ↓
Web Dashboard
  operator-facing visualization only
```

The dashboard does not make safety or management decisions. It only visualizes ROS outputs. Real logic remains inside ROS nodes.

## Supervisor v2 Logic

Supervisor v2 subscribes to:

```text
/safety/status
/health/status
```

It publishes:

```text
/supervisor/status
/supervisor/heartbeat
```

Decision priority:

```text
1. No safety status received yet
   -> UNKNOWN / WAITING_FOR_SAFETY

2. Safety status stale
   -> FAILSAFE / SAFETY_STATUS_STALE

3. HealthMonitor status stale
   -> FAILSAFE / HEALTH_UNSAFE

4. Obstacle too close
   -> EMERGENCY_STOP / OBSTACLE_TOO_CLOSE

5. Required health topic failed
   -> FAILSAFE / REQUIRED_HEALTH_FAILED

6. SafetyFusion reports health unsafe
   -> FAILSAFE / HEALTH_UNSAFE

7. SafetyFusion reports invalid input
   -> HOLD / INVALID_SAFETY_INPUT

8. SafetyFusion reports unknown/waiting
   -> HOLD / SAFETY_UNKNOWN

9. SafetyFusion reports safe and required health is OK
   -> NORMAL / NONE

10. Unhandled safety status
   -> HOLD / INVALID_SAFETY_INPUT
```

Supervisor v2 checks required health topics from `config/supervisor.yaml`. If multiple required health topics fail, the supervisor status message reports the count, for example:

```text
2 required health topics failed
```

Detailed failure information remains visible in the Node Health tiles on the dashboard.

## Safety Logic

SafetyFusion calculates:

```text
braking_distance = speed^2 / (2 * max_deceleration)
reaction_distance = speed * reaction_time
required_clearance = braking_distance + reaction_distance + safety_margin
```

Decision:

```text
nearest_obstacle <= required_clearance
  -> UNSAFE / INSUFFICIENT_BRAKING_DISTANCE

nearest_obstacle > required_clearance
  -> SAFE / NONE
```

If required sensor health is bad or HealthMonitor output is stale, SafetyFusion publishes unsafe/unknown status instead of trusting stale data.

## Build

From the workspace root:

```bash
cd /home/nila/Desktop/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select drone_health_interfaces drone_health_monitoring
source install/setup.bash
```

## Run

Open separate terminals and source ROS/setup in each terminal:

```bash
cd /home/nila/Desktop/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

Run the nodes:

```bash
ros2 run drone_health_monitoring simulated_lidar_driver_node
```

```bash
ros2 run drone_health_monitoring lidar_obstacle_processor_node
```

```bash
ros2 run drone_health_monitoring simulated_flow_sensor_node
```

```bash
ros2 run drone_health_monitoring health_monitor_node --ros-args --params-file /home/nila/Desktop/ros2_ws/src/drone_health_monitoring/config/health_monitor.yaml
```

```bash
ros2 run drone_health_monitoring safety_fusion_node --ros-args --params-file /home/nila/Desktop/ros2_ws/src/drone_health_monitoring/config/safety_fusion.yaml
```

```bash
ros2 run drone_health_monitoring supervisor_node --ros-args --params-file /home/nila/Desktop/ros2_ws/src/drone_health_monitoring/config/supervisor.yaml
```

```bash
ros2 run drone_health_monitoring dashboard_bridge.py
```

Open the dashboard:

```text
http://localhost:8080
```

## Useful Topic Checks

```bash
ros2 topic echo /health/status
ros2 topic echo /safety/status
ros2 topic echo /supervisor/status
ros2 topic echo /lidar/nearest_obstacle
ros2 topic echo /vehicle/velocity
```

## Tested Behavior

Current checked behaviors include:

- All nodes running: system normal, safety safe, command allowed.
- No nodes connected: dashboard waits for data.
- Supervisor started before SafetyFusion: waiting for safety.
- Sensors not available: safety waits or supervisor blocks commands.
- LiDAR failure: required health failure.
- HealthMonitor failure: health tiles become stale and system enters failsafe.
- SafetyFusion failure: safety status stale and system enters failsafe.
- Dashboard bridge failure: browser shows dashboard disconnected.
- Obstacle too close using high safety margin: emergency stop.

Additional screenshots/tests to add before final demo:

- Flow sensor failure.
- LiDAR processor failure.
- Invalid nearest obstacle input, for example `-1.0`.
- Multiple required health topics failed.
- Recovery after failure back to normal.

## Dashboard Behavior

The dashboard shows:

- System mode and supervisor reason.
- Safety state and reason.
- Command allowed/blocked.
- Obstacle and velocity metrics.
- Node health tiles.
- Recent events.

If HealthMonitor stops publishing, health tiles become gray/stale:

```text
STALE / NO_RECENT_HEALTH_UPDATE
```

If the dashboard bridge disconnects, the browser marks the dashboard stale:

```text
DASHBOARD_DISCONNECTED
```

## Current Limitations

- Sensor nodes are simulated, not real hardware drivers.
- HealthMonitor supports a fixed set of message types currently used by the project.
- Emergency stop is not latched yet; Supervisor v2 uses current-state priority.
- No reset/acknowledge service yet.
- No runtime registration/deregistration yet.
- No lifecycle-node control yet.
- Battery and network nodes are not integrated into the main supervisor/dashboard flow yet.

## Future Work

### v3

- Emergency stop latch.
- Reset/acknowledge service.
- Maintenance mode.
- Planned deregistration.
- Optional lifecycle-node control if required.
- Cleaner automated test scripts for priority and failure cases.

### v4

- Runtime registration/deregistration.
- Battery integration using `sensor_msgs/msg/BatteryState`.
- Network monitoring integration.
- Camera and real LiDAR hardware monitoring.
- PX4/ArduPilot/BMS integration path.
- More dashboard templates for battery, network, camera, and multi-value topics.

## Notes

This project intentionally separates responsibilities:

```text
HealthMonitor = health detection
SafetyFusion = safety calculation
Supervisor = final system decision/action
Dashboard = visualization only
```

This keeps the system reusable and closer to real ROS2 robotics architecture.
