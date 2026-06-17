#!/usr/bin/env python3
import json
import mimetypes
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from drone_health_interfaces.msg import HealthStatus, SafetyStatus, SupervisorStatus
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32, Int32, String


class DashboardBridgeNode(Node):
    def __init__(self):
        super().__init__("dashboard_bridge_node")

        self.declare_parameter("web_port", 8080)
        self.web_port = self.get_parameter("web_port").value

        self.lock = threading.Lock()
        self.state = {
            "supervisor": {
                "mode": "NO_DATA",
                "reason": "NO_DATA",
                "message": "waiting for supervisor status",
                "command_allowed": False,
                "color": "yellow",
            },
            "safety": {
                "state": "NO_DATA",
                "reason": "NO_DATA",
                "color": "yellow",
                "nearest_obstacle_m": None,
                "speed_mps": None,
                "braking_distance_m": None,
                "required_clearance_m": None,
            },
            "metrics": {
                "nearest_obstacle_m": None,
                "speed_mps": None,
                "velocity_x_mps": None,
                "velocity_y_mps": None,
                "velocity_z_mps": None,
                "battery_percentage": None,
            },
            "health": {},
            "network": {
                "wifi_state": "NO DATA",
                "connected_ssid": "--",
                "link_speed_mbps": None,
                "available_ssids": [],
                "lte_operator": "--",
                "lte_rat": "--",
                "lte_rssi": "--",
                "lte_rsrp": "--",
                "lte_rsrq": "--",
                "lte_sinr": "--",
                "lte_plmn": "--",
            },
            "events": [],
            "health_stale_event_sent": False,
            "last_seen": {
                "supervisor": None,
                "safety": None,
                "health": None,
            },
        }

        velocity_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )

        self.create_subscription(HealthStatus, "/health/status", self.handle_health, 10)
        self.create_subscription(SafetyStatus, "/safety/status", self.handle_safety, 10)
        self.create_subscription(
            SupervisorStatus,
            "/supervisor/status",
            self.handle_supervisor,
            10,
        )
        self.create_subscription(Float32, "/lidar/nearest_obstacle", self.handle_nearest, 10)
        self.create_subscription(Float32, "/battery_percentage", self.handle_battery_percentage, 10)
        self.create_subscription(
            TwistStamped,
            "/vehicle/velocity",
            self.handle_velocity,
            velocity_qos,
        )
        self.create_subscription(String, "/network/wifi/state", self.handle_wifi_state, 10)
        self.create_subscription(
            String,
            "/network/wifi/connected_ssid",
            self.handle_wifi_connected_ssid,
            10,
        )
        self.create_subscription(
            Int32,
            "/network/wifi/link_speed_mbps",
            self.handle_wifi_link_speed_mbps,
            10,
        )
        self.create_subscription(
            String,
            "/network/wifi/available_ssids",
            self.handle_wifi_available_ssids,
            10,
        )
        self.create_subscription(String, "/network/lte/operator", self.handle_lte_operator, 10)
        self.create_subscription(String, "/network/lte/rat", self.handle_lte_rat, 10)
        self.create_subscription(String, "/network/lte/rssi_dbm", self.handle_lte_rssi, 10)
        self.create_subscription(String, "/network/lte/rsrp_dbm", self.handle_lte_rsrp, 10)
        self.create_subscription(String, "/network/lte/rsrq_db", self.handle_lte_rsrq, 10)
        self.create_subscription(String, "/network/lte/sinr_db", self.handle_lte_sinr, 10)
        self.create_subscription(String, "/network/lte/plmn", self.handle_lte_plmn, 10)

        self.web_root = Path(get_package_share_directory("drone_health_monitoring")) / "web"
        self.httpd = self.make_server()
        self.server_thread = threading.Thread(target=self.httpd.serve_forever, daemon=True)
        self.server_thread.start()

        self.get_logger().info(f"Dashboard available at http://localhost:{self.web_port}")

    def make_server(self):
        node = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                if self.path == "/events":
                    self.send_response(200)
                    self.send_header("Content-Type", "text/event-stream")
                    self.send_header("Cache-Control", "no-cache")
                    self.send_header("Connection", "keep-alive")
                    self.end_headers()

                    while rclpy.ok():
                        try:
                            payload = json.dumps(node.snapshot())
                            self.wfile.write(f"data: {payload}\n\n".encode("utf-8"))
                            self.wfile.flush()
                            time.sleep(0.5)
                        except (BrokenPipeError, ConnectionResetError):
                            break
                    return

                requested = self.path.split("?", 1)[0]
                if requested == "/":
                    requested = "/index.html"

                file_path = (node.web_root / requested.lstrip("/")).resolve()

                if not str(file_path).startswith(str(node.web_root.resolve())):
                    self.send_error(404)
                    return

                if not file_path.exists():
                    self.send_error(404)
                    return

                content_type = mimetypes.guess_type(file_path.name)[0]
                if content_type is None:
                    content_type = "application/octet-stream"

                self.send_response(200)
                self.send_header("Content-Type", content_type)
                self.end_headers()
                self.wfile.write(file_path.read_bytes())

            def log_message(self, format, *args):
                return

        return ThreadingHTTPServer(("0.0.0.0", int(self.web_port)), Handler)

    def snapshot(self):
        with self.lock:
            snapshot = json.loads(json.dumps(self.state))

        now = time.time()
        supervisor_seen = snapshot["last_seen"]["supervisor"]
        safety_seen = snapshot["last_seen"]["safety"]
        health_seen = snapshot["last_seen"].get("health")

        if supervisor_seen is None:
            snapshot["supervisor"] = {
                "mode": "NO DATA",
                "reason": "WAITING_FOR_SUPERVISOR",
                "message": "waiting for supervisor status",
                "command_allowed": False,
                "color": "yellow",
            }
        elif now - supervisor_seen > 1.5:
            snapshot["supervisor"] = {
                "mode": "STALE",
                "reason": "SUPERVISOR_STATUS_STALE",
                "message": "supervisor status is not updating",
                "command_allowed": False,
                "color": "red",
            }

        if safety_seen is None:
            snapshot["safety"] = {
                "state": "NO DATA",
                "reason": "WAITING_FOR_SAFETY",
                "color": "yellow",
                "nearest_obstacle_m": None,
                "speed_mps": None,
                "braking_distance_m": None,
                "required_clearance_m": None,
            }
        elif now - safety_seen > 1.5:
            snapshot["safety"] = {
                "state": "STALE",
                "reason": "SAFETY_STATUS_STALE",
                "color": "red",
                "nearest_obstacle_m": None,
                "speed_mps": None,
                "braking_distance_m": None,
                "required_clearance_m": None,
            }

        if health_seen is not None and now - health_seen > 2.0:
            for item in snapshot["health"].values():
                item["status"] = "STALE"
                item["reason"] = "NO_RECENT_HEALTH_UPDATE"
                item["message"] = "health monitor data is not updating"
                item["color"] = "gray"

            with self.lock:
                if not self.state["health_stale_event_sent"]:
                    self.add_event("HealthMonitor data stale", "gray")
                    self.state["health_stale_event_sent"] = True

        return snapshot

    def add_event(self, label, color):
        self.state["events"].insert(0, {
            "time": time.strftime("%H:%M:%S"),
            "label": label,
            "color": color,
        })
        self.state["events"] = self.state["events"][:8]

    def handle_health(self, msg):
        status = self.health_status_text(msg.status)
        reason = self.health_reason_text(msg.reason)
        color = self.health_color(msg.status)
        key = msg.topic_name or msg.node_name

        with self.lock:
            self.state["last_seen"]["health"] = time.time()
            self.state["health_stale_event_sent"] = False
            old_status = self.state["health"].get(key, {}).get("status")
            self.state["health"][key] = {
                "node_name": msg.node_name,
                "topic_name": msg.topic_name,
                "status": status,
                "reason": reason,
                "message": msg.message,
                "age_s": round(float(msg.last_update_age_s), 2),
                "color": color,
            }

            if old_status and old_status != status:
                self.add_event(f"{msg.topic_name}: {status}", color)

    def handle_safety(self, msg):
        with self.lock:
            self.state["last_seen"]["safety"] = time.time()
            self.state["safety"] = {
                "state": self.safety_state_text(msg.state),
                "reason": self.safety_reason_text(msg.reason),
                "color": self.safety_color(msg.state),
                "nearest_obstacle_m": round(float(msg.nearest_obstacle_m), 2),
                "speed_mps": round(float(msg.speed_mps), 2),
                "braking_distance_m": round(float(msg.braking_distance_m), 2),
                "required_clearance_m": round(float(msg.required_clearance_m), 2),
            }

    def handle_supervisor(self, msg):
        mode = self.supervisor_display_mode(msg)
        reason = self.supervisor_reason_text(msg.reason)
        color = self.supervisor_color(msg.mode)

        with self.lock:
            self.state["last_seen"]["supervisor"] = time.time()
            old_mode = self.state["supervisor"].get("mode")
            self.state["supervisor"] = {
                "mode": mode,
                "reason": reason,
                "message": msg.message,
                "command_allowed": bool(msg.command_allowed),
                "color": color,
            }

            if old_mode and old_mode != mode:
                self.add_event(f"Supervisor: {mode}", color)

    def handle_nearest(self, msg):
        with self.lock:
            self.state["metrics"]["nearest_obstacle_m"] = round(float(msg.data), 2)

    def handle_velocity(self, msg):
        linear = msg.twist.linear
        speed = (linear.x ** 2 + linear.y ** 2 + linear.z ** 2) ** 0.5

        with self.lock:
            self.state["metrics"]["speed_mps"] = round(float(speed), 2)
            self.state["metrics"]["velocity_x_mps"] = round(float(linear.x), 2)
            self.state["metrics"]["velocity_y_mps"] = round(float(linear.y), 2)
            self.state["metrics"]["velocity_z_mps"] = round(float(linear.z), 2)

    def handle_battery_percentage(self, msg):
        with self.lock:
            self.state["metrics"]["battery_percentage"] = round(float(msg.data), 1)

    def handle_wifi_state(self, msg):
        with self.lock:
            self.state["network"]["wifi_state"] = msg.data or "DISCONNECTED"

    def handle_wifi_connected_ssid(self, msg):
        with self.lock:
            self.state["network"]["connected_ssid"] = msg.data or "--"

    def handle_wifi_link_speed_mbps(self, msg):
        with self.lock:
            self.state["network"]["link_speed_mbps"] = int(msg.data)

    def handle_wifi_available_ssids(self, msg):
        ssids = [item.strip() for item in msg.data.split(",") if item.strip()]
        with self.lock:
            self.state["network"]["available_ssids"] = ssids

    def handle_lte_operator(self, msg):
        with self.lock:
            self.state["network"]["lte_operator"] = msg.data or "--"

    def handle_lte_rat(self, msg):
        with self.lock:
            self.state["network"]["lte_rat"] = msg.data or "--"

    def handle_lte_rssi(self, msg):
        with self.lock:
            self.state["network"]["lte_rssi"] = msg.data or "--"

    def handle_lte_rsrp(self, msg):
        with self.lock:
            self.state["network"]["lte_rsrp"] = msg.data or "--"

    def handle_lte_rsrq(self, msg):
        with self.lock:
            self.state["network"]["lte_rsrq"] = msg.data or "--"

    def handle_lte_sinr(self, msg):
        with self.lock:
            self.state["network"]["lte_sinr"] = msg.data or "--"

    def handle_lte_plmn(self, msg):
        with self.lock:
            self.state["network"]["lte_plmn"] = msg.data or "--"

    def health_status_text(self, value):
        return {
            HealthStatus.OK: "OK",
            HealthStatus.WARNING: "WARNING",
            HealthStatus.ERROR: "ERROR",
            HealthStatus.STALE: "STALE",
            HealthStatus.UNKNOWN: "UNKNOWN",
        }.get(value, f"UNKNOWN_{value}")

    def health_reason_text(self, value):
        return {
            HealthStatus.REASON_NONE: "NONE",
            HealthStatus.REASON_DEADLINE_MISSED: "DEADLINE_MISSED",
            HealthStatus.REASON_LIVELINESS_LOST: "LIVELINESS_LOST",
            HealthStatus.REASON_HEARTBEAT_TIMEOUT: "HEARTBEAT_TIMEOUT",
            HealthStatus.REASON_QOS_INCOMPATIBLE: "QOS_INCOMPATIBLE",
            HealthStatus.REASON_NODE_NOT_REGISTERED: "NODE_NOT_REGISTERED",
            HealthStatus.REASON_MESSAGE_TIMEOUT: "MESSAGE_TIMEOUT",
        }.get(value, f"UNKNOWN_{value}")

    def safety_state_text(self, value):
        return {
            SafetyStatus.SAFE: "SAFE",
            SafetyStatus.UNSAFE: "UNSAFE",
            SafetyStatus.DEGRADED: "DEGRADED",
            SafetyStatus.UNKNOWN: "UNKNOWN",
        }.get(value, f"UNKNOWN_{value}")

    def safety_reason_text(self, value):
        return {
            SafetyStatus.REASON_NONE: "NONE",
            SafetyStatus.REASON_INSUFFICIENT_BRAKING_DISTANCE: "INSUFFICIENT_BRAKING_DISTANCE",
            SafetyStatus.REASON_HEALTH_UNSAFE: "HEALTH_UNSAFE",
            SafetyStatus.REASON_INVALID_INPUT: "INVALID_INPUT",
            SafetyStatus.REASON_WAITING_FOR_INPUTS: "WAITING_FOR_INPUTS",
        }.get(value, f"UNKNOWN_{value}")

    def supervisor_mode_text(self, value):
        return {
            SupervisorStatus.NORMAL: "NORMAL",
            SupervisorStatus.HOLD: "HOLD",
            SupervisorStatus.FAILSAFE: "FAILSAFE",
            SupervisorStatus.EMERGENCY_STOP: "EMERGENCY_STOP",
            SupervisorStatus.UNKNOWN: "UNKNOWN",
        }.get(value, f"UNKNOWN_{value}")

    def supervisor_display_mode(self, msg):
        battery_modes = {
            "battery saving mode: battery below 20%": "BATTERY SAVING MODE",
            "return to base: battery below 10%": "RETURN TO BASE",
            "battery is below 5%": "BATTERY BELOW 5%",
        }
        return battery_modes.get(msg.message, self.supervisor_mode_text(msg.mode))

    def supervisor_reason_text(self, value):
        return {
            SupervisorStatus.REASON_NONE: "NONE",
            SupervisorStatus.REASON_WAITING_FOR_SAFETY: "WAITING_FOR_SAFETY",
            SupervisorStatus.REASON_SAFETY_STATUS_STALE: "SAFETY_STATUS_STALE",
            SupervisorStatus.REASON_SAFETY_UNKNOWN: "SAFETY_UNKNOWN",
            SupervisorStatus.REASON_HEALTH_UNSAFE: "HEALTH_UNSAFE",
            SupervisorStatus.REASON_OBSTACLE_TOO_CLOSE: "OBSTACLE_TOO_CLOSE",
            SupervisorStatus.REASON_INVALID_SAFETY_INPUT: "INVALID_SAFETY_INPUT",
            SupervisorStatus.REASON_REQUIRED_HEALTH_FAILED: "REQUIRED_HEALTH_FAILED",
        }.get(value, f"UNKNOWN_{value}")

    def health_color(self, status):
        if status == HealthStatus.OK:
            return "green"
        if status in (HealthStatus.UNKNOWN, HealthStatus.WARNING):
            return "yellow"
        return "red"

    def safety_color(self, state):
        if state == SafetyStatus.SAFE:
            return "green"
        if state in (SafetyStatus.UNKNOWN, SafetyStatus.DEGRADED):
            return "yellow"
        return "red"

    def supervisor_color(self, mode):
        if mode == SupervisorStatus.NORMAL:
            return "green"
        if mode in (SupervisorStatus.HOLD, SupervisorStatus.UNKNOWN):
            return "yellow"
        return "red"


def main():
    rclpy.init()
    node = DashboardBridgeNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.httpd.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
