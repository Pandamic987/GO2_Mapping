#!/usr/bin/env python3
"""
Go2 健康监控节点 — 监控关键 topic 频率，检测异常时发布告警
监控项: /scan (LiDAR), /odometry/filtered (EKF), /battery_status, /patrol/state
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Header
from sensor_msgs.msg import BatteryState, LaserScan
from nav_msgs.msg import Odometry
import json
import time


class TopicWatchdog:
    """单个 topic 心跳监控"""
    def __init__(self, name: str, max_interval: float, critical: bool = True):
        self.name = name
        self.max_interval = max_interval   # 最大允许间隔 (秒)
        self.critical = critical            # 是否为关键 topic
        self.last_seen = 0.0
        self.ok = False
        self.rate = 0.0                     # 实际频率 (Hz)

    def heartbeat(self):
        now = time.time()
        if self.last_seen > 0:
            dt = now - self.last_seen
            self.rate = 1.0 / dt if dt > 0 else 0.0
        self.last_seen = now
        self.ok = True

    def check(self, now: float) -> str:
        """返回 "ok" | "stale" | "dead" """
        if self.last_seen == 0:
            return "dead"       # 从未收到
        elapsed = now - self.last_seen
        if elapsed > self.max_interval * 3:
            return "dead"       # 超过3倍间隔 → 判定死亡
        elif elapsed > self.max_interval * 1.5:
            return "stale"      # 超过1.5倍间隔 → 判定延迟
        return "ok"


class HealthMonitor(Node):
    def __init__(self):
        super().__init__("health_monitor")

        self.declare_parameter("check_interval", 2.0)   # 检查频率 (Hz)
        self.declare_parameter("alert_cooldown", 30.0)  # 重复告警冷却 (秒)

        check_hz = self.get_parameter("check_interval").value
        self._alert_cooldown = self.get_parameter("alert_cooldown").value

        # ── 定义监控项 ──
        self.watchdogs = {
            "scan":         TopicWatchdog("/scan", 1.0, critical=True),      # 期望 5-10Hz
            "odom_filtered":TopicWatchdog("/odometry/filtered", 0.5, critical=True),  # 期望 200Hz
            "battery":      TopicWatchdog("/battery_status", 2.0, critical=False),
            "patrol_state": TopicWatchdog("/patrol/state", 5.0, critical=False),
            "imu":          TopicWatchdog("/imu", 0.5, critical=True),       # 期望 200Hz
        }

        # ── 订阅 ──
        self.create_subscription(LaserScan, "/scan", self._scan_cb, 10)
        self.create_subscription(Odometry, "/odometry/filtered", self._odom_cb, 10)
        self.create_subscription(BatteryState, "/battery_status", self._batt_cb, 10)
        self.create_subscription(String, "/patrol/state", self._state_cb, 10)
        self.create_subscription(Header, "/imu", self._imu_cb, 10)  # 仅检查 header

        # ── 发布 ──
        self.status_pub = self.create_publisher(String, "/patrol/health", 10)
        self.alert_pub = self.create_publisher(String, "/patrol/health_alert", 10)

        # ── 定时检查 ──
        self._timer = self.create_timer(1.0 / check_hz, self._check)
        self._last_alert = {}  # 每个 topic 的最后告警时间
        self._node_up = False  # 首次检查通过后置 True

        # ROS2 节点列表检查（周期性）
        self._node_check_timer = self.create_timer(30.0, self._check_nodes)

        self.get_logger().info(
            f"💓 健康监控就绪: {len(self.watchdogs)} topics @ {check_hz}Hz")

    # ═══════════════════════════════════════════════════════════════
    # 回调
    # ═══════════════════════════════════════════════════════════════

    def _scan_cb(self, msg):    self.watchdogs["scan"].heartbeat()
    def _odom_cb(self, msg):    self.watchdogs["odom_filtered"].heartbeat()
    def _batt_cb(self, msg):    self.watchdogs["battery"].heartbeat()
    def _state_cb(self, msg):   self.watchdogs["patrol_state"].heartbeat()
    def _imu_cb(self, msg):     self.watchdogs["imu"].heartbeat()

    # ═══════════════════════════════════════════════════════════════
    # 检查逻辑
    # ═══════════════════════════════════════════════════════════════

    def _check(self):
        now = time.time()
        status = {"timestamp": now, "topics": {}, "all_ok": True, "alerts": []}

        for name, wd in self.watchdogs.items():
            result = wd.check(now)
            status["topics"][name] = {
                "status": result,
                "rate_hz": round(wd.rate, 1),
                "last_seen_s": round(now - wd.last_seen, 1) if wd.last_seen > 0 else -1,
                "critical": wd.critical,
            }

            if result != "ok":
                if wd.critical:
                    status["all_ok"] = False
                # 告警冷却
                last = self._last_alert.get(name, 0)
                if now - last > self._alert_cooldown:
                    self._last_alert[name] = now
                    level = "🔴" if (wd.critical and result == "dead") else "🟡"
                    alert = f"{level} {wd.name}: {result} (rate={wd.rate:.1f}Hz)"
                    status["alerts"].append(alert)
                    self.get_logger().warn(alert)
                    self.alert_pub.publish(String(data=alert))

        # 首次全部 OK
        if not self._node_up and status["all_ok"]:
            self._node_up = True
            self.get_logger().info("✅ 所有关键 topic 正常")

        self.status_pub.publish(String(data=json.dumps(status, ensure_ascii=False)))

    def _check_nodes(self):
        """检查必要的 ROS2 节点是否存活"""
        try:
            import subprocess
            result = subprocess.run(
                ["ros2", "node", "list"], capture_output=True, text=True, timeout=5)
            nodes = result.stdout.strip().split("\n") if result.stdout else []
        except Exception:
            return  # ros2 CLI 不可用时跳过

        required = {
            "amcl": "AMCL 定位",
            "planner_server": "路径规划",
            "controller_server": "运动控制",
            "bt_navigator": "行为树导航",
            "map_server": "地图服务",
            "battery_monitor": "电池监控",
        }

        for node_name, desc in required.items():
            found = any(node_name in n for n in nodes)
            if not found:
                self.get_logger().warn(f"⚠️  缺失节点: {node_name} ({desc})", throttle_duration_sec=60)


def main():
    rclpy.init()
    node = HealthMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
