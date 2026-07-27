#!/usr/bin/env python3
"""
Go2 巡逻日志节点 — 结构化 JSON-lines 日志，支持日报轮转
记录: 状态变化、路点到达、电池、垃圾检测、异常事件
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String
import json
import os
import time
from datetime import datetime, timedelta


class PatrolLogger(Node):
    def __init__(self):
        super().__init__("patrol_logger")

        self.declare_parameter("log_dir", os.path.expanduser("~/go2_patrol_logs"))
        self.declare_parameter("max_days", 30)  # 日志保留天数

        self.log_dir = self.get_parameter("log_dir").value
        self.max_days = self.get_parameter("max_days").value
        os.makedirs(self.log_dir, exist_ok=True)

        # ── 订阅所有需要记录的话题 ──
        self.create_subscription(String, "/patrol/state", self.state_cb, 10)
        self.create_subscription(String, "/patrol/stats", self.stats_cb, 10)
        self.create_subscription(BatteryState, "/battery_status", self.battery_cb, 10)
        self.create_subscription(String, "/detection/alert", self.alert_cb, 10)
        self.create_subscription(String, "/battery/warning", self.warning_cb, 10)

        # ── 日志文件 ──
        self._log_file = None
        self._log_date = ""
        self._last_battery_log = 0.0  # 节流电池日志

        # 启动时写入 session header
        self._open_log()
        self._write({
            "type": "session_start",
            "timestamp": datetime.now().isoformat(),
            "node": "patrol_logger",
        })

        # 定时清理旧日志
        self._cleanup_timer = self.create_timer(3600.0, self._cleanup_old_logs)

        # 每日轮转检查
        self._rotate_timer = self.create_timer(60.0, self._check_rotation)

        # 心跳 (确认 logger 存活)
        self._heartbeat_timer = self.create_timer(300.0, self._heartbeat)

        self.get_logger().info(f"📝 巡逻日志: {self._log_path()}")

    # ═══════════════════════════════════════════════════════════════
    # 回调
    # ═══════════════════════════════════════════════════════════════

    def state_cb(self, msg: String):
        self._write({
            "type": "state_change",
            "timestamp": datetime.now().isoformat(),
            "state": msg.data,
        })

    def stats_cb(self, msg: String):
        """巡逻统计 — 直接记录"""
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            data = {"raw": msg.data}
        self._write({
            "type": "stats",
            "timestamp": datetime.now().isoformat(),
            "data": data,
        })

    def battery_cb(self, msg: BatteryState):
        """电池 — 每 60s 记录一次，避免日志刷屏"""
        now = time.time()
        if now - self._last_battery_log < 60.0:
            return
        self._last_battery_log = now
        self._write({
            "type": "battery",
            "timestamp": datetime.now().isoformat(),
            "voltage": round(msg.voltage, 2),
            "current": round(msg.current, 2),
            "percentage": round(msg.percentage * 100, 1),
            "charging": msg.power_supply_status == BatteryState.POWER_SUPPLY_STATUS_CHARGING,
        })

    def alert_cb(self, msg: String):
        """垃圾检测告警"""
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            data = {"summary": msg.data}
        self._write({
            "type": "trash_detection",
            "timestamp": datetime.now().isoformat(),
            "data": data,
        })

    def warning_cb(self, msg: String):
        self._write({
            "type": "warning",
            "timestamp": datetime.now().isoformat(),
            "message": msg.data,
        })

    # ═══════════════════════════════════════════════════════════════
    # 日志管理
    # ═══════════════════════════════════════════════════════════════

    def _log_path(self):
        return os.path.join(self.log_dir, f"patrol_{datetime.now().strftime('%Y%m%d')}.jsonl")

    def _open_log(self):
        today = datetime.now().strftime("%Y%m%d")
        if self._log_file and today == self._log_date:
            return
        if self._log_file:
            self._log_file.close()
        self._log_date = today
        self._log_file = open(self._log_path(), "a")
        self.get_logger().debug(f"📄 日志文件: {self._log_path()}")

    def _write(self, entry: dict):
        try:
            self._open_log()
            self._log_file.write(json.dumps(entry, ensure_ascii=False) + "\n")
            self._log_file.flush()
        except Exception as e:
            self.get_logger().error(f"日志写入失败: {e}")

    def _check_rotation(self):
        """每日轮转检查"""
        today = datetime.now().strftime("%Y%m%d")
        if today != self._log_date:
            self._open_log()
            self._write({
                "type": "log_rotation",
                "timestamp": datetime.now().isoformat(),
            })

    def _heartbeat(self):
        self._write({
            "type": "heartbeat",
            "timestamp": datetime.now().isoformat(),
        })

    def _cleanup_old_logs(self):
        """清理超过 max_days 的旧日志"""
        cutoff = datetime.now() - timedelta(days=self.max_days)
        try:
            for fname in os.listdir(self.log_dir):
                if not fname.startswith("patrol_") or not fname.endswith(".jsonl"):
                    continue
                fpath = os.path.join(self.log_dir, fname)
                mtime = datetime.fromtimestamp(os.path.getmtime(fpath))
                if mtime < cutoff:
                    os.remove(fpath)
                    self.get_logger().info(f"🗑️  清理旧日志: {fname}")
        except Exception as e:
            self.get_logger().error(f"日志清理失败: {e}")

    def destroy_node(self):
        self._write({
            "type": "session_end",
            "timestamp": datetime.now().isoformat(),
        })
        if self._log_file:
            self._log_file.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = PatrolLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
