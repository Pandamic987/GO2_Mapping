#!/usr/bin/env python3
"""
Go2 巡逻协调器 — 路网点导航 + 电池监控 + 垃圾检测 + 自动回充 + 重试恢复
状态机: IDLE → PATROLLING → (INSPECTING|RETURNING|PAUSED|RECOVERING) → CHARGING → PATROLLING
"""
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from geometry_msgs.msg import PoseStamped
import yaml
import os
import time
import math
import json
import shutil
from datetime import datetime


class PatrolOrchestrator(Node):
    def __init__(self):
        super().__init__("patrol_orchestrator")

        # ── 参数 ──
        self.declare_parameter("route_file", "")
        self.declare_parameter("low_battery_pct", 0.25)
        self.declare_parameter("charged_pct", 0.85)
        self.declare_parameter("waypoint_timeout", 120.0)
        self.declare_parameter("max_retries", 2)           # 每路点最大重试次数
        self.declare_parameter("retry_delay_sec", 5.0)     # 重试前等待
        self.declare_parameter("dock_waypoint_name", "充电桩")

        route_file_param = self.get_parameter("route_file").value
        self.low_pct = self.get_parameter("low_battery_pct").value
        self.charged_pct = self.get_parameter("charged_pct").value
        self.wp_timeout = self.get_parameter("waypoint_timeout").value
        self.max_retries = self.get_parameter("max_retries").value
        self.retry_delay = self.get_parameter("retry_delay_sec").value
        self.dock_name = self.get_parameter("dock_waypoint_name").value

        # 路网文件
        self.route_file = self._resolve_route_file(route_file_param)

        # ── Nav2 action client ──
        self._nav_cb_group = ReentrantCallbackGroup()
        self.nav_client = ActionClient(
            self, NavigateToPose, "navigate_to_pose",
            callback_group=self._nav_cb_group)

        # ── Costmap 清除 (用于恢复) ──
        self._costmap_cli = self.create_client(
            ClearEntireCostmap, "/global_costmap/clear_entirely_global_costmap")

        # ── 订阅 ──
        self.battery_sub = self.create_subscription(
            BatteryState, "/battery_status", self.battery_cb, 10)
        self.trash_sub = self.create_subscription(
            String, "/detection/alert", self.trash_alert_cb, 10)

        # ── 发布 ──
        self.state_pub = self.create_publisher(String, "/patrol/state", 10)
        self.stat_pub = self.create_publisher(String, "/patrol/stats", 10)
        self.trajectory_pub = self.create_publisher(String, "/patrol/trajectory", 10)

        # ── 服务 ──
        self._srv_cb_group = MutuallyExclusiveCallbackGroup()
        self.create_service(SetBool, "/patrol/pause",
                            self._srv_pause, callback_group=self._srv_cb_group)
        self.create_service(SetBool, "/patrol/skip",
                            self._srv_skip, callback_group=self._srv_cb_group)
        self.create_service(Trigger, "/patrol/reload_route",
                            self._srv_reload, callback_group=self._srv_cb_group)

        # ── 内部状态 ──
        self.state = "IDLE"
        self.waypoints = []
        self.dock_pose = None
        self.current_idx = 0
        self.battery_pct = 1.0
        self.battery_voltage = 0.0
        self.nav_goal_handle = None
        self.nav_active = False
        self.nav_start_time = 0.0
        self.waypoint_wait_timer = None
        self.retry_timer = None
        self.saved_patrol_idx = 0
        self._retry_count = 0               # 当前路点重试计数
        self._nav_server_available = True   # Nav2 action server 状态

        # 统计 + 轨迹
        self.stats = {
            "loops_completed": 0,
            "waypoints_visited": 0,
            "trash_detections": 0,
            "low_battery_events": 0,
            "retries": 0,
            "failures": 0,
            "starts": [],
        }
        self.trajectory = []  # [(timestamp, x, y, waypoint_name), ...]
        self.low_battery_triggered = False
        self._last_nav_ok = time.time()     # 上次导航成功时间

        # ── 加载路网并启动 ──
        self.load_route()

        # 状态机 @ 10Hz
        self.timer = self.create_timer(0.1, self.state_machine)

        # 健康检查 @ 1Hz
        self._health_timer = self.create_timer(1.0, self._health_check)

        # 周期发布统计
        self._stats_timer = self.create_timer(5.0, self.publish_stats)

        self.get_logger().info(
            f"🛡️  巡逻协调器: {len(self.waypoints)}路点 | "
            f"低电{self.low_pct*100:.0f}% | 超时{self.wp_timeout}s | "
            f"重试{self.max_retries}次 | 路网={self.route_file}")

    # ═══════════════════════════════════════════════════════════════
    # 路网
    # ═══════════════════════════════════════════════════════════════

    def _resolve_route_file(self, route_file_param: str) -> str:
        user_path = os.path.expanduser("~/go2_patrol_route.yaml")
        pkg_template = os.path.join(
            os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
            "config", "patrol_route.yaml")
        if route_file_param and os.path.exists(route_file_param):
            return route_file_param
        if os.path.exists(user_path):
            return user_path
        if os.path.exists(pkg_template):
            os.makedirs(os.path.dirname(user_path), exist_ok=True)
            shutil.copy(pkg_template, user_path)
            return user_path
        return pkg_template

    def load_route(self):
        try:
            with open(self.route_file) as f:
                data = yaml.safe_load(f)
            self.waypoints = data.get("waypoints", [])
            dock = [w for w in self.waypoints if w.get("type") == "dock"]
            if dock:
                self.dock_pose = dock[0]["pose"]
            self.get_logger().info(f"📋 {len(self.waypoints)} 路点")
            for i, wp in enumerate(self.waypoints):
                self.get_logger().info(
                    f"  [{i}] {wp['name']} ({wp.get('type','?')}) "
                    f"@ ({wp['pose'][0]:.2f},{wp['pose'][1]:.2f})")
        except Exception as e:
            self.get_logger().error(f"❌ 路网加载失败: {e}")
            self.waypoints = []

    # ═══════════════════════════════════════════════════════════════
    # 回调
    # ═══════════════════════════════════════════════════════════════

    def battery_cb(self, msg: BatteryState):
        self.battery_pct = msg.percentage
        self.battery_voltage = msg.voltage

    def trash_alert_cb(self, msg: String):
        try:
            alert = json.loads(msg.data)
        except json.JSONDecodeError:
            alert = {"summary": msg.data}
        self.stats["trash_detections"] += 1
        wp = self.waypoints[self.current_idx] if self.current_idx < len(self.waypoints) else {}
        self.get_logger().warn(
            f"🚯 #{self.stats['trash_detections']}: {alert.get('summary','')} "
            f"@ [{self.current_idx}] {wp.get('name','?')}")

    # ═══════════════════════════════════════════════════════════════
    # 服务
    # ═══════════════════════════════════════════════════════════════

    def _srv_pause(self, req, resp):
        if req.data:
            if self.state == "PATROLLING":
                self.set_state("PAUSED")
                self.cancel_nav()
                resp.success = True
                resp.message = "已暂停"
            else:
                resp.success = False
                resp.message = f"状态 {self.state} 不支持暂停"
        else:
            if self.state == "PAUSED":
                self.set_state("PATROLLING")
                self.navigate_to_next()
                resp.success = True
                resp.message = "已恢复"
            else:
                resp.success = False
                resp.message = f"状态 {self.state} 不支持恢复"
        return resp

    def _srv_skip(self, req, resp):
        if self.state not in ("PATROLLING", "PAUSED"):
            resp.success = False
            resp.message = f"状态 {self.state} 不支持跳过"
            return resp
        self.cancel_nav()
        self._retry_count = 0
        self.get_logger().info(f"⏭️  跳过 [{self.current_idx}]")
        self.next_waypoint()
        resp.success = True
        resp.message = "已跳过"
        return resp

    def _srv_reload(self, req, resp):
        """热重载路网文件"""
        old_count = len(self.waypoints)
        self.load_route()
        new_count = len(self.waypoints)
        # 防止 current_idx 越界
        if self.current_idx >= new_count and new_count > 0:
            self.current_idx = 0
            self.get_logger().warn(f"路网缩短，重置到第0个路点")
        elif new_count == 0:
            self.current_idx = 0
        resp.success = True
        resp.message = f"路网已重载: {old_count}→{new_count} 路点"
        self.get_logger().info(resp.message)
        return resp

    # ═══════════════════════════════════════════════════════════════
    # 状态机
    # ═══════════════════════════════════════════════════════════════

    def state_machine(self):
        if self.state == "IDLE":
            if self.waypoints:
                self.set_state("PATROLLING")
                self.navigate_to_next()

        elif self.state == "PATROLLING":
            if (self.battery_pct < self.low_pct and self.battery_pct > 0.01
                    and self.dock_pose and not self.low_battery_triggered):
                self.low_battery_triggered = True
                self.stats["low_battery_events"] += 1
                self.get_logger().warn(
                    f"🔋 低电量 {self.battery_voltage:.1f}V "
                    f"({self.battery_pct*100:.0f}%) → 回充")
                self.saved_patrol_idx = self.current_idx
                self.cancel_nav()
                self.set_state("RETURNING")
                self.go_to_dock()

            if self.nav_active:
                elapsed = time.time() - self.nav_start_time
                if elapsed > self.wp_timeout:
                    self.get_logger().warn(
                        f"⏰ [{self.current_idx}] 超时 ({elapsed:.0f}s)")
                    self.cancel_nav()
                    self._handle_nav_failure()

        elif self.state == "RETURNING":
            pass

        elif self.state == "CHARGING":
            if self.battery_pct >= self.charged_pct:
                self.get_logger().info(
                    f"✅ 充电完成 {self.battery_pct*100:.0f}%")
                self.current_idx = self.saved_patrol_idx
                self.low_battery_triggered = False
                self.set_state("PATROLLING")
                self.navigate_to_next()

        elif self.state == "PAUSED":
            pass

        elif self.state == "RECOVERING":
            # 等待恢复定时器触发
            pass

    def _health_check(self):
        """检查 Nav2 action server 是否可用"""
        if self.state == "IDLE":
            return
        available = self.nav_client.server_is_ready()
        if not available and self._nav_server_available:
            self.get_logger().error("🔌 Nav2 action server 断开!")
            self._nav_server_available = False
        elif available and not self._nav_server_available:
            self.get_logger().info("🔌 Nav2 action server 已恢复")
            self._nav_server_available = True
            if self.state == "RECOVERING":
                self.set_state("PATROLLING")
                self.navigate_to_next()

    # ═══════════════════════════════════════════════════════════════
    # 导航 + 重试
    # ═══════════════════════════════════════════════════════════════

    def navigate_to_next(self):
        if self.current_idx >= len(self.waypoints):
            self.current_idx = 0
            self.stats["loops_completed"] += 1
            self.get_logger().info(
                f"🔄 循环 #{self.stats['loops_completed']} 完成")

        wp = self.waypoints[self.current_idx]
        self.get_logger().info(
            f"🚀 [{self.current_idx}/{len(self.waypoints)-1}] "
            f"{wp['name']} → ({wp['pose'][0]:.2f}, {wp['pose'][1]:.2f})"
            f"{' (重试'+str(self._retry_count)+'/'+str(self.max_retries)+')' if self._retry_count else ''}")

        goal = NavigateToPose.Goal()
        goal.pose = self.make_pose(wp["pose"])
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.behavior_tree = ""

        self.nav_client.wait_for_server()
        self.nav_active = True
        self.nav_start_time = time.time()
        send_future = self.nav_client.send_goal_async(
            goal, feedback_callback=self.feedback_cb)
        send_future.add_done_callback(self.goal_response_cb)

    def goal_response_cb(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error("❌ 导航目标被拒")
            self.nav_active = False
            self._handle_nav_failure()
            return
        self.nav_goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.result_cb)

    def feedback_cb(self, feedback):
        pass

    def result_cb(self, future):
        self.nav_active = False
        status = future.result().status
        wp = self.waypoints[self.current_idx] if self.current_idx < len(self.waypoints) else {"name": "?"}

        if status == 4:  # SUCCEEDED
            self.stats["waypoints_visited"] += 1
            self._retry_count = 0  # 重置重试计数
            self._last_nav_ok = time.time()
            self.get_logger().info(f"✅ [{self.current_idx}] {wp['name']}")

            # 记录轨迹
            t = time.strftime("%H:%M:%S")
            p = wp.get("pose", [0, 0, 0])
            self.trajectory.append({
                "time": t, "x": p[0], "y": p[1],
                "name": wp["name"], "idx": self.current_idx,
            })
            if len(self.trajectory) > 200:
                self.trajectory = self.trajectory[-200:]
            self.trajectory_pub.publish(String(data=json.dumps(
                self.trajectory[-50:], ensure_ascii=False)))

            wait = wp.get("wait_sec", 0)
            if wait > 0:
                self.get_logger().info(f"⏸️  停留 {wait}s")
                self.waypoint_wait_timer = self.create_timer(
                    wait, self._on_wait_done, callback_group=self._nav_cb_group)
            else:
                self.next_waypoint()
        else:
            self.get_logger().warn(
                f"⚠️  导航失败 [{self.current_idx}] {wp['name']}: status={status}")
            self._handle_nav_failure()

    def _handle_nav_failure(self):
        """导航失败处理: 重试 N 次后跳过"""
        self._retry_count += 1
        self.stats["retries"] += 1
        wp_name = self.waypoints[self.current_idx]["name"] if self.current_idx < len(self.waypoints) else "?"

        if self._retry_count <= self.max_retries:
            self.get_logger().warn(
                f"🔄 重试 [{self.current_idx}] {wp_name} "
                f"({self._retry_count}/{self.max_retries}), "
                f"等待 {self.retry_delay}s...")
            # 清除代价地图，避免残留障碍物标记
            self._clear_costmaps()
            self.set_state("RECOVERING")
            self.retry_timer = self.create_timer(
                self.retry_delay, self._on_retry, callback_group=self._nav_cb_group)
        else:
            self.get_logger().error(
                f"❌ [{self.current_idx}] {wp_name} "
                f"重试{self.max_retries}次均失败，跳过")
            self.stats["failures"] += 1
            self._retry_count = 0
            self.next_waypoint()

    def _on_retry(self):
        self._safe_destroy_timer("retry_timer")
        if self.state == "RECOVERING":
            self.set_state("PATROLLING")
            self.navigate_to_next()

    def _on_wait_done(self):
        self._safe_destroy_timer("waypoint_wait_timer")
        if self.state == "PATROLLING":
            self.next_waypoint()

    def _clear_costmaps(self):
        """清除全局代价地图"""
        if self._costmap_cli.service_is_ready():
            req = ClearEntireCostmap.Request()
            self._costmap_cli.call_async(req)

    def next_waypoint(self):
        self.current_idx += 1
        if self.state == "PATROLLING":
            self.navigate_to_next()

    def go_to_dock(self):
        if not self.dock_pose:
            self.get_logger().error("❌ 无充电桩路点!")
            return
        dock = [w for w in self.waypoints if w.get("type") == "dock"]
        self.get_logger().info(f"🏠 返回: {dock[0]['name']}")
        goal = NavigateToPose.Goal()
        goal.pose = self.make_pose(self.dock_pose)
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        self.nav_active = True
        self.nav_start_time = time.time()
        self.nav_client.wait_for_server()
        send_future = self.nav_client.send_goal_async(goal)
        send_future.add_done_callback(self.dock_response_cb)

    def dock_response_cb(self, future):
        handle = future.result()
        if handle.accepted:
            result_future = handle.get_result_async()
            result_future.add_done_callback(self.dock_result_cb)
        else:
            self.get_logger().error("❌ 充电桩请求被拒，重试中...")
            self.nav_active = False
            # 等待5秒后重试
            self.set_state("RECOVERING")
            self.retry_timer = self.create_timer(5.0, self._on_retry, callback_group=self._nav_cb_group)

    def dock_result_cb(self, future):
        self.nav_active = False
        if future.result().status == 4:
            self.get_logger().info("📍 到达充电桩")
            self.set_state("CHARGING")
        else:
            self.get_logger().error("❌ 充电桩导航失败，重试中...")
            self.set_state("RECOVERING")
            self.retry_timer = self.create_timer(5.0, self._on_retry, callback_group=self._nav_cb_group)

    def _safe_destroy_timer(self, timer_attr):
        """安全销毁 timer，避免双重销毁"""
        t = getattr(self, timer_attr, None)
        if t is not None:
            try:
                t.cancel()
                self.destroy_timer(t)
            except Exception:
                pass  # 已被销毁或回调中正在销毁
            setattr(self, timer_attr, None)

    def cancel_nav(self):
        self.nav_active = False
        self._safe_destroy_timer("waypoint_wait_timer")
        self._safe_destroy_timer("retry_timer")
        if self.nav_goal_handle:
            self.nav_goal_handle.cancel_goal_async()

    # ═══════════════════════════════════════════════════════════════
    # 工具
    # ═══════════════════════════════════════════════════════════════

    def make_pose(self, pose_list):
        p = PoseStamped()
        p.pose.position.x = float(pose_list[0])
        p.pose.position.y = float(pose_list[1])
        yaw = float(pose_list[2]) if len(pose_list) > 2 else 0.0
        p.pose.orientation.z = math.sin(yaw / 2)
        p.pose.orientation.w = math.cos(yaw / 2)
        return p

    def set_state(self, new_state):
        if new_state != self.state:
            self.get_logger().info(f"🔄 {self.state} → {new_state}")
            self.state = new_state
            self.state_pub.publish(String(data=new_state))
            if new_state == "PATROLLING":
                self.stats["starts"].append(time.strftime("%H:%M:%S"))

    def publish_stats(self):
        msg = String()
        msg.data = json.dumps({
            "state": self.state,
            "current_waypoint": self.current_idx,
            "waypoints_total": len(self.waypoints),
            "battery_pct": round(self.battery_pct * 100, 1),
            "battery_v": round(self.battery_voltage, 1),
            "retry_count": self._retry_count,
            "nav_server_ok": self._nav_server_available,
            **self.stats,
            "starts": self.stats["starts"][-5:],
            "trajectory_len": len(self.trajectory),
        }, ensure_ascii=False)
        self.stat_pub.publish(msg)


def main():
    rclpy.init()
    node = PatrolOrchestrator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("巡逻协调器已停止")
    finally:
        node.cancel_nav()
        node.destroy_node()
        rclpy.shutdown()
