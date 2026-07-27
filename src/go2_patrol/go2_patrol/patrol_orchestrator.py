#!/usr/bin/env python3
"""
Go2 巡逻协调器 — 路网点导航 + 电池监控 + 垃圾检测 + 自动回充
状态机: IDLE → PATROLLING → (INSPECTING|RETURNING|PAUSED) → CHARGING → PATROLLING
"""
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String
from std_srvs.srv import SetBool
from geometry_msgs.msg import PoseStamped
import yaml
import os
import time
import math
import json
import shutil


class PatrolOrchestrator(Node):
    def __init__(self):
        super().__init__("patrol_orchestrator")

        # ── 参数 ──
        self.declare_parameter("route_file", "")
        self.declare_parameter("low_battery_pct", 0.25)
        self.declare_parameter("charged_pct", 0.85)
        self.declare_parameter("waypoint_timeout", 120.0)
        self.declare_parameter("dock_waypoint_name", "充电桩")

        route_file_param = self.get_parameter("route_file").value
        self.low_pct = self.get_parameter("low_battery_pct").value
        self.charged_pct = self.get_parameter("charged_pct").value
        self.wp_timeout = self.get_parameter("waypoint_timeout").value
        self.dock_name = self.get_parameter("dock_waypoint_name").value

        # 路网文件: 优先用参数, 否则 ~/go2_patrol_route.yaml, 再否则拷贝模板
        self.route_file = self._resolve_route_file(route_file_param)

        # ── Nav2 action client (独立 callback group, 避免阻塞) ──
        self._nav_cb_group = ReentrantCallbackGroup()
        self.nav_client = ActionClient(
            self, NavigateToPose, "navigate_to_pose",
            callback_group=self._nav_cb_group)

        # ── 订阅 ──
        self.battery_sub = self.create_subscription(
            BatteryState, "/battery_status", self.battery_cb, 10)
        self.trash_sub = self.create_subscription(
            String, "/detection/alert", self.trash_alert_cb, 10)

        # ── 发布 ──
        self.state_pub = self.create_publisher(String, "/patrol/state", 10)
        self.stat_pub = self.create_publisher(String, "/patrol/stats", 10)

        # ── 服务 (暂停/恢复/跳过) ──
        self._srv_cb_group = MutuallyExclusiveCallbackGroup()
        self.create_service(SetBool, "/patrol/pause",
                            self._srv_pause, callback_group=self._srv_cb_group)
        self.create_service(SetBool, "/patrol/skip",
                            self._srv_skip, callback_group=self._srv_cb_group)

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
        self.waypoint_wait_timer = None        # 检视点停留定时器
        self.saved_patrol_idx = 0               # 回充前保存的路点索引

        # 统计
        self.stats = {
            "loops_completed": 0,
            "waypoints_visited": 0,
            "trash_detections": 0,
            "low_battery_events": 0,
            "starts": [],
        }
        self.low_battery_triggered = False  # 避免重复触发

        # ── 加载路网并启动 ──
        self.load_route()

        # 状态机 @ 10Hz
        self.timer = self.create_timer(0.1, self.state_machine)

        self.get_logger().info(
            f"🛡️  巡逻协调器就绪: {len(self.waypoints)} 路点, "
            f"低电阈值={self.low_pct*100:.0f}%, "
            f"路网={self.route_file}")

    # ═══════════════════════════════════════════════════════════════
    # 路网加载
    # ═══════════════════════════════════════════════════════════════

    def _resolve_route_file(self, route_file_param: str) -> str:
        """解析路网文件路径：参数 > 用户目录 > 包模板"""
        user_path = os.path.expanduser("~/go2_patrol_route.yaml")
        pkg_template = os.path.join(
            os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
            "config", "patrol_route.yaml")

        if route_file_param and os.path.exists(route_file_param):
            return route_file_param
        if os.path.exists(user_path):
            return user_path
        if os.path.exists(pkg_template):
            self.get_logger().warn(f"📋 自动拷贝路网模板到 {user_path}")
            os.makedirs(os.path.dirname(user_path), exist_ok=True)
            shutil.copy(pkg_template, user_path)
            return user_path
        return pkg_template  # fallback

    def load_route(self):
        """加载路网 YAML"""
        try:
            with open(self.route_file) as f:
                data = yaml.safe_load(f)
            self.waypoints = data.get("waypoints", [])
            # 找充电桩
            dock = [w for w in self.waypoints if w.get("type") == "dock"]
            if dock:
                self.dock_pose = dock[0]["pose"]
                self.get_logger().info(f"🔌 充电桩: {dock[0]['name']} @ {self.dock_pose}")
            self.get_logger().info(f"📋 路网加载完成 ({len(self.waypoints)} 路点):")
            for i, wp in enumerate(self.waypoints):
                self.get_logger().info(
                    f"  [{i}] {wp['name']} ({wp.get('type','patrol')})"
                    f"  pos={wp['pose'][:2]} yaw={wp['pose'][2] if len(wp['pose'])>2 else 0:.2f}")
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
        """收到垃圾检测告警"""
        try:
            alert = json.loads(msg.data)
        except json.JSONDecodeError:
            alert = {"summary": msg.data}
        self.stats["trash_detections"] += 1
        wp_name = ""
        if self.current_idx < len(self.waypoints):
            wp_name = self.waypoints[self.current_idx].get("name", "")
        self.get_logger().warn(
            f"🚯 垃圾检测 #{self.stats['trash_detections']}: "
            f"{alert.get('summary','')} @ [{self.current_idx}] {wp_name}")

    # ═══════════════════════════════════════════════════════════════
    # 服务: 暂停/恢复/跳过
    # ═══════════════════════════════════════════════════════════════

    def _srv_pause(self, req, resp):
        if req.data:  # pause
            if self.state == "PATROLLING":
                self.set_state("PAUSED")
                self.cancel_nav()
                resp.success = True
                resp.message = "巡逻已暂停"
            else:
                resp.success = False
                resp.message = f"当前状态 {self.state} 不支持暂停"
        else:  # resume
            if self.state == "PAUSED":
                self.set_state("PATROLLING")
                self.navigate_to_next()
                resp.success = True
                resp.message = "巡逻已恢复"
            else:
                resp.success = False
                resp.message = f"当前状态 {self.state} 不支持恢复"
        return resp

    def _srv_skip(self, req, resp):
        if self.state not in ("PATROLLING", "PAUSED"):
            resp.success = False
            resp.message = f"当前状态 {self.state} 不支持跳过"
            return resp
        self.cancel_nav()
        self.get_logger().info(f"⏭️  跳过路点 [{self.current_idx}]")
        self.next_waypoint()
        resp.success = True
        resp.message = "已跳过当前路点"
        return resp

    # ═══════════════════════════════════════════════════════════════
    # 状态机
    # ═══════════════════════════════════════════════════════════════

    def state_machine(self):
        """主状态机 @ 10Hz"""
        if self.state == "IDLE":
            if self.waypoints:
                self.set_state("PATROLLING")
                self.navigate_to_next()

        elif self.state == "PATROLLING":
            # 低电量 → 回充
            if (self.battery_pct < self.low_pct and self.battery_pct > 0.01
                    and self.dock_pose and not self.low_battery_triggered):
                self.low_battery_triggered = True
                self.stats["low_battery_events"] += 1
                self.get_logger().warn(
                    f"🔋 低电量 {self.battery_voltage:.1f}V ({self.battery_pct*100:.0f}%)，返回充电桩")
                self.saved_patrol_idx = self.current_idx
                self.cancel_nav()
                self.set_state("RETURNING")
                self.go_to_dock()

            # 导航超时检测
            if self.nav_active:
                elapsed = time.time() - self.nav_start_time
                if elapsed > self.wp_timeout:
                    self.get_logger().warn(
                        f"⏰ 路点 [{self.current_idx}] 超时 ({elapsed:.0f}s)，跳过")
                    self.cancel_nav()
                    self.next_waypoint()

        elif self.state == "RETURNING":
            # 等待到达充电桩 (go_to_dock 的 result callback 处理)
            pass

        elif self.state == "CHARGING":
            if self.battery_pct >= self.charged_pct:
                self.get_logger().info(f"✅ 充电完成 {self.battery_pct*100:.0f}%，恢复巡逻")
                self.current_idx = self.saved_patrol_idx
                self.low_battery_triggered = False
                self.set_state("PATROLLING")
                self.navigate_to_next()

        elif self.state == "PAUSED":
            pass

    # ═══════════════════════════════════════════════════════════════
    # 导航
    # ═══════════════════════════════════════════════════════════════

    def navigate_to_next(self):
        """导航到下一个路点 (非阻塞)"""
        if self.current_idx >= len(self.waypoints):
            self.current_idx = 0
            self.stats["loops_completed"] += 1
            self.get_logger().info(f"🔄 巡逻循环 #{self.stats['loops_completed']} 完成，重新开始")
            self.publish_stats()

        wp = self.waypoints[self.current_idx]
        self.get_logger().info(
            f"🚀 导航到 [{self.current_idx}/{len(self.waypoints)-1}] "
            f"{wp['name']} → ({wp['pose'][0]:.2f}, {wp['pose'][1]:.2f})")

        goal = NavigateToPose.Goal()
        goal.pose = self.make_pose(wp["pose"])
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.behavior_tree = ""  # 使用默认 behavior tree

        self.nav_client.wait_for_server()
        self.nav_active = True
        self.nav_start_time = time.time()
        send_future = self.nav_client.send_goal_async(goal, feedback_callback=self.feedback_cb)
        send_future.add_done_callback(self.goal_response_cb)

    def goal_response_cb(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error("❌ 导航目标被拒，跳过此路点")
            self.nav_active = False
            self.next_waypoint()
            return
        self.nav_goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.result_cb)

    def feedback_cb(self, feedback):
        """导航反馈: 可记录剩余距离"""
        pass

    def result_cb(self, future):
        """导航完成回调 — 非阻塞，使用 timer 实现停留"""
        self.nav_active = False
        status = future.result().status
        wp = self.waypoints[self.current_idx] if self.current_idx < len(self.waypoints) else {"name": "?"}

        if status == 4:  # SUCCEEDED
            self.stats["waypoints_visited"] += 1
            self.get_logger().info(f"✅ 到达 [{self.current_idx}] {wp['name']}")

            wait = wp.get("wait_sec", 0)
            if wait > 0:
                self.get_logger().info(f"⏸️  [{self.current_idx}] {wp['name']} 停留 {wait}s (检视点)")
                # 使用定时器代替 time.sleep，不阻塞 executor
                self.waypoint_wait_timer = self.create_timer(
                    wait, self._on_wait_done, callback_group=self._nav_cb_group)
            else:
                self.next_waypoint()
        else:
            self.get_logger().warn(f"⚠️  导航失败 [{self.current_idx}] {wp['name']}: status={status}")
            self.next_waypoint()

    def _on_wait_done(self):
        """检视点停留完成 → 继续巡逻"""
        if self.waypoint_wait_timer:
            self.waypoint_wait_timer.cancel()
            self.destroy_timer(self.waypoint_wait_timer)
            self.waypoint_wait_timer = None
        if self.state == "PATROLLING":
            self.next_waypoint()

    def next_waypoint(self):
        """前进到下一路点"""
        self.current_idx += 1
        if self.state == "PATROLLING":
            self.navigate_to_next()

    def go_to_dock(self):
        """导航到充电桩"""
        if not self.dock_pose:
            self.get_logger().error("❌ 未定义充电桩路点 (type: dock)!")
            return
        dock = [w for w in self.waypoints if w.get("type") == "dock"]
        self.get_logger().info(f"🏠 返回充电桩: {dock[0]['name']}")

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
            self.get_logger().error("❌ 充电桩导航请求被拒")

    def dock_result_cb(self, future):
        self.nav_active = False
        if future.result().status == 4:
            self.get_logger().info("📍 已到达充电桩 — 请手动趴下充电 (StandDown API 1005)")
            self.set_state("CHARGING")
        else:
            self.get_logger().error("❌ 充电桩导航失败")

    def cancel_nav(self):
        """取消当前导航"""
        self.nav_active = False
        if self.waypoint_wait_timer:
            self.waypoint_wait_timer.cancel()
            self.destroy_timer(self.waypoint_wait_timer)
            self.waypoint_wait_timer = None
        if self.nav_goal_handle:
            self.nav_goal_handle.cancel_goal_async()

    # ═══════════════════════════════════════════════════════════════
    # 工具
    # ═══════════════════════════════════════════════════════════════

    def make_pose(self, pose_list):
        """将 [x, y, yaw] 转为 PoseStamped"""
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
        """发布巡逻统计"""
        msg = String()
        msg.data = json.dumps({
            "state": self.state,
            "current_waypoint": self.current_idx,
            "waypoints_total": len(self.waypoints),
            "battery_pct": round(self.battery_pct * 100, 1),
            "battery_v": round(self.battery_voltage, 1),
            **self.stats,
            "starts": self.stats["starts"][-5:],  # 最近5次启动时间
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
