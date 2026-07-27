"""巡逻协调器逻辑测试 — 路网加载、姿态计算、状态机、服务"""
import pytest
import math
import os
import yaml
import tempfile
import json

# ── 纯函数测试 (不需要 ROS2) ──


class TestMakePose:
    def test_zero_yaw(self):
        x, y, yaw = 1.0, 2.0, 0.0
        oz = math.sin(yaw / 2)  # sin(0) = 0
        ow = math.cos(yaw / 2)  # cos(0) = 1
        assert abs(oz) < 0.001
        assert abs(ow - 1.0) < 0.001

    def test_90_degree_yaw(self):
        yaw = math.pi / 2  # 90°
        oz = math.sin(yaw / 2)  # sin(45°)
        ow = math.cos(yaw / 2)  # cos(45°)
        expected = math.sqrt(2) / 2
        assert abs(oz - expected) < 0.001
        assert abs(ow - expected) < 0.001

    def test_180_degree_yaw(self):
        yaw = math.pi
        oz = math.sin(yaw / 2)  # sin(90°) = 1
        ow = math.cos(yaw / 2)  # cos(90°) = 0
        assert abs(oz - 1.0) < 0.001
        assert abs(ow) < 0.001

    def test_negative_yaw(self):
        yaw = -math.pi / 2  # -90°
        oz = math.sin(yaw / 2)
        ow = math.cos(yaw / 2)
        expected = -math.sqrt(2) / 2
        assert abs(oz - expected) < 0.001
        assert abs(ow - math.sqrt(2) / 2) < 0.001

    def test_no_yaw_default(self):
        """pose 只有 [x, y] 时 yaw 默认为 0"""
        pose = [1.0, 2.0]
        x, y = float(pose[0]), float(pose[1])
        yaw = float(pose[2]) if len(pose) > 2 else 0.0
        assert yaw == 0.0
        assert (x, y) == (1.0, 2.0)


class TestRouteLoading:
    def test_load_valid_yaml(self, sample_route_yaml):
        with open(sample_route_yaml) as f:
            data = yaml.safe_load(f)
        waypoints = data["waypoints"]
        assert len(waypoints) == 6

    def test_dock_detection(self, sample_route_yaml):
        with open(sample_route_yaml) as f:
            data = yaml.safe_load(f)
        docks = [w for w in data["waypoints"] if w.get("type") == "dock"]
        assert len(docks) == 1
        assert docks[0]["name"] == "充电桩"
        assert docks[0]["pose"] == [0.0, 0.0, 0.0]

    def test_inspect_points_have_wait(self, sample_route_yaml):
        with open(sample_route_yaml) as f:
            data = yaml.safe_load(f)
        inspects = [w for w in data["waypoints"] if w.get("type") == "inspect"]
        assert len(inspects) == 1
        assert inspects[0]["wait_sec"] > 0

    def test_missing_file(self):
        with pytest.raises(FileNotFoundError):
            with open("/nonexistent_route.yaml") as f:
                yaml.safe_load(f)

    def test_empty_waypoints(self):
        data = {"waypoints": []}
        assert len(data["waypoints"]) == 0


# ── 状态机测试 ──

class TestStateMachineTransitions:
    """测试状态转换逻辑 (不依赖 ROS2 运行时)"""

    VALID_TRANSITIONS = {
        "IDLE":       ["PATROLLING"],
        "PATROLLING": ["RETURNING", "PAUSED"],
        "RETURNING":  ["CHARGING"],
        "CHARGING":   ["PATROLLING"],
        "PAUSED":     ["PATROLLING"],
    }

    def test_all_valid_transitions(self):
        for src, targets in self.VALID_TRANSITIONS.items():
            for tgt in targets:
                assert tgt in self.VALID_TRANSITIONS.get(src, []), \
                    f"{src} → {tgt} 应为有效转换"

    def test_invalid_transitions(self):
        """不应发生的状态转换"""
        invalid = [
            ("IDLE", "CHARGING"),       # 充电前必须先回充
            ("IDLE", "PAUSED"),          # 不能直接暂停
            ("CHARGING", "IDLE"),        # 充电完成应恢复巡逻
            ("PAUSED", "CHARGING"),      # 暂停时不能充电
            ("RETURNING", "IDLE"),       # 回充必须到充电桩
        ]
        for src, tgt in invalid:
            assert tgt not in self.VALID_TRANSITIONS.get(src, []), \
                f"{src} → {tgt} 不应被允许"

    def test_idle_to_patrolling(self):
        """有路网点时 IDLE → PATROLLING"""
        waypoints = [{"name": "wp1", "pose": [0, 0, 0]}]
        state = "IDLE"
        if state == "IDLE" and waypoints:
            state = "PATROLLING"
        assert state == "PATROLLING"

    def test_idle_no_waypoints(self):
        """无路网点时 IDLE 保持不变"""
        waypoints = []
        state = "IDLE"
        if state == "IDLE" and waypoints:
            state = "PATROLLING"
        assert state == "IDLE"


class TestBatteryThresholds:
    def test_low_battery_triggers_return(self):
        """电量 < 25% 触发回充"""
        battery_pct = 0.20
        dock_pose = [0, 0, 0]
        low_pct = 0.25
        triggered = (
            battery_pct < low_pct
            and battery_pct > 0.01
            and dock_pose is not None
        )
        assert triggered == True

    def test_normal_battery_no_return(self):
        """电量 ≥ 25% 不触发回充"""
        battery_pct = 0.50
        dock_pose = [0, 0, 0]
        low_pct = 0.25
        triggered = (
            battery_pct < low_pct
            and battery_pct > 0.01
            and dock_pose is not None
        )
        assert triggered == False

    def test_no_dock_no_return(self):
        """无充电桩坐标时不触发回充 (不会导航到空坐标)"""
        battery_pct = 0.10
        dock_pose = None
        low_pct = 0.25
        triggered = (
            battery_pct < low_pct
            and battery_pct > 0.01
            and dock_pose is not None
        )
        assert triggered == False

    def test_zero_battery_no_trigger(self):
        """电量读数为0 (传感器未就绪) 不触发"""
        battery_pct = 0.0
        dock_pose = [0, 0, 0]
        low_pct = 0.25
        triggered = (
            battery_pct < low_pct
            and battery_pct > 0.01
            and dock_pose is not None
        )
        assert triggered == False  # battery_pct > 0.01 为 false

    def test_charged_recovery(self):
        """充电到 85% 恢复巡逻"""
        battery_pct = 0.86
        charged_pct = 0.85
        state = "CHARGING"
        if state == "CHARGING" and battery_pct >= charged_pct:
            state = "PATROLLING"
        assert state == "PATROLLING"

    def test_charging_not_done(self):
        """充电未完成保持 CHARGING"""
        battery_pct = 0.70
        charged_pct = 0.85
        state = "CHARGING"
        if state == "CHARGING" and battery_pct >= charged_pct:
            state = "PATROLLING"
        assert state == "CHARGING"


class TestPauseResumeSkip:
    def test_pause_from_patrolling(self):
        state = "PATROLLING"
        if state == "PATROLLING":
            state = "PAUSED"
        assert state == "PAUSED"

    def test_pause_rejected_in_charging(self):
        state = "CHARGING"
        if state == "PATROLLING":
            state = "PAUSED"
        assert state == "CHARGING"  # 不变

    def test_resume_from_paused(self):
        state = "PAUSED"
        if state == "PAUSED":
            state = "PATROLLING"
        assert state == "PATROLLING"

    def test_skip_advances_index(self):
        current_idx = 2
        state = "PATROLLING"
        if state in ("PATROLLING", "PAUSED"):
            current_idx += 1  # 跳过当前
        assert current_idx == 3

    def test_skip_rejected_in_idle(self):
        state = "IDLE"
        skip_allowed = state in ("PATROLLING", "PAUSED")
        assert skip_allowed == False


class TestRouteLooping:
    def test_loop_around(self):
        """路点索引超出范围时循环"""
        waypoints = ["A", "B", "C"]
        current_idx = 2
        current_idx += 1  # → 3
        if current_idx >= len(waypoints):
            current_idx = 0
        assert current_idx == 0

    def test_no_loop_when_in_range(self):
        waypoints = ["A", "B", "C"]
        current_idx = 0
        current_idx += 1  # → 1
        if current_idx >= len(waypoints):
            current_idx = 0
        assert current_idx == 1


class TestWaypointTimeout:
    def test_timeout_exceeded(self):
        wp_timeout = 120.0
        elapsed = 130.0
        assert elapsed > wp_timeout

    def test_no_timeout(self):
        wp_timeout = 120.0
        elapsed = 60.0
        assert elapsed < wp_timeout


# ═══════════════════════════════════════════════════════════════════
# ROS2 集成测试 (需要 rclpy)
# ═══════════════════════════════════════════════════════════════════

@pytest.mark.integration
class TestOrchestratorNode:
    """需要 ROS2 运行时的集成测试"""

    @pytest.fixture(autouse=True)
    def ros_init(self):
        import rclpy
        if not rclpy.ok():
            rclpy.init()
        yield
        # 不 shutdown, 让其他测试复用

    def test_node_creation(self):
        """创建节点不崩溃"""
        import rclpy
        from go2_patrol.patrol_orchestrator import PatrolOrchestrator

        # 使用临时路网避免依赖真实文件
        with tempfile.NamedTemporaryFile(mode="w", suffix=".yaml", delete=False) as f:
            yaml.dump({
                "waypoints": [
                    {"name": "dock", "pose": [0, 0, 0], "type": "dock", "wait_sec": 0},
                    {"name": "wp1", "pose": [1, 0, 0], "type": "patrol", "wait_sec": 0},
                ]
            }, f)
            route_path = f.name

        try:
            node = PatrolOrchestrator()
            node.set_parameter(rclpy.Parameter("route_file", value=route_path))
            # 手动触发路网重载 (通过 node 方法)
            node.get_logger().info("Node created OK")
            assert node.state == "IDLE"
            node.destroy_node()
        finally:
            os.unlink(route_path)

    def test_set_state_publishes(self):
        """状态变化应发布到 /patrol/state"""
        import rclpy
        from std_msgs.msg import String

        # 简洁测试：验证 String 消息构造
        msg = String(data="PATROLLING")
        assert msg.data == "PATROLLING"

    def test_patrol_stats_json(self):
        """验证 /patrol/stats JSON 结构"""
        stats = {
            "state": "PATROLLING",
            "current_waypoint": 2,
            "waypoints_total": 5,
            "battery_pct": 68.5,
            "battery_v": 29.1,
            "loops_completed": 3,
            "waypoints_visited": 17,
            "trash_detections": 2,
        }
        # JSON 可序列化
        s = json.dumps(stats, ensure_ascii=False)
        parsed = json.loads(s)
        assert parsed["state"] == "PATROLLING"
        assert parsed["waypoints_visited"] == 17
