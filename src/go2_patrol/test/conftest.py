"""pytest fixtures for Go2 patrol integration tests"""
import pytest
import os
import tempfile
import yaml


@pytest.fixture
def sample_route_yaml():
    """创建临时路网 YAML 文件"""
    route = {
        "waypoints": [
            {"name": "充电桩", "pose": [0.0, 0.0, 0.0], "type": "dock", "wait_sec": 0},
            {"name": "路点1", "pose": [2.0, 0.0, 0.0], "type": "patrol", "wait_sec": 0},
            {"name": "路点2", "pose": [4.0, 1.0, 1.57], "type": "patrol", "wait_sec": 0},
            {"name": "检视点A", "pose": [6.0, 2.0, 3.14], "type": "inspect", "wait_sec": 5},
            {"name": "路点3", "pose": [4.0, 3.0, -1.57], "type": "patrol", "wait_sec": 0},
            {"name": "路点4", "pose": [2.0, 2.0, 0.0], "type": "patrol", "wait_sec": 0},
        ]
    }
    with tempfile.NamedTemporaryFile(mode="w", suffix=".yaml", delete=False) as f:
        yaml.dump(route, f)
        tmp_path = f.name
    yield tmp_path
    os.unlink(tmp_path)


# ── ROS2 可用性检测 ──
_ros2_available = None


def is_ros2_available() -> bool:
    global _ros2_available
    if _ros2_available is None:
        try:
            import rclpy  # noqa: F401
            _ros2_available = True
        except ImportError:
            _ros2_available = False
    return _ros2_available


def pytest_configure(config):
    config.addinivalue_line(
        "markers",
        "integration: ROS2 integration test (requires rclpy runtime)"
    )


def pytest_collection_modifyitems(config, items):
    """自动跳过 ROS2 集成测试 (当 rclpy 不可用时)"""
    if not is_ros2_available():
        skip_integration = pytest.mark.skip(reason="rclpy 不可用 (Python 版本不匹配 ROS2)")
        for item in items:
            if "integration" in item.keywords:
                item.add_marker(skip_integration)
