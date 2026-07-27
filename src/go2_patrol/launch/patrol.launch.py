"""Go2 自主巡逻系统一键启动: 协调器 + 日志 + 健康监控"""
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
import os


def generate_launch_description():
    route_file = LaunchConfiguration(
        "route_file",
        default=os.path.expanduser("~/go2_patrol_route.yaml"))

    low_battery_pct = LaunchConfiguration("low_battery_pct", default="0.25")
    charged_pct = LaunchConfiguration("charged_pct", default="0.85")
    waypoint_timeout = LaunchConfiguration("waypoint_timeout", default="120.0")
    log_dir = LaunchConfiguration("log_dir", default=os.path.expanduser("~/go2_patrol_logs"))

    return LaunchDescription([
        DeclareLaunchArgument("route_file", default_value=route_file),
        DeclareLaunchArgument("low_battery_pct", default_value=low_battery_pct),
        DeclareLaunchArgument("charged_pct", default_value=charged_pct),
        DeclareLaunchArgument("waypoint_timeout", default_value=waypoint_timeout),
        DeclareLaunchArgument("log_dir", default_value=log_dir),

        # 巡逻协调器
        Node(
            package="go2_patrol",
            executable="patrol_orchestrator",
            name="patrol_orchestrator",
            output="screen",
            parameters=[{
                "route_file": route_file,
                "low_battery_pct": low_battery_pct,
                "charged_pct": charged_pct,
                "waypoint_timeout": waypoint_timeout,
            }],
        ),

        # 巡逻日志 (JSON-lines, 每日轮转)
        Node(
            package="go2_patrol",
            executable="patrol_logger",
            name="patrol_logger",
            parameters=[{
                "log_dir": log_dir,
                "max_days": 30,
            }],
        ),

        # 健康监控 (topic 心跳 + 节点存活)
        Node(
            package="go2_patrol",
            executable="health_monitor",
            name="health_monitor",
            parameters=[{
                "check_interval": 2.0,
                "alert_cooldown": 30.0,
            }],
        ),
    ])
