"""Go2 监控面板一键启动: 日志记录 + Web仪表盘 + 健康监控"""
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
import os


def generate_launch_description():
    dashboard_port = LaunchConfiguration("dashboard_port", default="8080")
    log_dir = LaunchConfiguration("log_dir", default=os.path.expanduser("~/go2_patrol_logs"))

    return LaunchDescription([
        DeclareLaunchArgument("dashboard_port", default_value=dashboard_port),
        DeclareLaunchArgument("log_dir", default_value=log_dir),

        # 巡逻日志记录
        Node(
            package="go2_patrol",
            executable="patrol_logger",
            name="patrol_logger",
            output="screen",
            parameters=[{
                "log_dir": log_dir,
                "max_days": 30,
            }],
        ),

        # Web 仪表盘
        Node(
            package="go2_patrol",
            executable="web_dashboard",
            name="web_dashboard",
            parameters=[{
                "port": dashboard_port,
                "host": "0.0.0.0",
            }],
        ),

        # 健康监控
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
