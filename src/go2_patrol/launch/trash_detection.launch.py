"""启动垃圾检测系统：相机桥接 + Qwen检测"""
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    provider = LaunchConfiguration("provider", default="image_file")

    return LaunchDescription([
        DeclareLaunchArgument("provider", default_value=provider,
                              description="相机后端: udp | image_file | webcam | auto"),

        # 相机桥接 (多后端 → /camera/image_raw)
        Node(
            package="go2_patrol",
            executable="camera_capture",
            name="camera_capture",
            parameters=[{
                "fps": 3.0,
                "provider": provider,
                "udp_address": "udp://230.1.1.1:1720",
                "image_dir": "~/go2_test_images",
                "ffmpeg_timeout": 5.0,
                "max_failures": 10,
            }],
        ),

        # Qwen 垃圾检测
        Node(
            package="go2_patrol",
            executable="qwen_detector",
            name="qwen_detector",
            parameters=[{
                "capture_interval": 3.0,
                "inspect_interval": 1.0,
                "patrol_interval": 10.0,
                "confidence_threshold": 0.5,
                "model": "qwen3.7-plus",
                "dedup_window_sec": 60.0,
                "max_retries": 3,
            }],
        ),
    ])
