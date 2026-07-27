"""启动垃圾检测系统：相机桥接 + Qwen检测"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        # 相机截帧 (ffmpeg UDP → /camera/image_raw)
        Node(
            package="go2_patrol",
            executable="camera_capture",
            name="camera_capture",
            parameters=[{
                "fps": 3.0,                     # 每秒3帧
                "udp_address": "udp://230.1.1.1:1720",
                "multicast_iface": "enP7s7",
            }],
        ),
        # Qwen 垃圾检测 (/camera/image_raw → Qwen API → /detection/trash)
        Node(
            package="go2_patrol",
            executable="qwen_detector",
            name="qwen_detector",
            parameters=[{
                "capture_interval": 3.0,         # 每3秒检测一次
                "confidence_threshold": 0.5,
                "model": "qwen3.7-plus",
            }],
        ),
    ])
