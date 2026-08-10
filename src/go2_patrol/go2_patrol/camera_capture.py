#!/usr/bin/env python3
"""
Go2 相机桥接节点 — 多后端相机 → /camera/image_raw
后端: udp / image_file / webcam / auto(udp+降级)
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
from go2_patrol.camera_provider import create_provider, create_default_provider
import time


class CameraCapture(Node):
    def __init__(self):
        super().__init__("camera_capture")

        # ── 参数 ──
        self.declare_parameter("fps", 3.0)
        self.declare_parameter("provider", "auto")  # udp | image_file | webcam | auto
        self.declare_parameter("udp_address", "udp://230.1.1.1:1720")
        self.declare_parameter("image_dir", "~/go2_test_images")
        self.declare_parameter("device_id", 0)
        self.declare_parameter("ffmpeg_timeout", 5.0)
        self.declare_parameter("max_failures", 10)

        fps = self.get_parameter("fps").value
        provider_name = self.get_parameter("provider").value

        # ── 创建相机后端 ──
        kwargs = {
            "udp_address": self.get_parameter("udp_address").value,
            "image_dir": self.get_parameter("image_dir").value,
            "device_id": self.get_parameter("device_id").value,
            "ffmpeg_timeout": self.get_parameter("ffmpeg_timeout").value,
            "max_failures": self.get_parameter("max_failures").value,
        }
        if provider_name == "auto":
            self.provider = create_default_provider(**kwargs)
        else:
            self.provider = create_provider(provider_name, **kwargs)

        self.bridge = CvBridge()
        self.pub = self.create_publisher(Image, "/camera/image_raw", 10)
        self.status_pub = self.create_publisher(String, "/camera/status", 10)
        self.timer = self.create_timer(1.0 / fps, self.capture)

        self.frame_count = 0
        self.fail_count = 0
        self.get_logger().info(
            f"📷 {provider_name} provider → /camera/image_raw @ {fps}Hz")

    def capture(self):
        frame = self.provider.get_frame()
        if frame is not None:
            msg = self.bridge.cv2_to_imgmsg(frame, "bgr8")
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "camera_link"
            self.pub.publish(msg)
            self.frame_count += 1
            self.fail_count = 0
            if self.frame_count % 30 == 0:
                self.get_logger().info(f"📷 {self.frame_count} 帧",
                                       throttle_duration_sec=30)
        else:
            self.fail_count += 1
            if self.fail_count == 1:
                self.get_logger().warn("⚠️  相机无数据", throttle_duration_sec=10)

        # 发布状态
        status = String()
        status.data = str(int(self.provider.is_healthy()))
        self.status_pub.publish(status)

    def destroy_node(self):
        self.provider.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = CameraCapture()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
