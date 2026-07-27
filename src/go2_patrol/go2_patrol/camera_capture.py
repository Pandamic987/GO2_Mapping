#!/usr/bin/env python3
"""
Go2 相机桥接节点 — ffmpeg 从 UDP 组播截帧 → ROS2 Image topic
Go2 前向相机通过 UDP 组播 230.1.1.1:1720 发送 H.264 视频流
本节点用 ffmpeg 周期截帧，发布到 /camera/image_raw
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import subprocess
import numpy as np
import tempfile
import os
import cv2


class CameraCapture(Node):
    def __init__(self):
        super().__init__("camera_capture")

        self.declare_parameter("fps", 3.0)                 # 截帧频率
        self.declare_parameter("udp_address", "udp://230.1.1.1:1720")
        self.declare_parameter("multicast_iface", "enP7s7")
        self.declare_parameter("ffmpeg_timeout", 5)        # 每次截帧超时(秒)

        self.fps = self.get_parameter("fps").value
        self.udp = self.get_parameter("udp_address").value
        self.iface = self.get_parameter("multicast_iface").value
        self.timeout = self.get_parameter("ffmpeg_timeout").value

        self.bridge = CvBridge()
        self.pub = self.create_publisher(Image, "/camera/image_raw", 10)
        self.timer = self.create_timer(1.0 / self.fps, self.capture)

        self.frame_count = 0
        self.get_logger().info(f"📷 相机桥接就绪: {self.udp} → /camera/image_raw @ {self.fps}Hz")

    def capture(self):
        """用 ffmpeg 抓一帧"""
        tmpfile = os.path.join(tempfile.gettempdir(), f"go2_frame_{os.getpid()}.jpg")

        cmd = [
            "ffmpeg",
            "-loglevel", "error",
            "-timeout", str(self.timeout * 1000000),  # 微秒
            "-i", self.udp,
            "-vframes", "1",
            "-f", "image2",
            "-y", tmpfile,
        ]

        try:
            subprocess.run(cmd, timeout=self.timeout + 2, check=False)
            if os.path.exists(tmpfile) and os.path.getsize(tmpfile) > 100:
                img = cv2.imread(tmpfile)
                if img is not None:
                    msg = self.bridge.cv2_to_imgmsg(img, "bgr8")
                    msg.header.stamp = self.get_clock().now().to_msg()
                    msg.header.frame_id = "camera_link"
                    self.pub.publish(msg)
                    self.frame_count += 1
                    if self.frame_count % 30 == 0:
                        self.get_logger().info(f"📷 已发布 {self.frame_count} 帧")
            else:
                self.get_logger().warn("UDP 视频流无数据，请确认机器狗已开机", throttle_duration_sec=10)

        except subprocess.TimeoutExpired:
            self.get_logger().warn("ffmpeg 超时", throttle_duration_sec=30)
        finally:
            if os.path.exists(tmpfile):
                os.remove(tmpfile)


def main():
    rclpy.init()
    node = CameraCapture()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
