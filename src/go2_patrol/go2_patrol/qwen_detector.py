#!/usr/bin/env python3
"""
Go2 垃圾检测节点 — 通过 Qwen3.7-Plus API 识别地面垃圾
订阅 /camera/image_raw → 定时抽样 → 调 Qwen API → 发布 /detection/trash
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
import base64
import json
import os
import time
from openai import OpenAI


class QwenTrashDetector(Node):
    def __init__(self):
        super().__init__("qwen_trash_detector")

        # API 配置
        self.api_key = os.getenv("DASHSCOPE_API_KEY", "")
        if not self.api_key:
            self.get_logger().error("❌ DASHSCOPE_API_KEY 未设置!")
            self.get_logger().error("   export DASHSCOPE_API_KEY='sk-...'")
            raise RuntimeError("Missing DASHSCOPE_API_KEY")

        self.client = OpenAI(
            api_key=self.api_key,
            base_url="https://dashscope.aliyuncs.com/compatible-mode/v1",
        )

        # 可调参数
        self.declare_parameter("capture_interval", 3.0)    # 巡逻时采样间隔(秒)
        self.declare_parameter("confidence_threshold", 0.5) # 置信度阈值
        self.declare_parameter("model", "qwen3.7-plus")

        self.interval = self.get_parameter("capture_interval").value
        self.model = self.get_parameter("model").value

        # 订阅相机图像
        self.bridge = CvBridge()
        self.sub = self.create_subscription(
            Image, "/camera/image_raw", self.image_cb, 10
        )

        # 发布检测结果
        self.result_pub = self.create_publisher(String, "/detection/trash", 10)
        self.alert_pub = self.create_publisher(String, "/detection/alert", 10)

        # 定时检测
        self.last_detect_time = 0
        self.timer = self.create_timer(1.0, self.timer_cb)

        # 保存截图目录
        self.save_dir = os.path.expanduser("~/go2_patrol_images")
        os.makedirs(self.save_dir, exist_ok=True)

        self.get_logger().info(f"✅ Qwen检测器就绪: model={self.model}, interval={self.interval}s")

    def image_cb(self, msg: Image):
        """接收图像，仅保存最新一帧"""
        try:
            self.latest_frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            self.get_logger().error(f"图像转换失败: {e}")
            self.latest_frame = None

    def timer_cb(self):
        """每 interval 秒检测一次"""
        now = time.time()
        if now - self.last_detect_time < self.interval:
            return
        if not hasattr(self, "latest_frame") or self.latest_frame is None:
            return

        self.last_detect_time = now
        self.detect_trash(self.latest_frame)

    def detect_trash(self, image):
        """将图片发送给 Qwen API 进行垃圾检测"""
        import cv2

        # 压缩图片以加快传输 (640px宽)
        h, w = image.shape[:2]
        if w > 640:
            scale = 640.0 / w
            image = cv2.resize(image, (640, int(h * scale)))
        _, buffer = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 75])
        img_b64 = base64.b64encode(buffer).decode()

        prompt = """你是一个地面垃圾检测助手。请分析这张从机器狗前向相机拍摄的图片。

请判断图片中地面上是否有以下类型的垃圾：
- 塑料瓶、易拉罐、纸团、塑料袋、烟头、果皮、包装盒、废弃口罩
- 或者其他不属于地面自然环境的人造物品

请用 JSON 格式回复（只返回JSON，不要其他文字）：
{
  "has_trash": true/false,
  "items": [
    {"type": "垃圾类别", "confidence": 0.0-1.0, "position": "图片中的大致位置描述"}
  ],
  "summary": "一句话总结"
}

如果没有垃圾，返回：
{"has_trash": false, "items": [], "summary": "未检测到垃圾"}"""

        try:
            start = time.time()
            response = self.client.chat.completions.create(
                model=self.model,
                messages=[{
                    "role": "user",
                    "content": [
                        {"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,{img_b64}"}},
                        {"type": "text", "text": prompt},
                    ]
                }],
                max_tokens=500,
                temperature=0.1,
            )

            elapsed = time.time() - start
            result_text = response.choices[0].message.content
            self.get_logger().info(f"API 响应 ({elapsed:.1f}s): {result_text[:100]}...")

            # 解析结果
            result = self.parse_result(result_text)
            if result and result.get("has_trash"):
                self.on_trash_detected(result, image, elapsed)

        except Exception as e:
            self.get_logger().error(f"API 调用失败: {e}")

    def parse_result(self, text: str) -> dict:
        """从 Qwen 回复中提取 JSON"""
        try:
            # 尝试直接解析
            return json.loads(text)
        except json.JSONDecodeError:
            # 尝试提取 JSON 块
            import re
            match = re.search(r"\{[\s\S]*\}", text)
            if match:
                try:
                    return json.loads(match.group())
                except json.JSONDecodeError:
                    pass
        self.get_logger().warn(f"无法解析 API 回复: {text[:200]}")
        return None

    def on_trash_detected(self, result, image, elapsed):
        """垃圾检测后的处理：保存截图 + 发布告警"""
        import cv2

        timestamp = time.strftime("%Y%m%d_%H%M%S")
        items = result.get("items", [])
        summary = result.get("summary", "检测到垃圾")

        # 保存截图
        filename = f"{timestamp}_trash.jpg"
        filepath = os.path.join(self.save_dir, filename)
        cv2.imwrite(filepath, image)
        self.get_logger().warn(f"🚯 垃圾! {summary} → 截图: {filepath}")

        # 发布 ROS2 消息
        alert_msg = String()
        alert_msg.data = json.dumps({
            "timestamp": timestamp,
            "items": items,
            "summary": summary,
            "image_path": filepath,
            "api_latency_s": round(elapsed, 1),
        }, ensure_ascii=False)
        self.alert_pub.publish(alert_msg)
        self.result_pub.publish(String(data=summary))


def main():
    rclpy.init()
    node = QwenTrashDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
