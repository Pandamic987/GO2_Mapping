#!/usr/bin/env python3
"""
Go2 垃圾检测节点 — Qwen3.7-Plus API
增强: 巡逻模式自适应采样 / 成本统计 / 去重 / 错误恢复
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
import base64, json, os, time, hashlib
from openai import OpenAI


class QwenTrashDetector(Node):
    def __init__(self):
        super().__init__("qwen_trash_detector")

        # ── API 配置 ──
        self.api_key = os.getenv("DASHSCOPE_API_KEY", "")
        if not self.api_key:
            self.get_logger().error("❌ DASHSCOPE_API_KEY 未设置!")
            raise RuntimeError("Missing DASHSCOPE_API_KEY")

        self.client = OpenAI(
            api_key=self.api_key,
            base_url="https://dashscope.aliyuncs.com/compatible-mode/v1",
            timeout=15.0,  # 必须显式设置，否则 API 调用可能无限挂起
            max_retries=0,  # 由我们自己的指数退避逻辑处理
        )

        # ── 参数 ──
        self.declare_parameter("capture_interval", 3.0)
        self.declare_parameter("inspect_interval", 1.0)      # 检视点快速采样
        self.declare_parameter("patrol_interval", 10.0)       # 巡逻慢速采样
        self.declare_parameter("confidence_threshold", 0.5)
        self.declare_parameter("model", "qwen3.7-plus")
        self.declare_parameter("dedup_window_sec", 60.0)      # 去重窗口
        self.declare_parameter("max_retries", 3)              # API 最大重试

        self.interval = self.get_parameter("capture_interval").value
        self.inspect_interval = self.get_parameter("inspect_interval").value
        self.patrol_interval = self.get_parameter("patrol_interval").value
        self.model = self.get_parameter("model").value
        self.dedup_window = self.get_parameter("dedup_window_sec").value
        self.max_retries = self.get_parameter("max_retries").value

        # ── 订阅 ──
        self.bridge = CvBridge()
        self.sub = self.create_subscription(Image, "/camera/image_raw", self.image_cb, 10)
        self.state_sub = self.create_subscription(String, "/patrol/state", self.state_cb, 10)

        # ── 发布 ──
        self.result_pub = self.create_publisher(String, "/detection/trash", 10)
        self.alert_pub = self.create_publisher(String, "/detection/alert", 10)
        self.cost_pub = self.create_publisher(String, "/detection/cost", 10)

        # ── 状态 ──
        self.latest_frame = None
        self.patrol_state = "IDLE"
        self.current_interval = self.interval
        self.last_detect_time = 0.0
        self._retry_delay = 1.0  # 指数退避初始延迟

        # 去重: 存储最近检测的 (hash, timestamp)
        self._recent_detections = []  # [(img_hash, timestamp), ...]

        # 成本统计
        self.cost_stats = {
            "total_calls": 0,
            "total_tokens": 0,
            "total_cost_est": 0.0,  # 估算 ¥
            "last_call_time": 0.0,
        }

        # 截图目录
        self.save_dir = os.path.expanduser("~/go2_patrol_images")
        os.makedirs(self.save_dir, exist_ok=True)

        # 定时器
        self.timer = self.create_timer(1.0, self.timer_cb)

        self.get_logger().info(
            f"✅ Qwen: model={self.model} | "
            f"patrol_interval={self.patrol_interval}s | "
            f"inspect_interval={self.inspect_interval}s | "
            f"dedup={self.dedup_window}s")

    # ═══════════════════════════════════════════════════════════════
    # 回调
    # ═══════════════════════════════════════════════════════════════

    def image_cb(self, msg: Image):
        try:
            self.latest_frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception:
            self.latest_frame = None

    def state_cb(self, msg: String):
        self.patrol_state = msg.data
        # 根据巡逻状态调整采样间隔
        if self.patrol_state == "PATROLLING":
            self.current_interval = self.patrol_interval
        elif self.patrol_state == "INSPECTING":
            self.current_interval = self.inspect_interval
        else:
            self.current_interval = self.interval  # 默认慢速

    # ═══════════════════════════════════════════════════════════════
    # 主循环
    # ═══════════════════════════════════════════════════════════════

    def timer_cb(self):
        now = time.time()
        # IDLE/PAUSED 时不检测
        if self.patrol_state in ("IDLE", "PAUSED"):
            return
        if now - self.last_detect_time < self.current_interval:
            return
        if self.latest_frame is None:
            return

        self.last_detect_time = now
        self.detect_trash(self.latest_frame)

    # ═══════════════════════════════════════════════════════════════
    # 检测
    # ═══════════════════════════════════════════════════════════════

    def detect_trash(self, image, retry_count=0):
        import cv2

        # 压缩图片
        h, w = image.shape[:2]
        if w > 640:
            scale = 640.0 / w
            image = cv2.resize(image, (640, int(h * scale)))
        _, buffer = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 75])
        img_b64 = base64.b64encode(buffer).decode()

        # 去重检查
        img_hash = hashlib.md5(buffer).hexdigest()
        if self._is_duplicate(img_hash):
            self.get_logger().debug("⏭  去重跳过")
            return

        prompt = """你是一个地面垃圾检测助手。分析这张机器狗前向相机拍摄的图片。
判断地面上是否有: 塑料瓶、易拉罐、纸团、塑料袋、烟头、果皮、包装盒、废弃口罩等。
用 JSON 回复(只返回JSON):
{"has_trash": true/false, "items": [{"type": "类别", "confidence": 0.0-1.0, "position": "位置描述"}], "summary": "一句话"}
无垃圾时: {"has_trash": false, "items": [], "summary": "未检测到垃圾"}"""

        try:
            start = time.time()
            response = self.client.chat.completions.create(
                model=self.model,
                messages=[{
                    "role": "user",
                    "content": [
                        {"type": "image_url",
                         "image_url": {"url": f"data:image/jpeg;base64,{img_b64}"}},
                        {"type": "text", "text": prompt},
                    ]
                }],
                max_tokens=500, temperature=0.1,
            )

            elapsed = time.time() - start
            result_text = response.choices[0].message.content
            usage = response.usage

            # 更新成本
            self.cost_stats["total_calls"] += 1
            if usage:
                self.cost_stats["total_tokens"] += usage.total_tokens
                # Qwen3.7-Plus: ¥0.004/1K input, ¥0.012/1K output (估算)
                cost = (usage.prompt_tokens * 0.004 + usage.completion_tokens * 0.012) / 1000
                self.cost_stats["total_cost_est"] += cost
            self.cost_stats["last_call_time"] = elapsed
            self._retry_delay = 1.0  # 成功后重置退避

            result = self.parse_result(result_text)
            if result and result.get("has_trash"):
                self._recent_detections.append((img_hash, time.time()))
                self.on_trash_detected(result, image, elapsed)
            self.publish_cost()

        except Exception as e:
            self.get_logger().error(f"API 调用失败: {e}")
            if retry_count < self.max_retries:
                delay = self._retry_delay * (2 ** retry_count)
                self.get_logger().info(f"🔄 {delay:.0f}s 后重试 ({retry_count+1}/{self.max_retries})")
                time.sleep(delay)
                self.detect_trash(image, retry_count + 1)
            self._retry_delay = min(self._retry_delay * 2, 30.0)

    # ═══════════════════════════════════════════════════════════════
    # 去重
    # ═══════════════════════════════════════════════════════════════

    def _is_duplicate(self, img_hash: str) -> bool:
        now = time.time()
        # 清理过期记录
        self._recent_detections = [
            (h, t) for h, t in self._recent_detections
            if now - t < self.dedup_window
        ]
        return any(h == img_hash for h, _ in self._recent_detections)

    # ═══════════════════════════════════════════════════════════════
    # 结果处理
    # ═══════════════════════════════════════════════════════════════

    def parse_result(self, text: str) -> dict | None:
        try:
            return json.loads(text)
        except json.JSONDecodeError:
            import re
            match = re.search(r"\{[\s\S]*\}", text)
            if match:
                try:
                    return json.loads(match.group())
                except json.JSONDecodeError:
                    pass
        self.get_logger().warning(f"无法解析: {text[:200]}")
        return None

    def on_trash_detected(self, result, image, elapsed):
        import cv2
        timestamp = time.strftime("%Y%m%d_%H%M%S")
        items = result.get("items", [])
        summary = result.get("summary", "检测到垃圾")

        # 保存截图
        filename = f"{timestamp}_trash.jpg"
        filepath = os.path.join(self.save_dir, filename)
        cv2.imwrite(filepath, image)
        self.get_logger().warning(f"🚯 {summary} → {filepath}")

        # 发布告警
        alert_msg = String()
        alert_msg.data = json.dumps({
            "timestamp": timestamp,
            "items": items,
            "summary": summary,
            "image_path": filepath,
            "api_latency_s": round(elapsed, 1),
            "patrol_state": self.patrol_state,
        }, ensure_ascii=False)
        self.alert_pub.publish(alert_msg)
        self.result_pub.publish(String(data=summary))

    def publish_cost(self):
        msg = String()
        msg.data = json.dumps(self.cost_stats, ensure_ascii=False)
        self.cost_pub.publish(msg)


def main():
    rclpy.init()
    node = QwenTrashDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
