#!/usr/bin/env python3
"""
Go2 相机抽象层 — 多后端统一接口
支持: UDP 组播 / 本地图片文件 / USB 摄像头 / Unitree SDK
"""
import os
import cv2
import time
import glob
import subprocess
import tempfile
import numpy as np
from abc import ABC, abstractmethod


class CameraProvider(ABC):
    """相机后端抽象基类"""

    @abstractmethod
    def get_frame(self) -> np.ndarray | None:
        """获取一帧 BGR 图像，失败返回 None"""
        ...

    @abstractmethod
    def is_healthy(self) -> bool:
        """后端是否正常工作"""
        ...

    def close(self):
        """清理资源"""
        pass


# ═══════════════════════════════════════════════════════════════
# UDP 组播后端 (现有方案)
# ═══════════════════════════════════════════════════════════════

class UDPCameraProvider(CameraProvider):
    def __init__(self, udp_address="udp://230.1.1.1:1720", timeout=5.0):
        self.udp = udp_address
        self.timeout = timeout
        self._last_ok = False
        self._fail_count = 0

    def get_frame(self):
        tmpfile = os.path.join(tempfile.gettempdir(), f"go2_udp_frame_{os.getpid()}.jpg")
        cmd = [
            "ffmpeg", "-loglevel", "error",
            "-timeout", str(int(self.timeout * 1000000)),
            "-i", self.udp, "-vframes", "1",
            "-f", "image2", "-y", tmpfile,
        ]
        try:
            subprocess.run(cmd, timeout=self.timeout + 2, check=False)
            if os.path.exists(tmpfile) and os.path.getsize(tmpfile) > 100:
                img = cv2.imread(tmpfile)
                if img is not None and img.size > 0:
                    self._last_ok = True
                    self._fail_count = 0
                    return img
            self._fail_count += 1
            self._last_ok = False
            return None
        except subprocess.TimeoutExpired:
            self._fail_count += 1
            self._last_ok = False
            return None
        finally:
            if os.path.exists(tmpfile):
                os.remove(tmpfile)

    def is_healthy(self):
        return self._last_ok and self._fail_count < 3


# ═══════════════════════════════════════════════════════════════
# 本地图片文件后端 (离线测试)
# ═══════════════════════════════════════════════════════════════

class ImageFileProvider(CameraProvider):
    def __init__(self, image_dir="~/go2_test_images", cycle=True):
        self.image_dir = os.path.expanduser(image_dir)
        self.cycle = cycle
        self._index = 0
        self._files = []
        self._refresh()

    def _refresh(self):
        os.makedirs(self.image_dir, exist_ok=True)
        patterns = ["*.jpg", "*.jpeg", "*.png", "*.bmp"]
        self._files = []
        for pat in patterns:
            self._files.extend(sorted(glob.glob(os.path.join(self.image_dir, pat))))
            self._files.extend(sorted(glob.glob(os.path.join(self.image_dir, pat.upper()))))
        if not self._files:
            self._files = [self._create_placeholder()]

    def _create_placeholder(self):
        """生成占位图片：纯色 + 提示文字"""
        os.makedirs(self.image_dir, exist_ok=True)
        path = os.path.join(self.image_dir, "_placeholder.jpg")
        img = np.ones((480, 640, 3), dtype=np.uint8) * 60
        cv2.putText(img, "Go2 Camera Offline", (100, 220),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 255), 2)
        cv2.putText(img, "Place test images in ~/go2_test_images/", (30, 260),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 200), 1)
        cv2.imwrite(path, img)
        return path

    def get_frame(self):
        if self._index >= len(self._files):
            if self.cycle:
                self._index = 0
                self._refresh()
            else:
                return None
        path = self._files[self._index]
        self._index += 1
        img = cv2.imread(path)
        if img is not None and img.size > 0:
            # Resize to a reasonable size for API upload (max 1280px wide)
            h, w = img.shape[:2]
            if w > 1280:
                scale = 1280.0 / w
                img = cv2.resize(img, (1280, int(h * scale)))
            return img
        return None

    def is_healthy(self):
        return len(self._files) > 0

    def file_count(self):
        return len(self._files)


# ═══════════════════════════════════════════════════════════════
# USB 摄像头后端 (本地测试)
# ═══════════════════════════════════════════════════════════════

class WebcamProvider(CameraProvider):
    def __init__(self, device_id=0, width=640, height=480):
        self.device_id = device_id
        self.width = width
        self.height = height
        self._cap = None
        self._init()

    def _init(self):
        self._cap = cv2.VideoCapture(self.device_id)
        if self._cap.isOpened():
            self._cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
            self._cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)

    def get_frame(self):
        if self._cap is None or not self._cap.isOpened():
            self._init()
            if self._cap is None or not self._cap.isOpened():
                return None
        ret, frame = self._cap.read()
        return frame if ret else None

    def is_healthy(self):
        return self._cap is not None and self._cap.isOpened()

    def close(self):
        if self._cap:
            self._cap.release()
            self._cap = None


# ═══════════════════════════════════════════════════════════════
# Unitree SDK 后端 (需 unitree_sdk2py)
# 安装: pip install unitree_sdk2py
# ═══════════════════════════════════════════════════════════════

class SDKCameraProvider(CameraProvider):
    """Unitree VideoClient API 1001 — 直接 DDS RPC 获取 JPEG 帧"""
    def __init__(self, timeout=3.0):
        self.timeout = timeout
        self._client = None
        self._init_attempted = False
        self._last_frame = None

    def _init(self):
        if self._init_attempted:
            return
        self._init_attempted = True
        try:
            from unitree_sdk2py.go2.video.video_client import VideoClient
            self._client = VideoClient()
            self._client.SetTimeout(self.timeout)
            self._client.Init()
        except ImportError:
            pass  # SDK 未安装
        except Exception:
            self._client = None

    def get_frame(self):
        self._init()
        if self._client is None:
            return None
        try:
            code, data = self._client.GetImageSample()
            if code == 0 and data:
                import numpy as np
                img = cv2.imdecode(
                    np.frombuffer(bytes(data), dtype=np.uint8),
                    cv2.IMREAD_COLOR)
                if img is not None and img.size > 0:
                    self._last_frame = img
                    return img
        except Exception:
            pass
        return self._last_frame  # 失败时返回上一帧

    def is_healthy(self):
        return self._client is not None and self._last_frame is not None

    def close(self):
        self._client = None
        self._last_frame = None


# ═══════════════════════════════════════════════════════════════
# 混合降级后端
# ═══════════════════════════════════════════════════════════════

class FallbackProvider(CameraProvider):
    """主后端失败 N 次后自动切换到备用后端"""
    def __init__(self, primary: CameraProvider, fallback: CameraProvider,
                 max_failures=10, recovery_interval=30.0):
        self.primary = primary
        self.fallback = fallback
        self.max_failures = max_failures
        self.recovery_interval = recovery_interval
        self._fail_count = 0
        self._using_fallback = False
        self._last_recovery_check = 0.0

    def get_frame(self):
        if self._using_fallback:
            now = time.time()
            if now - self._last_recovery_check > self.recovery_interval:
                self._last_recovery_check = now
                frame = self.primary.get_frame()
                if frame is not None:
                    self._using_fallback = False
                    self._fail_count = 0
                    return frame
            return self.fallback.get_frame()
        else:
            frame = self.primary.get_frame()
            if frame is not None:
                self._fail_count = 0
                return frame
            self._fail_count += 1
            if self._fail_count >= self.max_failures:
                self._using_fallback = True
                self._last_recovery_check = time.time()
            return None

    def is_healthy(self):
        if self._using_fallback:
            return self.fallback.is_healthy()
        return self.primary.is_healthy()

    def close(self):
        self.primary.close()
        self.fallback.close()


# ═══════════════════════════════════════════════════════════════
# 工厂函数
# ═══════════════════════════════════════════════════════════════

def create_provider(name: str, **kwargs) -> CameraProvider:
    """根据名称创建相机后端"""
    providers = {
        "udp": lambda: UDPCameraProvider(
            udp_address=kwargs.get("udp_address", "udp://230.1.1.1:1720"),
            timeout=kwargs.get("ffmpeg_timeout", 5.0)),
        "image_file": lambda: ImageFileProvider(
            image_dir=kwargs.get("image_dir", "~/go2_test_images"),
            cycle=kwargs.get("cycle", True)),
        "webcam": lambda: WebcamProvider(
            device_id=kwargs.get("device_id", 0),
            width=kwargs.get("width", 640),
            height=kwargs.get("height", 480)),
        "sdk": lambda: SDKCameraProvider(
            timeout=kwargs.get("ffmpeg_timeout", 3.0)),
    }
    if name not in providers:
        raise ValueError(f"Unknown provider: {name}. Options: {list(providers.keys())}")
    return providers[name]()


def create_default_provider(**kwargs) -> CameraProvider:
    """创建默认相机：UDP 主 + 图片文件降级"""
    primary = create_provider("udp", **kwargs)
    fallback = create_provider("image_file", **kwargs)
    return FallbackProvider(primary, fallback,
                            max_failures=kwargs.get("max_failures", 10),
                            recovery_interval=kwargs.get("recovery_interval", 30.0))
