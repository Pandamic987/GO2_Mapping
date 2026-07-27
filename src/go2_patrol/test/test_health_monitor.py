"""健康监控逻辑测试 — TopicWatchdog 状态机"""
import time
import pytest

# 从 health_monitor.py 复现 TopicWatchdog (免 ROS2 依赖)
class TopicWatchdog:
    def __init__(self, name: str, max_interval: float, critical: bool = True):
        self.name = name
        self.max_interval = max_interval
        self.critical = critical
        self.last_seen = 0.0
        self.rate = 0.0

    def heartbeat(self, now: float = None):
        if now is None:
            now = time.time()
        if self.last_seen > 0:
            dt = now - self.last_seen
            self.rate = 1.0 / dt if dt > 0 else 0.0
        self.last_seen = now

    def check(self, now: float) -> str:
        if self.last_seen == 0:
            return "dead"
        elapsed = now - self.last_seen
        if elapsed > self.max_interval * 3:
            return "dead"
        elif elapsed > self.max_interval * 1.5:
            return "stale"
        return "ok"


class TestTopicWatchdog:
    """TopicWatchdog 单元测试"""

    def test_initial_state_dead(self):
        wd = TopicWatchdog("/scan", 1.0)
        assert wd.check(time.time()) == "dead"  # 从未收到 → dead

    def test_healthy(self):
        wd = TopicWatchdog("/scan", 1.0)
        now = time.time()
        wd.heartbeat(now)
        # 立即检查 → ok
        assert wd.check(now + 0.1) == "ok"

    def test_stale(self):
        wd = TopicWatchdog("/scan", 1.0)  # max_interval=1s
        now = time.time()
        wd.heartbeat(now)
        # 1.6s 后检查 (>1.5×1s, <3×1s) → stale
        assert wd.check(now + 1.6) == "stale"

    def test_dead_after_timeout(self):
        wd = TopicWatchdog("/scan", 1.0)
        now = time.time()
        wd.heartbeat(now)
        # 3.5s 后检查 (>3×1s) → dead
        assert wd.check(now + 3.5) == "dead"

    def test_recovery(self):
        wd = TopicWatchdog("/scan", 1.0)
        now = time.time()
        wd.heartbeat(now)
        # 先进入 dead 状态
        assert wd.check(now + 4.0) == "dead"
        # heartbeat 恢复
        wd.heartbeat(now + 4.1)
        assert wd.check(now + 4.2) == "ok"

    def test_rate_calculation(self):
        wd = TopicWatchdog("/imu", 0.5)  # 期望 0.5s 间隔
        t0 = 1000.0
        wd.heartbeat(t0)
        assert wd.rate == 0.0  # 第一次无法计算
        wd.heartbeat(t0 + 0.1)  # 100ms 间隔 → 10Hz
        assert 9.0 < wd.rate < 11.0, f"期望 ~10Hz, 实际 {wd.rate}Hz"

    def test_rate_after_gap(self):
        wd = TopicWatchdog("/scan", 1.0)
        t0 = 1000.0
        wd.heartbeat(t0)
        wd.heartbeat(t0 + 0.2)   # 200ms → 5Hz
        assert 4.0 < wd.rate < 6.0

    def test_low_frequency_topic(self):
        """低频 topic (如 /battery_status @ 1Hz)"""
        wd = TopicWatchdog("/battery_status", 2.0)  # 允许 2s 间隔
        t0 = 1000.0
        wd.heartbeat(t0)
        wd.heartbeat(t0 + 1.5)  # 1.5s 间隔正常
        assert wd.check(t0 + 2.0) == "ok"      # 2s 后仍 ok (elapsed=0.5s)
        # stale: elapsed > 1.5×2=3s → 需要 t0+4.6 (4.6-1.5=3.1s > 3s)
        assert wd.check(t0 + 4.6) == "stale"
        # dead:  elapsed > 3×2=6s → 需要 t0+8.0 (8.0-1.5=6.5s > 6s)
        assert wd.check(t0 + 8.0) == "dead"

    def test_critical_vs_noncritical(self):
        """critical 标志独立存储，不影响检测逻辑"""
        wd_crit = TopicWatchdog("/scan", 1.0, critical=True)
        wd_norm = TopicWatchdog("/battery", 2.0, critical=False)
        assert wd_crit.critical == True
        assert wd_norm.critical == False
        # 两者检测逻辑一致
        t = time.time()
        wd_crit.heartbeat(t)
        wd_norm.heartbeat(t)
        assert wd_crit.check(t + 0.5) == "ok"
        assert wd_norm.check(t + 0.5) == "ok"

    def test_multiple_heartbeats(self):
        """连续 heartbeat 不影响状态"""
        wd = TopicWatchdog("/scan", 1.0)
        t = time.time()
        for i in range(10):
            wd.heartbeat(t + i * 0.1)  # 10Hz
        assert wd.check(t + 0.95) == "ok"
        assert 9.0 < wd.rate < 11.0


class TestHealthCheckIntegration:
    """多 watchdog 协同测试"""

    def test_all_healthy(self):
        wds = {
            "scan": TopicWatchdog("/scan", 1.0),
            "odom": TopicWatchdog("/odometry/filtered", 0.5),
            "battery": TopicWatchdog("/battery_status", 2.0, critical=False),
        }
        now = time.time()
        for wd in wds.values():
            wd.heartbeat(now)

        results = {name: wd.check(now + 0.2) for name, wd in wds.items()}
        assert all(r == "ok" for r in results.values()), results

    def test_one_dead(self):
        wds = {
            "scan": TopicWatchdog("/scan", 1.0),
            "odom": TopicWatchdog("/odometry/filtered", 0.5),
        }
        now = time.time()
        wds["scan"].heartbeat(now)
        wds["odom"].heartbeat(now)

        # scan 超时，odom 正常
        results = {
            "scan": wds["scan"].check(now + 4.0),
            "odom": wds["odom"].check(now + 0.6),
        }
        assert results["scan"] == "dead"
        assert results["odom"] == "ok"

    def test_critical_topics_matter(self):
        """关键 topic 死亡要触发 all_ok=false"""
        wds = {
            "scan": TopicWatchdog("/scan", 1.0, critical=True),
            "battery": TopicWatchdog("/battery_status", 2.0, critical=False),
        }
        now = time.time()
        wds["scan"].heartbeat(now)
        wds["battery"].heartbeat(now)

        results = {n: w.check(now + 4.0) for n, w in wds.items()}
        critical_fail = any(
            results[n] != "ok" and wds[n].critical for n in wds)
        assert critical_fail == True  # scan 是关键 topic 且在此时已 dead
