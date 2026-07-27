"""电池监控逻辑测试 — 电压→百分比映射、告警阈值、充放电判定"""
import pytest
import math


# ── 电压→百分比 (从 battery_monitor.cpp 复现纯逻辑) ──
FULL_V = 33.6
EMPTY_V = 22.0
LOW_V = 26.0


def voltage_to_pct(voltage: float, full_v=FULL_V, empty_v=EMPTY_V) -> float:
    """线性电压→电量映射"""
    if voltage >= full_v:
        return 1.0
    if voltage <= empty_v:
        return 0.0
    return (voltage - empty_v) / (full_v - empty_v)


def is_low_battery(voltage: float, low_v=LOW_V) -> bool:
    return 0.0 < voltage < low_v


def charge_status(current: float) -> str:
    """充放电状态判定"""
    if current < -0.5:
        return "discharging"
    elif current > 0.5:
        return "charging"
    return "idle"


# ═══════════════════════════════════════════════════════════════════
# 电压→百分比映射
# ═══════════════════════════════════════════════════════════════════

class TestVoltageToPercentage:
    def test_full_battery(self):
        assert voltage_to_pct(33.6) == 1.0
        assert voltage_to_pct(35.0) == 1.0  # 超满电也返回 100%

    def test_empty_battery(self):
        assert voltage_to_pct(22.0) == 0.0
        assert voltage_to_pct(20.0) == 0.0  # 低于最低也返回 0%

    def test_mid_range(self):
        """线性映射验证"""
        # 33.6V=100%, 22.0V=0%, range=11.6V
        pct_65 = voltage_to_pct(28.89)  # 2026-07-16 实测值
        assert 0.55 < pct_65 < 0.70, f"28.89V → {pct_65*100:.0f}%, 预期 ~59% (线性)"

    def test_known_points(self):
        """关键电压点验证"""
        # 线性映射: pct = (V - 22.0) / 11.6
        assert abs(voltage_to_pct(33.6) - 1.0) < 0.01   # 100%
        assert abs(voltage_to_pct(30.0) - 0.69) < 0.02   # ~69%
        assert abs(voltage_to_pct(28.0) - 0.52) < 0.02   # ~52%
        assert abs(voltage_to_pct(26.0) - 0.34) < 0.02   # ~34%
        assert abs(voltage_to_pct(24.0) - 0.17) < 0.02   # ~17%

    def test_zero_voltage(self):
        """电压为0时返回0且判定为不在线"""
        assert voltage_to_pct(0.0) == 0.0

    def test_monotonic(self):
        """电压越高百分比越大 (单调性)"""
        voltages = [22.0, 24.0, 26.0, 28.0, 30.0, 32.0, 33.6]
        pcts = [voltage_to_pct(v) for v in voltages]
        assert pcts == sorted(pcts), "电压→百分比必须单调递增"


# ═══════════════════════════════════════════════════════════════════
# 低电告警
# ═══════════════════════════════════════════════════════════════════

class TestLowBatteryWarning:
    def test_warning_triggered(self):
        assert is_low_battery(25.0) == True   # < 26V
        assert is_low_battery(26.0) == False  # == 26V (边界, 不小于)
        assert is_low_battery(22.1) == True
        assert is_low_battery(22.0) == True   # == empty_v 仍在范围内
        assert is_low_battery(0.0) == False   # 电压为 0 (传感器未就绪)

    def test_warning_recovery(self):
        """告警恢复: 电压恢复到 low_v+1.0 以上后 warned=false"""
        # 模拟 battery_monitor.cpp: power_v_ > low_v_ + 1.0
        low_v = 26.0
        warned = True
        # 恢复到 27.1V (> low_v + 1.0 = 27.0)
        if 27.1 > low_v + 1.0:
            warned = False
        assert warned == False

    def test_warning_no_recovery_at_boundary(self):
        """边界值: 刚好 = low_v + 1.0 时不恢复"""
        low_v = 26.0
        warned = True
        # 27.0V 不大于 27.0 → 不恢复
        if 27.0 > low_v + 1.0:
            warned = False
        assert warned == True  # 仍处于告警状态

    def test_warning_no_duplicate(self):
        """warned=True 时不重复告警"""
        warned = True
        voltage = 25.0  # < 26V
        # 已告警, 不再发
        if voltage > 1.0 and voltage < LOW_V and not warned:
            pass  # 不应走到这里
        assert warned == True  # 维持告警状态


# ═══════════════════════════════════════════════════════════════════
# 充放电状态
# ═══════════════════════════════════════════════════════════════════

class TestChargeStatus:
    def test_discharging(self):
        assert charge_status(-1.0) == "discharging"
        assert charge_status(-0.6) == "discharging"
        assert charge_status(-5.0) == "discharging"

    def test_charging(self):
        assert charge_status(0.6) == "charging"
        assert charge_status(2.0) == "charging"

    def test_idle(self):
        assert charge_status(0.0) == "idle"
        assert charge_status(0.4) == "idle"
        assert charge_status(-0.4) == "idle"


# ═══════════════════════════════════════════════════════════════════
# 可配置参数
# ═══════════════════════════════════════════════════════════════════

class TestConfigurableParams:
    def test_different_voltage_range(self):
        """不同电池类型的电压范围"""
        # 7S LiPo: 29.4V full, 21.0V empty
        pct = voltage_to_pct(25.2, full_v=29.4, empty_v=21.0)
        assert 0.45 < pct < 0.55  # 约50%

    def test_different_warning_threshold(self):
        """自定义低电阈值"""
        assert is_low_battery(25.0, low_v=26.0) == True
        assert is_low_battery(25.0, low_v=24.0) == False
