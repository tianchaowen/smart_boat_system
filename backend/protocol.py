"""上下位机串口通信协议解析、通道元数据、A6 机械限位运动学与舵机校准规范。"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, asdict
from typing import Any, Dict, Optional, Tuple


@dataclass
class ChannelSpec:
    """单个传感器通道的物理量纲、量程与默认报警阈值定义。"""
    key: str
    name: str
    unit: str
    phys_min: float
    phys_max: float
    warn_low: Optional[float]
    warn_high: Optional[float]
    crit_low: Optional[float]
    crit_high: Optional[float]
    max_delta: float  # 单周期最大合理跳变幅度（用于突变检测）
    stuck_epsilon: float = 1e-4  # 判定卡死的最小变化阈值
    allow_steady_zero: bool = False  # 正常工况下是否允许长期为 0（如水位/横摇静态）


# 经 check_steering.py 与 check_fins.py 几何验算的无干涉舵机硬限位
RUDDER_SERVO_MAX_DEG: float = 34.0
FIN_SERVO_MAX_DEG: float = 30.0
LINK_WATCHDOG_MS: int = 3000

DEFAULT_CHANNELS: Dict[str, ChannelSpec] = {
    "heading": ChannelSpec(
        key="heading", name="航向角 (Yaw)", unit="°",
        phys_min=0.0, phys_max=360.0,
        warn_low=None, warn_high=None, crit_low=None, crit_high=None,
        max_delta=45.0, allow_steady_zero=True,
    ),
    "roll": ChannelSpec(
        key="roll", name="横摇角 (Roll)", unit="°",
        phys_min=-60.0, phys_max=60.0,
        warn_low=-18.0, warn_high=18.0, crit_low=-28.0, crit_high=28.0,
        max_delta=20.0, allow_steady_zero=False,
    ),
    "pitch": ChannelSpec(
        key="pitch", name="纵摇角 (Pitch)", unit="°",
        phys_min=-45.0, phys_max=45.0,
        warn_low=-15.0, warn_high=15.0, crit_low=-25.0, crit_high=25.0,
        max_delta=15.0, allow_steady_zero=False,
    ),
    "rpm": ChannelSpec(
        key="rpm", name="主机转速", unit="RPM",
        phys_min=0.0, phys_max=3500.0,
        warn_low=None, warn_high=2600.0, crit_low=None, crit_high=3000.0,
        max_delta=800.0, allow_steady_zero=True,
    ),
    "temp": ChannelSpec(
        key="temp", name="机舱温度", unit="°C",
        phys_min=-20.0, phys_max=130.0,
        warn_low=0.0, warn_high=65.0, crit_low=-10.0, crit_high=80.0,
        max_delta=12.0, allow_steady_zero=False,
    ),
    "water_level": ChannelSpec(
        key="water_level", name="舱底水位", unit="%",
        phys_min=0.0, phys_max=100.0,
        warn_low=None, warn_high=30.0, crit_low=None, crit_high=60.0,
        max_delta=25.0, allow_steady_zero=True,
    ),
    "voltage": ChannelSpec(
        key="voltage", name="供电电压", unit="V",
        phys_min=0.0, phys_max=20.0,
        warn_low=10.8, warn_high=13.5, crit_low=10.0, crit_high=14.5,
        max_delta=3.0, allow_steady_zero=False,
    ),
}

# Smart Boat A6 最终装配版（2S 7.4V 锂电 + DRV8833 耐压上限 10.8V + U1 TPS56339 EN UVLO ~6.7V）自适应电压阈值
BATTERY_2S_VOLTAGE_THRESHOLDS: Dict[str, float] = {
    "warn_low": 7.0,   # 2S 放电预警线（接近 U1 舵机降压 ~6.7V 使能门限）
    "crit_low": 6.6,   # 2S 严重欠压线（低于 3.3V/串且 U1 可能欠压关断）
    "warn_high": 8.6,  # 超过 2S 满电 8.4V 预警
    "crit_high": 9.6,  # 接近 DRV8833 10.8V 极限（含误接 3S 12V 电池），与下位机 9.6V 保护线一致
}


def compute_rudder_blade_angle(servo_deg: float) -> float:
    """v3.1/A6 船艉 10:16 四连杆转向运动学：由舵机臂角 (±34°) 计算真实舵片角 (+20.22°..-20.70°)。"""
    clamped = max(-RUDDER_SERVO_MAX_DEG, min(RUDDER_SERVO_MAX_DEG, float(servo_deg)))
    a = math.radians(clamped)
    x = 27.0 + 10.0 * math.sin(a)
    y = 26.0 - 10.0 * math.cos(a)
    dist = math.hypot(x + 32.0, y)
    if dist < 1e-6:
        return 0.0
    arg = max(-1.0, min(1.0, (dist * dist + 256.0 - 3481.0) / (32.0 * dist)))
    b = math.atan2(y, x + 32.0) - math.asin(arg)
    return round(math.degrees(b), 2)


def compute_fin_blade_angles(servo_deg: float) -> Tuple[float, float]:
    """v3.2/A6 船艏双臂差动减摇鳍运动学：返回 (右舷 -Y 鳍角, 左舷 +Y 鳍角)。"""
    clamped = max(-FIN_SERVO_MAX_DEG, min(FIN_SERVO_MAX_DEG, float(servo_deg)))
    a = math.radians(-clamped)
    results = []
    for k in (-1, 1):
        ux = 161.5
        uy = 8.0 * k * math.cos(a)
        uz = 48.0 + 8.0 * k * math.sin(a)
        lo, hi = -45.0, 45.0
        for _ in range(30):
            mid = 0.5 * (lo + hi)
            rad = math.radians(mid)
            vx = 172.0 - 8.0 * math.cos(rad)
            vy = 10.0 * k
            vz = 22.0 + 8.0 * math.sin(rad)
            d2 = (ux - vx) ** 2 + (uy - vy) ** 2 + (uz - vz) ** 2
            if d2 > 686.25:
                lo = mid
            else:
                hi = mid
        val = 0.5 * (lo + hi)
        results.append(0.0 if abs(val) < 1e-4 else round(val, 2))
    return results[0], results[1]


def default_servo_calibration() -> Dict[str, Any]:
    """返回 A6 载板默认舵机校准参数（严格位于机械无干涉限位内）。"""
    return {
        "rudder": {
            "center_us": 1500.0,
            "trim_deg": 0.0,
            "min_deg": -RUDDER_SERVO_MAX_DEG,
            "max_deg": RUDDER_SERVO_MAX_DEG,
            "reversed": False,
        },
        "fin": {
            "center_us": 1500.0,
            "trim_deg": 0.0,
            "min_deg": -FIN_SERVO_MAX_DEG,
            "max_deg": FIN_SERVO_MAX_DEG,
            "reversed": False,
        },
    }


def sanitize_servo_cal(channel: str, updates: Dict[str, Any], current: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    """校验并按机械硬限位裁剪单路舵机校准参数。"""
    if channel not in ("rudder", "fin"):
        raise ValueError(f"Unsupported servo channel: {channel}")
    hard_max = RUDDER_SERVO_MAX_DEG if channel == "rudder" else FIN_SERVO_MAX_DEG
    base = dict(default_servo_calibration()[channel])
    if current:
        base.update(current)

    center_us = float(updates.get("center_us", base["center_us"]))
    trim_deg = float(updates.get("trim_deg", base["trim_deg"]))
    min_deg = float(updates.get("min_deg", base["min_deg"]))
    max_deg = float(updates.get("max_deg", base["max_deg"]))
    reversed_flag = bool(updates.get("reversed", base["reversed"]))

    center_us = max(1200.0, min(1800.0, center_us))
    trim_deg = max(-15.0, min(15.0, trim_deg))
    min_deg = max(-hard_max, min(0.0, min_deg))
    max_deg = max(0.0, min(hard_max, max_deg))
    if min_deg > max_deg:
        min_deg, max_deg = -hard_max, hard_max

    return {
        "center_us": round(center_us, 1),
        "trim_deg": round(trim_deg, 2),
        "min_deg": round(min_deg, 2),
        "max_deg": round(max_deg, 2),
        "reversed": reversed_flag,
    }


def compute_servo_pulse_us(angle_deg: float, cal: Dict[str, Any], hard_max: float) -> int:
    """按校准参数与机械硬限位换算 50Hz 舵机 PWM 脉宽 (μs)。"""
    clamped = max(float(cal["min_deg"]), min(float(cal["max_deg"]), float(angle_deg)))
    clamped = max(-hard_max, min(hard_max, clamped))
    signed = -clamped if cal.get("reversed") else clamped
    effective = max(-hard_max, min(hard_max, signed + float(cal["trim_deg"])))
    pulse_us = float(cal["center_us"]) + effective * (2000.0 / 180.0)
    return int(round(max(500.0, min(2500.0, pulse_us))))


# Smart Boat A6 硬件关键电气与机械参数（严格对应 hardware/esp32_carrier_pcb_a6/04_核对/A6_全板清单.csv）
A6_PCB_PROFILE: Dict[str, Any] = {
    "board_rev": "A6",
    "board_size_mm": (100.0, 100.0),
    "mounting_holes": 0,
    "battery_cells": 2,
    "volt_divider_r1_kohm": 10.0,
    "volt_divider_r2_kohm": 1.8,
    "volt_divider_ratio": round((10.0 + 1.8) / 1.8, 4),
    "water_r34_kohm": 22.0,
    "water_pot_kohm": 10.0,
    "water_ref_max_mv": round(3300.0 * 10.0 / (22.0 + 10.0), 2),
    "servo_buck_ic": "TPS56339DDCR",
    "servo_buck_en_uvlo_rise_v": 6.7,
    "logic_buck_module": "TPS63070/XL63070",
    "rudder_servo_max_deg": RUDDER_SERVO_MAX_DEG,
    "rudder_blade_range_deg": (
        compute_rudder_blade_angle(RUDDER_SERVO_MAX_DEG),
        compute_rudder_blade_angle(-RUDDER_SERVO_MAX_DEG),
    ),
    "fin_servo_max_deg": FIN_SERVO_MAX_DEG,
    "link_watchdog_ms": LINK_WATCHDOG_MS,
}


def get_default_thresholds() -> Dict[str, Dict[str, Any]]:
    """返回所有通道的序列化默认配置。"""
    return {k: asdict(v) for k, v in DEFAULT_CHANNELS.items()}


def parse_telemetry_line(line: str) -> Optional[Dict[str, Any]]:
    """解析下位机上报的单行 JSON 遥测帧，无效帧返回 None。"""
    line = line.strip()
    if not line or not line.startswith("{"):
        return None
    try:
        data = json.loads(line)
    except json.JSONDecodeError:
        return None

    if not isinstance(data, dict) or data.get("type") != "telemetry":
        return None
    sensors = data.get("sensors")
    if not isinstance(sensors, dict):
        return None
    return data


def encode_command(cmd: str, **kwargs: Any) -> bytes:
    """将上位机控制指令编码为以换行符结尾的 UTF-8 JSON 字节流。"""
    payload = {"cmd": cmd, **kwargs}
    return (json.dumps(payload, separators=(",", ":")) + "\n").encode("utf-8")
