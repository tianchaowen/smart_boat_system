"""上下位机串口通信协议解析与通道元数据定义。"""

from __future__ import annotations

import json
from dataclasses import dataclass, asdict
from typing import Any, Dict, Optional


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

# Smart Boat A6 硬件关键电气参数（严格对应 hardware/A6_最终版/04_核对/A6_全板清单.csv）
A6_PCB_PROFILE: Dict[str, Any] = {
    "board_rev": "A6",
    "board_size_mm": (100.0, 100.0),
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
