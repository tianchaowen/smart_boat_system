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
