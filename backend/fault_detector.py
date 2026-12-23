"""多路传感器故障监测与报警引擎。

支持检测五类核心故障/异常：
1. 断线故障 (DISCONNECT): 数值为 None / NaN 或超出传感器物理极限
2. 严重越限 / 预警越限 (CRIT_HIGH / CRIT_LOW / WARN_HIGH / WARN_LOW)
3. 传感器卡死 (STUCK): 连续 N 个采样周期数值无变化（排除允许稳态为 0 的通道）
4. 信号突变/毛刺 (SPIKE): 单周期跳变幅度超过物理最大变化率
5. 持续漂移 (DRIFT): 滑动窗口均值相对基线持续单向偏移
"""

from __future__ import annotations

import math
import time
from collections import deque
from dataclasses import dataclass, asdict
from typing import Any, Deque, Dict, List, Optional

from .protocol import BATTERY_2S_VOLTAGE_THRESHOLDS, ChannelSpec, DEFAULT_CHANNELS


@dataclass
class AlarmRecord:
    id: str
    channel: str
    channel_name: str
    fault_type: str
    severity: str  # "warning" | "critical"
    message: str
    value: Optional[float]
    timestamp: float
    acknowledged: bool = False
    active: bool = True


class FaultDetector:
    """多路数据实时故障监测、状态机与报警日志管理。"""

    def __init__(self, stuck_window: int = 15, drift_window: int = 30) -> None:
        self.specs: Dict[str, ChannelSpec] = {
            k: ChannelSpec(**asdict(v)) for k, v in DEFAULT_CHANNELS.items()
        }
        self.ignore_stuck = False
        self.stuck_window = stuck_window
        self.drift_window = drift_window

        self.history: Dict[str, Deque[Optional[float]]] = {
            k: deque(maxlen=max(stuck_window, drift_window)) for k in self.specs
        }
        self.active_alarms: Dict[str, AlarmRecord] = {}
        self.alarm_log: Deque[AlarmRecord] = deque(maxlen=200)
        self.ignored_alarms: Dict[str, AlarmRecord] = {}
        self._alarm_seq = 0

        # 多系统联合诊断与分步状态机状态
        self._timers: Dict[str, float] = {}
        self._prev_water: Optional[float] = None
        self._prev_fin_actual: Optional[float] = None
        self.pump_cmd: bool = False
        self.backup_start_cmd: bool = False
        self.breaker_cmd: bool = False
        self.bilge_state: str = "正常"
        self.power_state: str = "主电源正常"
        self.cooling_state: str = "正常"
        self.propulsion_state: str = "正常"
        self.rudder_state: str = "正常"
        self.fin_state: str = "正常"
        self.safety_state: str = "正常"

    def update_threshold(self, channel: str, updates: Dict[str, Any]) -> Dict[str, Any]:
        if channel not in self.specs:
            raise KeyError(f"Unknown channel: {channel}")
        spec = self.specs[channel]
        for field in ("warn_low", "warn_high", "crit_low", "crit_high"):
            if field in updates:
                val = updates[field]
                setattr(spec, field, float(val) if val is not None and val != "" else None)
        return asdict(spec)

    def _raise_alarm(
        self,
        channel: str,
        fault_type: str,
        severity: str,
        message: str,
        value: Optional[float],
        now: float,
    ) -> None:
        alarm_key = f"{channel}:{fault_type}"
        ignored = self.ignored_alarms.get(alarm_key)
        if ignored:
            if ignored.severity == "critical" or severity != "critical":
                return
            # A warning must not hide a later escalation.
            del self.ignored_alarms[alarm_key]
        if alarm_key in self.active_alarms:
            # 更新当前值、文案与时间，不重复刷屏日志
            self.active_alarms[alarm_key].severity = severity
            self.active_alarms[alarm_key].value = value
            self.active_alarms[alarm_key].message = message
            return

        self._alarm_seq += 1
        subsystem_names = {
            "cooling": "主机冷却系统", "bilge": "舱底排水系统", "power": "主/备供电系统",
            "fin": "减摇鳍系统", "propulsion": "推进传动系统", "rudder": "舵机液压系统",
            "safety": "安全联锁系统",
        }
        ch_name = self.specs[channel].name if channel in self.specs else subsystem_names.get(channel, channel)
        rec = AlarmRecord(
            id=f"ALM-{self._alarm_seq:04d}",
            channel=channel,
            channel_name=ch_name,
            fault_type=fault_type,
            severity=severity,
            message=message,
            value=value,
            timestamp=now,
            acknowledged=False,
            active=True,
        )
        self.active_alarms[alarm_key] = rec
        self.alarm_log.appendleft(rec)

    def _clear_alarm(self, channel: str, fault_type: str) -> None:
        alarm_key = f"{channel}:{fault_type}"
        rec = self.active_alarms.pop(alarm_key, None)
        if rec is not None:
            rec.active = False

    def _acknowledge(self, key: str, rec: AlarmRecord) -> None:
        rec.acknowledged = True
        if rec.channel != "safety":
            self.ignored_alarms[key] = rec
            self._clear_alarm(rec.channel, rec.fault_type)

    def acknowledge_all(self) -> int:
        pending = [(k, r) for k, r in self.active_alarms.items() if not r.acknowledged]
        for key, rec in pending:
            self._acknowledge(key, rec)
        return len(pending)

    def acknowledge_one(self, alarm_id: str) -> bool:
        for key, rec in list(self.active_alarms.items()):
            if rec.id == alarm_id:
                self._acknowledge(key, rec)
                return True
        return False

    def restore_alarm(self, alarm_id: str) -> bool:
        for key, rec in list(self.ignored_alarms.items()):
            if rec.id == alarm_id:
                del self.ignored_alarms[key]
                return True
        return False

    def clear_log(self) -> None:
        self.alarm_log.clear()

    def _hold_timer(self, key: str, condition: bool, dt: float) -> float:
        if condition:
            self._timers[key] = self._timers.get(key, 0.0) + dt
        else:
            self._timers[key] = 0.0
        return self._timers[key]

    def _evaluate_subsystems(self, frame: Dict[str, Any], dt: float, now: float) -> None:
        """执行 7 大船体多系统联合诊断与 2 套分步状态机（舱底排水、备用供电）。"""
        sensors = frame.get("sensors", {})
        act = frame.get("actuators", {})
        sys_data = frame.get("subsystems", {})
        if not sys_data:
            return

        rpm = sensors.get("rpm")
        temp = sensors.get("temp")
        water = sensors.get("water_level")
        roll = sensors.get("roll")

        # 1. 主机冷却不足诊断
        flow = sys_data.get("coolant_flow")
        if rpm is not None and flow is not None and temp is not None:
            engine_on = rpm > 300.0
            low_flow = self._hold_timer("low_flow", engine_on and flow < 4.0, dt) > 1.0
            high_temp = temp > 65.0
            if low_flow:
                self._raise_alarm("cooling", "COOLING_LOW_FLOW", "critical", f"冷却流量不足 ({flow:.1f} L/min)", flow, now)
            else:
                self._clear_alarm("cooling", "COOLING_LOW_FLOW")

            if high_temp and low_flow:
                self._raise_alarm("cooling", "COOLING_TEMP_HIGH", "critical", f"主机冷却液高温 ({temp:.1f}°C)", temp, now)
                self.cooling_state = "冷却流量不足/高温"
            elif high_temp:
                self._raise_alarm("cooling", "COOLING_TEMP_HIGH", "warning", f"主机高温（流量正常 {flow:.1f} L/min，原因待查）", temp, now)
                self.cooling_state = "高温(流量正常)"
            else:
                self._clear_alarm("cooling", "COOLING_TEMP_HIGH")
                self.cooling_state = "冷却流量不足" if low_flow else "正常"

        # 2. 机舱进水与排水异常（分步状态机 + 迟滞区间）
        if water is not None:
            pump_running = bool(sys_data.get("pump_running", False))
            pump_powered = bool(sys_data.get("pump_powered", True))
            if water >= 45.0:
                self.pump_cmd = True
                self._raise_alarm("bilge", "BILGE_HIGH", "critical", f"舱底水位高 ({water:.1f}%)", water, now)
            elif water <= 15.0:
                self.pump_cmd = False
                self._clear_alarm("bilge", "BILGE_HIGH")
                self._clear_alarm("bilge", "PUMP_NO_START")
                self._clear_alarm("bilge", "PUMP_INEFFECTIVE")
                self.bilge_state = "正常"

            if self.pump_cmd:
                no_start_t = self._hold_timer("pump_no_start", not pump_running, dt)
                if not pump_running:
                    if no_start_t > 1.2:
                        msg = "排水泵未启动｜供电失压" if not pump_powered else "排水泵未启动"
                        self._raise_alarm("bilge", "PUMP_NO_START", "critical", msg, water, now)
                        self.bilge_state = msg
                    else:
                        self.bilge_state = "启泵等待中"
                    self._clear_alarm("bilge", "PUMP_INEFFECTIVE")
                    self._hold_timer("pump_ineffective", False, dt)
                else:
                    self._clear_alarm("bilge", "PUMP_NO_START")
                    dropping = self._prev_water is not None and (water - self._prev_water) < -0.05
                    ineff_t = self._hold_timer("pump_ineffective", water > 35.0 and not dropping, dt)
                    if ineff_t > 2.5:
                        self._raise_alarm("bilge", "PUMP_INEFFECTIVE", "critical", f"排水未能控制水位 ({water:.1f}%)", water, now)
                        self.bilge_state = "排水未能控制水位"
                    else:
                        self._clear_alarm("bilge", "PUMP_INEFFECTIVE")
                        self.bilge_state = "排水中"
            self._prev_water = water

        # 3 & 4. 海浪变大（横摇超限）与减摇鳍卡滞（独立并发）
        fin_target = act.get("fin_angle")
        fin_actual = sys_data.get("fin_actual")
        if roll is not None:
            if self._hold_timer("roll_over", abs(roll) > 18.0, dt) > 0.5:
                self._raise_alarm("fin", "ROLL_OVER_LIMIT", "warning", f"横摇超限 ({roll:.1f}°)", roll, now)
            else:
                self._clear_alarm("fin", "ROLL_OVER_LIMIT")

        if fin_target is not None and fin_actual is not None:
            fin_err = abs(fin_target - fin_actual)
            fin_moved = abs(fin_actual - self._prev_fin_actual) if self._prev_fin_actual is not None else 99.0
            jam_cond = abs(fin_target) > 5.0 and fin_err > 8.0 and fin_moved < 0.8
            if self._hold_timer("fin_jam", jam_cond, dt) > 0.8:
                self._raise_alarm("fin", "FIN_JAM", "critical", f"减摇鳍卡滞 (目标 {fin_target:.1f}° / 实际 {fin_actual:.1f}°)", fin_actual, now)
                self.fin_state = "减摇鳍卡滞"
            else:
                self._clear_alarm("fin", "FIN_JAM")
                self.fin_state = "横摇超限(鳍正常)" if self._timers.get("roll_over", 0.0) > 0.5 else "正常"
            self._prev_fin_actual = fin_actual

        # 5. 主电源失电与备用切换（4 步状态机）
        bus_v = sys_data.get("bus_voltage")
        gen_rpm = sys_data.get("gen_rpm", 0.0)
        gen_v = sys_data.get("gen_voltage", 0.0)
        gen_f = sys_data.get("gen_freq", 0.0)
        breaker_closed = bool(sys_data.get("breaker_closed", False))
        main_power_ok = bool(sys_data.get("main_power_ok", True))

        if bus_v is not None:
            if not main_power_ok:
                self._raise_alarm("power", "MAIN_POWER_LOSS", "critical", f"主电源失电 (母线 {bus_v:.1f}V)", bus_v, now)
                if not breaker_closed:
                    self.backup_start_cmd = True
                # 步骤 1: 启动备用机
                if self._hold_timer("bk_start", self.backup_start_cmd and gen_rpm < 1200.0, dt) > 1.2:
                    self._raise_alarm("power", "BACKUP_START_FAIL", "critical", "备用发电机启动失败", gen_rpm, now)
                    self.power_state = "备用发电机启动失败"
                else:
                    self._clear_alarm("power", "BACKUP_START_FAIL")
                    if gen_rpm >= 1200.0:
                        # 步骤 2: 确认发电
                        out_ok = (11.0 <= gen_v <= 13.5) and (48.0 <= gen_f <= 52.0)
                        if self._hold_timer("bk_out", not out_ok, dt) > 1.2:
                            self._raise_alarm("power", "BACKUP_OUTPUT_ABNORMAL", "critical", f"备用机输出异常 ({gen_v:.1f}V / {gen_f:.1f}Hz)", gen_v, now)
                            self.power_state = "备用机输出异常"
                            self.breaker_cmd = False
                        else:
                            self._clear_alarm("power", "BACKUP_OUTPUT_ABNORMAL")
                            if out_ok:
                                # 步骤 3: 接入备用电源
                                self.breaker_cmd = True
                                if self._hold_timer("bk_brk", not breaker_closed, dt) > 1.0:
                                    self._raise_alarm("power", "BACKUP_BREAKER_FAIL", "critical", "备用电源接入失败", bus_v, now)
                                    self.power_state = "备用电源接入失败"
                                else:
                                    self._clear_alarm("power", "BACKUP_BREAKER_FAIL")
                                    if breaker_closed:
                                        # 步骤 4: 验证母线恢复
                                        if self._hold_timer("bk_bus", bus_v < 11.2, dt) > 1.0:
                                            self._raise_alarm("power", "BUS_NOT_RECOVERED", "critical", f"母线未恢复供电 ({bus_v:.1f}V)", bus_v, now)
                                            self.power_state = "母线未恢复供电"
                                        else:
                                            self._clear_alarm("power", "BUS_NOT_RECOVERED")
                                            if bus_v >= 11.2:
                                                self.power_state = "备用供电已恢复"
            else:
                self.backup_start_cmd = False
                self.breaker_cmd = False
                for k in ("MAIN_POWER_LOSS", "BACKUP_START_FAIL", "BACKUP_OUTPUT_ABNORMAL", "BACKUP_BREAKER_FAIL", "BUS_NOT_RECOVERED"):
                    self._clear_alarm("power", k)
                for tk in ("bk_start", "bk_out", "bk_brk", "bk_bus"):
                    self._timers[tk] = 0.0
                self.power_state = "主电源正常"

        # 6. 推进离合器脱开（先看推进需求，区分主动空挡）
        prop_cmd = bool(sys_data.get("propulsion_cmd", True))
        clutch_engaged = bool(sys_data.get("clutch_engaged", True))
        shaft_rpm = sys_data.get("shaft_rpm")
        if rpm is not None and shaft_rpm is not None:
            slip_cond = prop_cmd and rpm > 500.0 and (not clutch_engaged) and (shaft_rpm < rpm * 0.6)
            if self._hold_timer("clutch_slip", slip_cond, dt) > 0.8:
                self._raise_alarm("propulsion", "CLUTCH_DISENGAGED", "critical", f"推进传动中断｜离合器脱开 (主机 {rpm:.0f} / 轴 {shaft_rpm:.0f} RPM)", shaft_rpm, now)
                self.propulsion_state = "推进传动中断｜离合器脱开"
            else:
                self._clear_alarm("propulsion", "CLUTCH_DISENGAGED")
                self.propulsion_state = "主动空挡" if not prop_cmd else "正常"

        # 7. 舵机高负载跟踪异常（按航速工况比较液压压差）
        rud_target = act.get("rudder_angle")
        rud_actual = sys_data.get("rudder_actual")
        hyd_dp = sys_data.get("hyd_pressure_diff")
        if rpm is not None and rud_target is not None and rud_actual is not None and hyd_dp is not None:
            req_dp = 1.5 + 3.5 * min(1.5, rpm / 2000.0)
            rud_err = abs(rud_target - rud_actual)
            weak_cond = rud_err > 6.0 and hyd_dp < req_dp
            if self._hold_timer("rudder_weak", weak_cond, dt) > 1.0:
                self._raise_alarm("rudder", "RUDDER_HYD_WEAK", "critical", f"舵机跟踪异常｜液压驱动力不足 (ΔP={hyd_dp:.1f} < {req_dp:.1f} MPa)", hyd_dp, now)
                self.rudder_state = "液压驱动力不足"
            else:
                self._clear_alarm("rudder", "RUDDER_HYD_WEAK")
                self.rudder_state = "正常"

    def set_ignore_stuck(self, enabled: bool) -> None:
        self.ignore_stuck = enabled
        if enabled:
            for channel in self.specs:
                self._clear_alarm(channel, "STUCK")

    def evaluate(
        self,
        sensors: Dict[str, Optional[float]],
        frame: Optional[Dict[str, Any]] = None,
        dt: float = 0.1,
    ) -> Dict[str, Any]:
        """评估当前帧所有传感器通道及多系统状态机，返回各通道健康状态及当前报警列表。"""
        now = time.time()
        channel_status: Dict[str, str] = {}

        for ch, spec in self.specs.items():
            val = sensors.get(ch)
            buf = self.history[ch]

            # 1. 断线 / NaN / 超物理量程检查
            is_disconnect = (
                val is None
                or (isinstance(val, float) and math.isnan(val))
                or val < spec.phys_min - 1e-6
                or val > spec.phys_max + 1e-6
            )
            if is_disconnect:
                buf.append(None)
                self._raise_alarm(
                    ch, "DISCONNECT", "critical",
                    f"{spec.name} 传感器断线或超出物理量程", val, now,
                )
                channel_status[ch] = "critical"
                continue
            else:
                self._clear_alarm(ch, "DISCONNECT")

            assert val is not None
            prev_vals = [x for x in buf if x is not None]
            buf.append(val)

            status = "normal"

            # 支持 A6 载板 2S (7.4V, DRV8833 <=10.8V, TPS56339 EN UVLO ~6.7V) 与 3S (12V) 自适应阈值
            warn_low = spec.warn_low
            crit_low = spec.crit_low
            warn_high = spec.warn_high
            crit_high = spec.crit_high
            if ch == "voltage" and frame and frame.get("battery_cells") == 2:
                warn_low = BATTERY_2S_VOLTAGE_THRESHOLDS["warn_low"]
                crit_low = BATTERY_2S_VOLTAGE_THRESHOLDS["crit_low"]
                warn_high = BATTERY_2S_VOLTAGE_THRESHOLDS["warn_high"]
                crit_high = BATTERY_2S_VOLTAGE_THRESHOLDS["crit_high"]

            # 2. 越限报警检查（严重越限优先于预警越限）
            if crit_high is not None and val > crit_high:
                self._raise_alarm(
                    ch, "CRIT_HIGH", "critical",
                    f"{spec.name} 严重超上限 ({val:.2f} > {crit_high} {spec.unit})", val, now,
                )
                self._clear_alarm(ch, "WARN_HIGH")
                status = "critical"
            elif crit_low is not None and val < crit_low:
                self._raise_alarm(
                    ch, "CRIT_LOW", "critical",
                    f"{spec.name} 严重超下限 ({val:.2f} < {crit_low} {spec.unit})", val, now,
                )
                self._clear_alarm(ch, "WARN_LOW")
                status = "critical"
            else:
                self._clear_alarm(ch, "CRIT_HIGH")
                self._clear_alarm(ch, "CRIT_LOW")

                if warn_high is not None and val > warn_high:
                    self._raise_alarm(
                        ch, "WARN_HIGH", "warning",
                        f"{spec.name} 偏高预警 ({val:.2f} > {warn_high} {spec.unit})", val, now,
                    )
                    status = "warning"
                else:
                    self._clear_alarm(ch, "WARN_HIGH")

                if warn_low is not None and val < warn_low:
                    self._raise_alarm(
                        ch, "WARN_LOW", "warning",
                        f"{spec.name} 偏低预警 ({val:.2f} < {warn_low} {spec.unit})", val, now,
                    )
                    status = "warning"
                else:
                    self._clear_alarm(ch, "WARN_LOW")

            # 3. 信号突变/毛刺检查
            if prev_vals:
                delta = abs(val - prev_vals[-1])
                # 航向角跨 0/360° 边界特殊处理
                if ch == "heading" and delta > 180.0:
                    delta = 360.0 - delta
                if delta > spec.max_delta:
                    self._raise_alarm(
                        ch, "SPIKE", "warning",
                        f"{spec.name} 信号突变异常 (Δ={delta:.2f} {spec.unit})", val, now,
                    )
                    if status == "normal":
                        status = "warning"
                else:
                    self._clear_alarm(ch, "SPIKE")

            # 4. 传感器卡死检测
            if not self.ignore_stuck and len(prev_vals) >= self.stuck_window - 1:
                recent = prev_vals[-(self.stuck_window - 1):] + [val]
                span = max(recent) - min(recent)
                is_zero_steady = spec.allow_steady_zero and abs(val) < 1e-3
                if span <= spec.stuck_epsilon and not is_zero_steady:
                    self._raise_alarm(
                        ch, "STUCK", "critical",
                        f"{spec.name} 数值卡死 (连续 {self.stuck_window} 周期停留在 {val:.2f})", val, now,
                    )
                    status = "critical"
                else:
                    self._clear_alarm(ch, "STUCK")

            # 5. 传感器持续单向漂移检测（前一半均值 vs 后一半均值）
            if len(prev_vals) >= self.drift_window - 1 and ch not in ("heading", "rpm"):
                full = prev_vals[-(self.drift_window - 1):] + [val]
                half = len(full) // 2
                first_half = full[:half]
                second_half = full[half:]
                mean_diff = sum(second_half) / len(second_half) - sum(first_half) / len(first_half)
                diffs = [full[i + 1] - full[i] for i in range(len(full) - 1)]
                monotonic_ratio = sum(1 for d in diffs if d * mean_diff > 0) / max(1, len(diffs))
                drift_thresh = 2.0 if ch != "voltage" else 0.4
                if abs(mean_diff) > drift_thresh and monotonic_ratio > 0.78:
                    self._raise_alarm(
                        ch, "DRIFT", "warning",
                        f"{spec.name} 检测到持续单向漂移 (偏移 {mean_diff:+.2f} {spec.unit})", val, now,
                    )
                    if status == "normal":
                        status = "warning"
                else:
                    self._clear_alarm(ch, "DRIFT")

            channel_status[ch] = status

        if frame is not None:
            self._evaluate_subsystems(frame, dt, now)
            self._evaluate_safety(frame, sensors, now)

        for channel in {r.channel for r in self.ignored_alarms.values()}:
            if channel in channel_status:
                levels = {r.severity for r in self.active_alarms.values() if r.channel == channel}
                channel_status[channel] = "critical" if "critical" in levels else ("warning" if levels else "normal")

        has_critical = any(r.severity == "critical" for r in self.active_alarms.values())
        has_warning = any(r.severity == "warning" for r in self.active_alarms.values())
        unacked = sum(1 for r in self.active_alarms.values() if not r.acknowledged)

        return {
            "ignored_alarms": [asdict(r) for r in self.ignored_alarms.values()],
            "ignore_stuck": self.ignore_stuck,
            "channel_status": channel_status,
            "active_alarms": [asdict(r) for r in self.active_alarms.values()],
            "alarm_log": [asdict(r) for r in list(self.alarm_log)[:60]],
            "subsystem_states": {
                "cooling": self.cooling_state,
                "bilge": self.bilge_state,
                "fin": self.fin_state,
                "power": self.power_state,
                "propulsion": self.propulsion_state,
                "rudder": self.rudder_state,
                "safety": self.safety_state,
            },
            "commands": {
                "pump_cmd": self.pump_cmd,
                "backup_start_cmd": self.backup_start_cmd,
                "breaker_cmd": self.breaker_cmd,
            },
            "summary": {
                "overall": "critical" if has_critical else ("warning" if has_warning else "normal"),
                "active_count": len(self.active_alarms),
                "unacked_count": unacked,
            },
        }

    def _evaluate_safety(
        self,
        frame: Dict[str, Any],
        sensors: Dict[str, Optional[float]],
        now: float,
    ) -> None:
        """评估电机解锁/急停锁存、通信看门狗断联与 MPU6050 故障回中保护状态。"""
        safety = frame.get("safety") or {}
        estop_active = bool(safety.get("estop_active", False))
        link_lost = bool(safety.get("link_lost", False))
        imu_disc = (
            ("roll" in sensors and sensors.get("roll") is None)
            or ("pitch" in sensors and sensors.get("pitch") is None)
        )
        mpu_fault = bool(safety.get("mpu_fault", False)) or imu_disc
        mpu_reason = str(safety.get("mpu_reason") or ("MPU6050 DISCONNECT" if imu_disc else "NONE"))
        servo_test = bool(safety.get("servo_test_mode", False))
        motor_armed = safety.get("motor_armed")

        if estop_active:
            estop_reason = str(safety.get("estop_reason") or ("LINK LOST" if link_lost else "REMOTE ESTOP"))
            self._raise_alarm("safety", "ESTOP_ACTIVE", "critical", f"急停已触发 ({estop_reason})｜电机停转、舵/鳍回中", 0.0, now)
        else:
            self._clear_alarm("safety", "ESTOP_ACTIVE")

        if link_lost:
            self._raise_alarm("safety", "LINK_LOST", "critical", "上下位机通信看门狗超时（断联急停已激活）", 0.0, now)
        else:
            self._clear_alarm("safety", "LINK_LOST")

        if mpu_fault:
            self._raise_alarm(
                "safety",
                "MPU_FAULT",
                "critical",
                f"MPU6050 故障保护 ({mpu_reason})｜减摇鳍与航向舵已回中，推进电机已锁定",
                None,
                now,
            )
            self.fin_state = "IMU故障·鳍已回中保护"
            self.rudder_state = "IMU故障·舵已回中保护"
            self.propulsion_state = "IMU故障·电机锁定"
        else:
            self._clear_alarm("safety", "MPU_FAULT")

        if estop_active:
            self.safety_state = "断联急停" if link_lost else "急停锁定"
            self.propulsion_state = "急停锁定"
        elif link_lost:
            self.safety_state = "断联急停"
        elif mpu_fault:
            self.safety_state = "MPU6050故障保护"
        elif servo_test:
            self.safety_state = "舵机独立调试(电机锁定)"
            self.propulsion_state = "舵机调试锁定"
        elif motor_armed is False:
            self.safety_state = "电机已锁定"
        else:
            self.safety_state = "正常"

