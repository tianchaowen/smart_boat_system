"""船体物理动力学模型 + 双路 PID 闭环控制 + 传感器故障注入仿真器。"""

from __future__ import annotations

import math
import random
import time
from dataclasses import dataclass
from typing import Any, Dict

from .protocol import (
    FIN_SERVO_MAX_DEG,
    RUDDER_SERVO_MAX_DEG,
    compute_fin_blade_angles,
    compute_rudder_blade_angle,
    compute_servo_pulse_us,
    default_servo_calibration,
    sanitize_servo_cal,
)


@dataclass
class PIDLoop:
    kp: float
    ki: float
    kd: float
    out_min: float
    out_max: float
    integral: float = 0.0
    prev_error: float = 0.0

    def compute(self, error: float, dt: float) -> float:
        if dt <= 0:
            return 0.0
        self.integral += error * dt
        # 积分抗饱和限幅
        if self.ki > 1e-6:
            max_i = (self.out_max - self.out_min) * 0.6 / self.ki
            self.integral = max(-max_i, min(max_i, self.integral))

        derivative = (error - self.prev_error) / dt
        self.prev_error = error
        out = self.kp * error + self.ki * self.integral + self.kd * derivative
        return max(self.out_min, min(self.out_max, out))

    def reset(self) -> None:
        self.integral = 0.0
        self.prev_error = 0.0


def _shortest_angle_error(target: float, current: float) -> float:
    diff = (target - current) % 360.0
    if diff > 180.0:
        diff -= 360.0
    return diff


class ShipSimulator:
    """模拟带有真实物理惯性、风浪扰动及故障注入能力的微型船体下位机。"""

    VALID_FAULTS = ("none", "stuck", "disconnect", "drift", "spike", "over_limit")
    VALID_VOYAGE_MODES = ("manual", "patrol", "zigzag", "circle")

    RANDOM_EVENT_POOL = (
        {"id": "cooling_low_flow", "name": "海水滤器堵塞（冷却流量不足）", "category": "主机冷却", "scenario": "cooling_low_flow", "sensor_fault": None, "heading_delta": 0.0, "wave_magnitude": 0.0},
        {"id": "cooling_high_temp_only", "name": "机舱异常高温（流量正常）", "category": "主机冷却", "scenario": "cooling_high_temp_only", "sensor_fault": None, "heading_delta": 0.0, "wave_magnitude": 0.0},
        {"id": "bilge_normal_drain", "name": "船体轻微进水（自动排水）", "category": "舱底排水", "scenario": "bilge_normal_drain", "sensor_fault": None, "heading_delta": 0.0, "wave_magnitude": 0.0},
        {"id": "bilge_pump_no_start", "name": "舱底进水叠加泵端失压", "category": "舱底排水", "scenario": "bilge_pump_no_start", "sensor_fault": None, "heading_delta": 0.0, "wave_magnitude": 0.0},
        {"id": "bilge_pump_low_capacity", "name": "船体破损大进水（排水不足）", "category": "舱底排水", "scenario": "bilge_pump_low_capacity", "sensor_fault": None, "heading_delta": 0.0, "wave_magnitude": 0.0},
        {"id": "wave_large", "name": "突遇横浪大涌（横摇超限）", "category": "海况扰动", "scenario": "wave_large", "sensor_fault": None, "heading_delta": 0.0, "wave_magnitude": 22.0},
        {"id": "fin_jam", "name": "减摇鳍液压卡滞（鳍角锁定）", "category": "减摇系统", "scenario": "fin_jam", "sensor_fault": None, "heading_delta": 0.0, "wave_magnitude": 0.0},
        {"id": "power_loss_ok", "name": "主配电板失电（备用切换恢复）", "category": "供电系统", "scenario": "power_loss_ok", "sensor_fault": None, "heading_delta": 0.0, "wave_magnitude": 0.0},
        {"id": "power_backup_start_fail", "name": "主电失电叠加备用机启动失败", "category": "供电系统", "scenario": "power_backup_start_fail", "sensor_fault": None, "heading_delta": 0.0, "wave_magnitude": 0.0},
        {"id": "power_backup_output_fail", "name": "主电失电叠加备用机发电异常", "category": "供电系统", "scenario": "power_backup_output_fail", "sensor_fault": None, "heading_delta": 0.0, "wave_magnitude": 0.0},
        {"id": "power_breaker_fail", "name": "主电失电叠加断路器拒合", "category": "供电系统", "scenario": "power_breaker_fail", "sensor_fault": None, "heading_delta": 0.0, "wave_magnitude": 0.0},
        {"id": "power_bus_not_recovered", "name": "主电失电叠加母线未恢复", "category": "供电系统", "scenario": "power_bus_not_recovered", "sensor_fault": None, "heading_delta": 0.0, "wave_magnitude": 0.0},
        {"id": "clutch_slip", "name": "推进离合器意外脱开", "category": "推进传动", "scenario": "clutch_slip", "sensor_fault": None, "heading_delta": 0.0, "wave_magnitude": 0.0},
        {"id": "rudder_bypass_open", "name": "舵机液压旁通阀误开", "category": "舵机液压", "scenario": "rudder_bypass_open", "sensor_fault": None, "heading_delta": 50.0, "wave_magnitude": 0.0},
        {"id": "sensor_disconnect_temp", "name": "温度传感器断线故障", "category": "传感器故障", "scenario": None, "sensor_fault": ("temp", "disconnect"), "heading_delta": 0.0, "wave_magnitude": 0.0},
        {"id": "sensor_stuck_roll", "name": "横摇姿态传感器数值卡死", "category": "传感器故障", "scenario": None, "sensor_fault": ("roll", "stuck"), "heading_delta": 0.0, "wave_magnitude": 0.0},
        {"id": "sensor_spike_rpm", "name": "编码器电磁干扰毛刺突变", "category": "传感器故障", "scenario": None, "sensor_fault": ("rpm", "spike"), "heading_delta": 0.0, "wave_magnitude": 0.0},
        {"id": "storm_compound", "name": "恶劣海况复合事故（大浪+大进水）", "category": "复合事故", "scenario": "bilge_pump_low_capacity", "sensor_fault": None, "heading_delta": 0.0, "wave_magnitude": 24.0},
    )

    def __init__(self) -> None:
        self.start_time = time.time()
        self.last_step_time = self.start_time
        self.sim_elapsed = 0.0

        # 目标设定值
        self.target_heading = 90.0
        self.target_rpm = 1400.0
        self.target_roll = 0.0
        self.fin_enabled = True

        # 三路 PID 控制器（航向舵机严格遵循 v3.1/A6 机械无干涉硬限位 ±34°）
        self.heading_pid = PIDLoop(kp=1.6, ki=0.14, kd=0.45, out_min=-RUDDER_SERVO_MAX_DEG, out_max=RUDDER_SERVO_MAX_DEG)
        self.rpm_pid = PIDLoop(kp=0.045, ki=0.025, kd=0.002, out_min=0.0, out_max=100.0)
        self.roll_pid = PIDLoop(kp=2.0, ki=0.6, kd=0.35, out_min=-FIN_SERVO_MAX_DEG, out_max=FIN_SERVO_MAX_DEG)

        # 安全联锁、舵机独立调试与校准参数
        self.motor_armed: bool = True  # 仿真器默认解锁以便一键演练（硬件固件默认上电锁定）
        self._disarmed_by_mpu: bool = False
        self.estop_active: bool = False
        self.estop_reason: str = "NONE"
        self.link_lost: bool = False
        self.mpu_fault: bool = False
        self.mpu_reason: str = "NONE"
        self.servo_test_mode: bool = False
        self.servo_test_rudder: float = 0.0
        self.servo_test_fin: float = 0.0
        self.servo_cal: Dict[str, Any] = default_servo_calibration()
        self.config_saved: bool = False

        # 物理真实状态
        self.heading = 90.0
        self.yaw_rate = 0.0
        self.roll = 0.0
        self.roll_rate = 0.0
        self.pitch = 0.0
        self.rpm = 1200.0
        self.temp = 34.0
        self.water_level = 3.0
        self.voltage = 12.1

        # 执行器输出
        self.rudder_angle = 0.0
        self.fin_angle = 0.0
        self.motor_pwm = 50.0
        self.alarm_active = False

        # 故障注入状态：{channel: {"type": str, "stuck_val": float, "drift_acc": float}}
        self.faults: Dict[str, Dict[str, Any]] = {}
        self.wave_disturbance = 0.0  # 外部风浪阶跃扰动

        # 多系统联合故障仿真状态
        self.active_scenario = "normal"
        self.active_scenario_label = "正常运行"
        self._last_random_id: str | None = None
        self.scenario_log: list[Dict[str, Any]] = []
        self.coolant_flow = 12.0
        self.fin_actual = 0.0
        self.rudder_actual = 0.0
        self.propulsion_cmd = True
        self.clutch_engaged = True
        self.shaft_rpm = 1200.0
        self.pump_cmd = False
        self.pump_powered = True
        self.pump_running = False
        self.main_power_ok = True
        self.bus_voltage = 12.1
        self.backup_start_cmd = False
        self.breaker_cmd = False
        self.gen_rpm = 0.0
        self.gen_voltage = 0.0
        self.gen_freq = 0.0
        self.breaker_closed = False
        self.hyd_pressure_diff = 5.5
        self.wave_amp = 12.0
        self._bilge_inflow = 0.0
        self.voyage_mode = "manual"

    def set_motor_armed(self, armed: bool) -> bool:
        """电机解锁/上锁互锁：急停、MPU6050 故障或舵机独立调试期间拒绝解锁。"""
        if not armed:
            self.motor_armed = False
            self._disarmed_by_mpu = False
            self.motor_pwm = 0.0
            self.rpm_pid.reset()
            return False
        if self.estop_active or self.mpu_fault or self.servo_test_mode:
            self.motor_armed = False
            return False
        self.motor_armed = True
        self._disarmed_by_mpu = False
        return True

    def set_estop(self, active: bool, reason: str = "REMOTE ESTOP") -> None:
        """触发或解除急停锁存；解除急停后保持电机锁定，须操作员显式再次解锁。"""
        if active:
            self.estop_active = True
            self.estop_reason = reason
            self.motor_armed = False
            self._disarmed_by_mpu = False
            self.servo_test_mode = False
            self.target_rpm = 0.0
            self.motor_pwm = 0.0
            self.rudder_angle = 0.0
            self.fin_angle = 0.0
            self.heading_pid.reset()
            self.roll_pid.reset()
            self.rpm_pid.reset()
        else:
            self.estop_active = False
            self.estop_reason = "NONE"
            self.link_lost = False
            self.motor_armed = False
            self._disarmed_by_mpu = False

    def set_servo_test(
        self,
        active: bool,
        rudder: float | None = None,
        fin: float | None = None,
    ) -> Dict[str, Any]:
        """进入/退出舵机独立调试模式（自动锁定推进电机，按校准与硬限位直驱舵机）。"""
        if active and not self.estop_active:
            if not self.servo_test_mode:
                self.motor_armed = False
                self._disarmed_by_mpu = False
                self.motor_pwm = 0.0
                self.rpm_pid.reset()
            self.servo_test_mode = True
            if rudder is not None:
                self.servo_test_rudder = max(-RUDDER_SERVO_MAX_DEG, min(RUDDER_SERVO_MAX_DEG, float(rudder)))
            if fin is not None:
                self.servo_test_fin = max(-FIN_SERVO_MAX_DEG, min(FIN_SERVO_MAX_DEG, float(fin)))
        else:
            self.servo_test_mode = False
            self.heading_pid.reset()
            self.roll_pid.reset()
        return {
            "active": self.servo_test_mode,
            "rudder": round(self.servo_test_rudder, 2),
            "fin": round(self.servo_test_fin, 2),
        }

    def set_servo_cal(self, channel: str, updates: Dict[str, Any]) -> Dict[str, Any]:
        sanitized = sanitize_servo_cal(channel, updates, self.servo_cal.get(channel))
        self.servo_cal[channel] = sanitized
        return dict(sanitized)

    def reset_config_defaults(self) -> None:
        self.servo_cal = default_servo_calibration()
        self.heading_pid.kp, self.heading_pid.ki, self.heading_pid.kd = 1.6, 0.14, 0.45
        self.rpm_pid.kp, self.rpm_pid.ki, self.rpm_pid.kd = 0.045, 0.025, 0.002
        self.roll_pid.kp, self.roll_pid.ki, self.roll_pid.kd = 2.0, 0.6, 0.35
        self.config_saved = False

    def set_voyage_mode(self, mode: str) -> None:
        if mode not in self.VALID_VOYAGE_MODES:
            raise ValueError(f"Unsupported voyage mode: {mode}")
        self.voyage_mode = mode

    def set_targets(
        self,
        heading: float | None = None,
        rpm: float | None = None,
        roll: float | None = None,
        fin_enabled: bool | None = None,
    ) -> None:
        if heading is not None:
            self.target_heading = float(heading) % 360.0
            self.voyage_mode = "manual"
        if rpm is not None:
            self.target_rpm = max(0.0, min(3200.0, float(rpm)))
        if roll is not None:
            self.target_roll = max(-20.0, min(20.0, float(roll)))
        if fin_enabled is not None:
            self.fin_enabled = bool(fin_enabled)
            if not self.fin_enabled:
                self.roll_pid.reset()

    def set_pid(self, loop: str, kp: float, ki: float, kd: float) -> None:
        if loop == "heading":
            pid = self.heading_pid
        elif loop == "roll":
            pid = self.roll_pid
        else:
            pid = self.rpm_pid
        pid.kp = float(kp)
        pid.ki = float(ki)
        pid.kd = float(kd)

    def inject_fault(self, channel: str, fault_type: str) -> None:
        if fault_type not in self.VALID_FAULTS:
            raise ValueError(f"Unsupported fault type: {fault_type}")
        if fault_type == "none":
            self.faults.pop(channel, None)
            return
        current_val = self._raw_sensor_value(channel)
        self.faults[channel] = {
            "type": fault_type,
            "stuck_val": current_val,
            "drift_acc": 0.0,
        }

    def clear_all_faults(self) -> None:
        self.faults.clear()
        self.wave_disturbance = 0.0
        self.mpu_fault = False
        self.mpu_reason = "NONE"
        if self._disarmed_by_mpu and not self.estop_active and not self.servo_test_mode:
            self.motor_armed = True
            self._disarmed_by_mpu = False
        self.inject_scenario("normal")

    def apply_detector_commands(self, commands: Dict[str, Any]) -> None:
        if "pump_cmd" in commands:
            self.pump_cmd = bool(commands["pump_cmd"])
        if "backup_start_cmd" in commands:
            self.backup_start_cmd = bool(commands["backup_start_cmd"])
        if "breaker_cmd" in commands:
            self.breaker_cmd = bool(commands["breaker_cmd"])

    def _reset_scenario_state(self) -> None:
        self.faults.clear()
        self.mpu_fault = False
        self.mpu_reason = "NONE"
        if self._disarmed_by_mpu and not self.estop_active and not self.servo_test_mode:
            self.motor_armed = True
            self._disarmed_by_mpu = False
        self.wave_disturbance = 0.0
        self.coolant_flow = 12.0
        self.propulsion_cmd = True
        self.clutch_engaged = True
        self.pump_powered = True
        self._bilge_inflow = 0.0
        self.main_power_ok = True
        self.gen_rpm = 0.0
        self.gen_voltage = 0.0
        self.gen_freq = 0.0
        self.breaker_closed = False
        self.hyd_pressure_diff = 5.5
        self.wave_amp = 12.0

    def _apply_scenario_effects(self, scenario: str) -> None:
        if scenario == "normal":
            self.water_level = 3.0
            self.temp = 34.0
        elif scenario == "cooling_low_flow":
            self.coolant_flow = 1.6
        elif scenario == "cooling_high_temp_only":
            self.coolant_flow = 12.0
            self.temp = 78.0
        elif scenario == "bilge_normal_drain":
            self.water_level = 60.0
            self.pump_powered = True
        elif scenario == "bilge_pump_no_start":
            self.water_level = 60.0
            self.pump_powered = False
        elif scenario == "bilge_pump_low_capacity":
            self.water_level = 60.0
            self.pump_powered = True
            self._bilge_inflow = 12.0
        elif scenario == "wave_large":
            self.wave_amp = 42.0
        elif scenario == "fin_jam":
            self.wave_amp = 32.0
            self.wave_disturbance = 18.0
        elif scenario.startswith("power_"):
            self.main_power_ok = False
            self.bus_voltage = 0.5
        elif scenario == "clutch_slip":
            self.propulsion_cmd = True
            self.clutch_engaged = False
        elif scenario == "neutral_gear":
            self.propulsion_cmd = False
            self.clutch_engaged = False
        elif scenario == "rudder_bypass_open":
            self.hyd_pressure_diff = 1.8

    def inject_scenario(self, scenario: str) -> None:
        """注入文档定义的 7 大多系统故障场景（含对照工况），并记录注入日志。"""
        self._reset_scenario_state()
        self.active_scenario = scenario
        ev_match = next((e["name"] for e in self.RANDOM_EVENT_POOL if e["id"] == scenario), None)
        self.active_scenario_label = "正常运行" if scenario == "normal" else (ev_match or scenario)
        self.scenario_log.insert(0, {
            "scenario": scenario,
            "label": self.active_scenario_label,
            "injected_at": round(time.time(), 2),
            "is_random": False,
        })
        self.scenario_log = self.scenario_log[:30]
        self._apply_scenario_effects(scenario)

    def trigger_random_event(self) -> Dict[str, Any]:
        """随机抽取并触发一次航行事故或故障事件，模拟未知突发工况。"""
        candidates = [e for e in self.RANDOM_EVENT_POOL if e["id"] != self._last_random_id]
        ev = random.choice(candidates or list(self.RANDOM_EVENT_POOL))

        self._reset_scenario_state()
        self.water_level = 3.0
        self.temp = 34.0
        if ev["scenario"]:
            self._apply_scenario_effects(ev["scenario"])
        if ev["sensor_fault"]:
            ch, ftype = ev["sensor_fault"]
            self.inject_fault(ch, ftype)
        if ev["heading_delta"]:
            self.target_heading = (self.target_heading + float(ev["heading_delta"])) % 360.0
        if ev["wave_magnitude"]:
            self.wave_disturbance = float(ev["wave_magnitude"])
        if ev["id"] == "storm_compound":
            self.wave_amp = 40.0

        # 让 step() 中按 active_scenario 判定的动力学分支与随机事件对齐
        self.active_scenario = ev["scenario"] if ev["scenario"] else ev["id"]
        if ev["id"] == "storm_compound":
            self.active_scenario = "bilge_pump_low_capacity"
        self.active_scenario_label = ev["name"]
        self._last_random_id = ev["id"]

        injected_at = round(time.time(), 2)
        self.scenario_log.insert(0, {
            "scenario": ev["id"],
            "label": ev["name"],
            "injected_at": injected_at,
            "is_random": True,
        })
        self.scenario_log = self.scenario_log[:30]
        return {
            "id": ev["id"],
            "name": ev["name"],
            "category": ev["category"],
            "injected_at": injected_at,
        }

    def trigger_wave_disturbance(self, magnitude: float = 18.0) -> None:
        """注入瞬时风浪侧倾/偏航扰动，用于测试 PID 抗干扰恢复能力。"""
        self.wave_disturbance = magnitude

    def _raw_sensor_value(self, channel: str) -> float:
        return getattr(self, channel, 0.0)

    def _apply_fault(self, channel: str, value: float, dt: float) -> Any:
        f = self.faults.get(channel)
        if not f:
            return value
        ftype = f["type"]
        if ftype == "disconnect":
            return None  # 模拟传感器断线/无数据
        if ftype == "stuck":
            return f["stuck_val"]  # 数值卡死在故障发生时刻
        if ftype == "drift":
            # 持续零点漂移
            rate = 12.0 if channel == "rpm" else (2.5 if channel != "voltage" else -0.25)
            f["drift_acc"] += rate * dt
            return value + f["drift_acc"]
        if ftype == "spike":
            # 周期性剧烈毛刺跳变
            if random.random() < 0.45:
                delta = 500.0 if channel == "rpm" else 35.0
                return value + random.choice([-1, 1]) * delta
            return value
        if ftype == "over_limit":
            # 直接推高/拉低至严重越限工况
            over_map = {
                "roll": 34.5,
                "pitch": 27.0,
                "rpm": 3150.0,
                "temp": 86.5,
                "water_level": 78.0,
                "voltage": 9.4,
                "heading": value,
            }
            return over_map.get(channel, value)
        return value

    def step(self, dt: float | None = None) -> Dict[str, Any]:
        now = time.time()
        if dt is None:
            dt = max(0.02, min(0.25, now - self.last_step_time))
        self.last_step_time = now
        self.sim_elapsed += dt
        elapsed = self.sim_elapsed

        # 0. 自主航行任务目标航向更新
        if self.voyage_mode == "patrol":
            self.target_heading = (90.0 + 35.0 * math.sin(elapsed * 0.35)) % 360.0
        elif self.voyage_mode == "zigzag":
            self.target_heading = 125.0 if (int(elapsed // 8) % 2 == 0) else 55.0
        elif self.voyage_mode == "circle":
            self.target_heading = (self.target_heading + 14.0 * dt) % 360.0

        # 0.5 MPU6050 姿态故障检测（横摇/纵摇断线或卡死时触发安全回中与电机联锁保护）
        imu_reason = "NONE"
        for ch in ("roll", "pitch"):
            fault = self.faults.get(ch)
            if fault and fault.get("type") in ("disconnect", "stuck"):
                imu_reason = f"MPU6050 {ch.upper()} {fault['type'].upper()}"
                break
        if imu_reason != "NONE":
            if not self.mpu_fault and self.motor_armed:
                self._disarmed_by_mpu = True
            self.mpu_fault = True
            self.mpu_reason = imu_reason
            self.motor_armed = False
            self.rpm_pid.reset()
        else:
            if self.mpu_fault:
                self.mpu_fault = False
                self.mpu_reason = "NONE"
                if self._disarmed_by_mpu and not self.estop_active and not self.servo_test_mode:
                    self.motor_armed = True
                    self._disarmed_by_mpu = False

        # 1. 安全联锁 / 舵机独立调试 / 三路 PID 计算
        rud_cal = self.servo_cal["rudder"]
        fin_cal = self.servo_cal["fin"]
        if self.estop_active:
            self.rudder_angle = 0.0
            self.fin_angle = 0.0
            self.motor_pwm = 0.0
            self.heading_pid.reset()
            self.roll_pid.reset()
            self.rpm_pid.reset()
        elif self.servo_test_mode:
            self.rudder_angle = max(rud_cal["min_deg"], min(rud_cal["max_deg"], self.servo_test_rudder))
            self.fin_angle = max(fin_cal["min_deg"], min(fin_cal["max_deg"], self.servo_test_fin))
            self.motor_pwm = 0.0
        else:
            if self.mpu_fault:
                # MPU6050 故障保护：舵机与减摇鳍立即回中，复位姿态 PID，停桨防失控
                self.rudder_angle = 0.0
                self.fin_angle = 0.0
                self.heading_pid.reset()
                self.roll_pid.reset()
            else:
                heading_err = _shortest_angle_error(self.target_heading, self.heading)
                raw_rud = self.heading_pid.compute(heading_err, dt)
                self.rudder_angle = max(rud_cal["min_deg"], min(rud_cal["max_deg"], raw_rud))

                if self.fin_enabled:
                    roll_err = self.target_roll - self.roll
                    raw_fin = self.roll_pid.compute(roll_err, dt)
                    self.fin_angle = max(fin_cal["min_deg"], min(fin_cal["max_deg"], raw_fin))
                else:
                    self.fin_angle = 0.0

            if self.motor_armed and not self.mpu_fault:
                rpm_err = self.target_rpm - self.rpm
                self.motor_pwm = self.rpm_pid.compute(rpm_err, dt)
            else:
                self.motor_pwm = 0.0
                self.rpm_pid.reset()

        # 2. 船体一阶/二阶动力学响应
        # 实际舵角与减摇鳍角跟踪（支持卡滞与液压不足场景）
        if self.active_scenario == "rudder_bypass_open":
            req_dp = 1.5 + 3.5 * min(1.5, self.rpm / 2000.0)
            if self.hyd_pressure_diff < req_dp:
                # 高航速负载大时舵机跟不上
                self.rudder_actual += (self.rudder_angle - self.rudder_actual) * min(1.0, dt * 0.35)
            else:
                self.rudder_actual += (self.rudder_angle - self.rudder_actual) * min(1.0, dt * 6.0)
        else:
            self.rudder_actual += (self.rudder_angle - self.rudder_actual) * min(1.0, dt * 8.0)

        if self.active_scenario != "fin_jam":
            self.fin_actual += (self.fin_angle - self.fin_actual) * min(1.0, dt * 8.0)

        # 航向角动力学：实际舵角产生角加速度，伴随水阻尼
        speed_factor = 0.4 + 0.6 * (self.shaft_rpm / 2000.0)
        yaw_accel = (self.rudder_actual * 1.15 * speed_factor) - 1.4 * self.yaw_rate
        self.yaw_rate += yaw_accel * dt
        self.heading = (self.heading + self.yaw_rate * dt + self.wave_disturbance * 0.08 * dt) % 360.0

        # 转速与离合器动力学
        steady_rpm = self.motor_pwm * 30.0
        self.rpm += (steady_rpm - self.rpm) * (dt / 0.8) + random.gauss(0, 6.0)
        self.rpm = max(0.0, self.rpm)
        if self.propulsion_cmd and self.clutch_engaged:
            self.shaft_rpm += (self.rpm - self.shaft_rpm) * min(1.0, dt * 4.0)
        else:
            self.shaft_rpm += (0.0 - self.shaft_rpm) * min(1.0, dt * 1.5)

        # 横摇二阶动力学：受海浪正弦波 + 转向离心力 + 阶跃风浪扰动 + 实际减摇鳍扶正力矩共同作用
        self.wave_disturbance *= math.exp(-dt * 1.2)
        wave_torque = self.wave_amp * math.sin(elapsed * 1.3) + 1.8 * self.rudder_actual * speed_factor + self.wave_disturbance * 2.5
        fin_authority = 0.4 + 0.6 * (self.shaft_rpm / 2000.0)
        fin_torque = self.fin_actual * 2.4 * fin_authority
        roll_accel = wave_torque + fin_torque - 4.2 * self.roll - 2.6 * self.roll_rate
        self.roll_rate += roll_accel * dt
        self.roll += self.roll_rate * dt + random.gauss(0, 0.08)
        self.pitch = 1.2 * math.sin(elapsed * 0.9 + 0.6) + 0.0015 * (self.rpm - 1200.0) + random.gauss(0, 0.12)

        # 机舱温度与冷却流量耦合
        if self.active_scenario == "cooling_high_temp_only":
            ambient_temp = 78.0
        else:
            flow_factor = max(0.25, self.coolant_flow / 12.0)
            ambient_temp = 28.0 + (self.rpm / 3000.0) * (26.0 / flow_factor)
        self.temp += (ambient_temp - self.temp) * (dt / (3.0 if self.coolant_flow < 4.0 else 12.0)) + random.gauss(0, 0.06)

        # 舱底水位与排水泵闭环响应
        if self.pump_cmd and self.pump_powered:
            self.pump_running = True
            drain_rate = 12.5
            self.water_level = max(0.0, min(100.0, self.water_level + (self._bilge_inflow - drain_rate) * dt))
        else:
            self.pump_running = False
            if self.active_scenario.startswith("bilge_"):
                self.water_level = max(0.0, min(100.0, self.water_level + 0.5 * dt))
            else:
                self.water_level = max(0.0, min(100.0, 3.0 + 0.3 * math.sin(elapsed * 0.3) + random.gauss(0, 0.08)))

        # 主/备电源切换动力学
        if self.main_power_ok:
            self.bus_voltage = max(8.5, 12.2 - (self.motor_pwm / 100.0) * 0.45 + random.gauss(0, 0.02))
            self.voltage = self.bus_voltage
        else:
            if self.backup_start_cmd and self.active_scenario != "power_backup_start_fail":
                self.gen_rpm += (1500.0 - self.gen_rpm) * min(1.0, dt * 3.0)
            else:
                self.gen_rpm += (0.0 - self.gen_rpm) * min(1.0, dt * 3.0)

            if self.gen_rpm >= 1200.0:
                if self.active_scenario == "power_backup_output_fail":
                    self.gen_voltage, self.gen_freq = 9.2, 42.0
                else:
                    self.gen_voltage, self.gen_freq = 12.3, 50.0
            else:
                self.gen_voltage, self.gen_freq = 0.0, 0.0

            self.breaker_closed = bool(self.breaker_cmd and self.active_scenario != "power_breaker_fail")
            if self.breaker_closed and self.active_scenario != "power_bus_not_recovered":
                self.bus_voltage = self.gen_voltage
            else:
                self.bus_voltage = 6.5 if self.breaker_closed else 0.5
            self.voltage = self.bus_voltage

        # 3. 叠加传感器故障注入
        sensors_out = {}
        for ch in ("heading", "roll", "pitch", "rpm", "temp", "water_level", "voltage"):
            raw = self._raw_sensor_value(ch)
            if ch == "heading":
                # 模拟罗经真实测量噪声，避免理想稳态被误判为“卡死”
                raw = (raw + random.gauss(0, 0.06)) % 360.0
            val = self._apply_fault(ch, raw, dt)
            sensors_out[ch] = round(val, 2) if val is not None else None

        rudder_blade = compute_rudder_blade_angle(self.rudder_angle)
        fin_stbd, fin_port = compute_fin_blade_angles(self.fin_angle)
        rudder_us = compute_servo_pulse_us(self.rudder_angle, rud_cal, RUDDER_SERVO_MAX_DEG)
        fin_us = compute_servo_pulse_us(self.fin_angle, fin_cal, FIN_SERVO_MAX_DEG)

        return {
            "type": "telemetry",
            "ts": int(elapsed * 1000),
            "board_rev": "A6",
            "sensors": sensors_out,
            "actuators": {
                "rudder_angle": round(self.rudder_angle, 2),
                "rudder_blade_angle": rudder_blade,
                "rudder_us": rudder_us,
                "fin_angle": round(self.fin_angle, 2),
                "fin_port_angle": fin_port,
                "fin_starboard_angle": fin_stbd,
                "fin_us": fin_us,
                "fin_enabled": self.fin_enabled,
                "motor_pwm": round(self.motor_pwm, 1),
            },
            "targets": {
                "heading": round(self.target_heading, 1),
                "rpm": round(self.target_rpm, 1),
                "roll": round(self.target_roll, 1),
            },
            "pid": {
                "heading": {"kp": self.heading_pid.kp, "ki": self.heading_pid.ki, "kd": self.heading_pid.kd},
                "rpm": {"kp": self.rpm_pid.kp, "ki": self.rpm_pid.ki, "kd": self.rpm_pid.kd},
                "roll": {"kp": self.roll_pid.kp, "ki": self.roll_pid.ki, "kd": self.roll_pid.kd},
            },
            "safety": {
                "motor_armed": self.motor_armed,
                "estop_active": self.estop_active,
                "estop_reason": self.estop_reason,
                "link_lost": self.link_lost,
                "mpu_fault": self.mpu_fault,
                "mpu_reason": self.mpu_reason,
                "servo_test_mode": self.servo_test_mode,
            },
            "servo_cal": {
                "rudder": dict(rud_cal),
                "fin": dict(fin_cal),
                "saved": self.config_saved,
            },
            "subsystems": {
                "coolant_flow": round(self.coolant_flow, 2),
                "fin_actual": round(self.fin_actual, 2),
                "rudder_actual": round(self.rudder_actual, 2),
                "propulsion_cmd": self.propulsion_cmd,
                "clutch_engaged": self.clutch_engaged,
                "shaft_rpm": round(self.shaft_rpm, 1),
                "pump_running": self.pump_running,
                "pump_powered": self.pump_powered,
                "main_power_ok": self.main_power_ok,
                "bus_voltage": round(self.bus_voltage, 2),
                "gen_rpm": round(self.gen_rpm, 1),
                "gen_voltage": round(self.gen_voltage, 2),
                "gen_freq": round(self.gen_freq, 1),
                "breaker_closed": self.breaker_closed,
                "hyd_pressure_diff": round(self.hyd_pressure_diff, 2),
            },
            "active_scenario": self.active_scenario,
            "active_scenario_label": self.active_scenario_label,
            "voyage_mode": self.voyage_mode,
            "sea_state": "rough" if self.wave_amp >= 30.0 else "normal",
            "scenario_log": self.scenario_log[:10],
            "faults_injected": {k: v["type"] for k, v in self.faults.items()},
            "alarm_active": self.alarm_active,
        }
