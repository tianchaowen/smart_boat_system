"""串口、Wi-Fi UDP 无线与仿真模式统一管理器，支持三模热切换与后台 10Hz 推流。"""

from __future__ import annotations

import json
from pathlib import Path
import socket
import threading
import time
from typing import Any, Callable, Dict, List, Optional, Tuple

import serial
import serial.tools.list_ports

from .fault_detector import FaultDetector
from .protocol import (
    A6_PCB_PROFILE,
    FIN_SERVO_MAX_DEG,
    RUDDER_SERVO_MAX_DEG,
    compute_fin_blade_angles,
    compute_rudder_blade_angle,
    compute_servo_pulse_us,
    encode_command,
    get_default_thresholds,
    parse_telemetry_line,
)
from .simulator import ShipSimulator

DEFAULT_CONFIG_PATH = Path(__file__).resolve().parent / "calibration_config.json"


class TelemetryManager:
    """统一管理内置仿真、USB 串口硬件与 Wi-Fi UDP 无线硬件三种接入模式，支持硬件-仿真双向联动。"""

    VALID_LINKAGE_MODES = ("off", "hybrid", "sim_master")

    def __init__(self, config_path: Optional[Path] = None) -> None:
        self.mode: str = "sim"  # "sim" | "serial" | "wifi"
        self.linkage_mode: str = "off"  # "off" | "hybrid" (方案A半物理混合) | "sim_master" (方案B仿真主控硬件)
        self.serial_port: Optional[serial.Serial] = None
        self.port_name: str = ""
        self.baudrate: int = 115200

        # Wi-Fi UDP 状态
        self.udp_socket: Optional[socket.socket] = None
        self.udp_listen_port: int = 8888
        self.wifi_remote_addr: Optional[Tuple[str, int]] = None
        self._last_wifi_rx_time: float = 0.0
        self._latest_wifi_frame: Optional[Dict[str, Any]] = None

        self.simulator = ShipSimulator()
        self.detector = FaultDetector()
        self._config_path: Path = Path(config_path) if config_path is not None else DEFAULT_CONFIG_PATH
        self._load_persisted_config()

        self._lock = threading.Lock()
        self._running = False
        self._thread: Optional[threading.Thread] = None
        self._latest_frame: Dict[str, Any] = {}
        self._listeners: List[Callable[[Dict[str, Any]], None]] = []
        self._last_serial_rx_time: float = 0.0
        self._last_synced_alarm: Optional[Tuple[bool, str]] = None
        self._last_synced_targets: Optional[Tuple[float, float, float, bool]] = None
        self._last_alarm_sync_time: float = 0.0
        self._last_target_sync_time: float = 0.0
        self._last_heartbeat_tx_time: float = 0.0

    def _load_persisted_config(self) -> None:
        """从本地 JSON 恢复已保存的舵机校准与 PID 参数。"""
        if not self._config_path.exists():
            return
        try:
            data = json.loads(self._config_path.read_text(encoding="utf-8"))
        except Exception:
            return
        servo_cal = data.get("servo_cal")
        if isinstance(servo_cal, dict):
            for ch in ("rudder", "fin"):
                if isinstance(servo_cal.get(ch), dict):
                    try:
                        self.simulator.set_servo_cal(ch, servo_cal[ch])
                    except Exception:
                        pass
        pid_cfg = data.get("pid")
        if isinstance(pid_cfg, dict):
            for loop in ("heading", "rpm", "roll"):
                lp = pid_cfg.get(loop)
                if isinstance(lp, dict):
                    try:
                        self.simulator.set_pid(loop, lp["kp"], lp["ki"], lp["kd"])
                    except Exception:
                        pass
        self.simulator.config_saved = True

    def _persist_config_unlocked(self) -> None:
        payload = {
            "board_rev": "A6",
            "servo_cal": {
                "rudder": dict(self.simulator.servo_cal["rudder"]),
                "fin": dict(self.simulator.servo_cal["fin"]),
            },
            "pid": {
                "heading": {
                    "kp": self.simulator.heading_pid.kp,
                    "ki": self.simulator.heading_pid.ki,
                    "kd": self.simulator.heading_pid.kd,
                },
                "rpm": {
                    "kp": self.simulator.rpm_pid.kp,
                    "ki": self.simulator.rpm_pid.ki,
                    "kd": self.simulator.rpm_pid.kd,
                },
                "roll": {
                    "kp": self.simulator.roll_pid.kp,
                    "ki": self.simulator.roll_pid.ki,
                    "kd": self.simulator.roll_pid.kd,
                },
            },
        }
        tmp_path = self._config_path.with_suffix(".tmp")
        tmp_path.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
        tmp_path.replace(self._config_path)
        self.simulator.config_saved = True

    @staticmethod
    def list_serial_ports() -> List[Dict[str, str]]:
        return [
            {"device": p.device, "description": p.description or p.device}
            for p in serial.tools.list_ports.comports()
        ]

    @staticmethod
    def get_local_ips() -> List[str]:
        ips: List[str] = []
        try:
            hostname = socket.gethostname()
            for info in socket.getaddrinfo(hostname, None, socket.AF_INET):
                ip = info[4][0]
                if not ip.startswith("127.") and ip not in ips:
                    ips.append(ip)
        except Exception:
            pass
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.connect(("8.8.8.8", 80))
            ip = s.getsockname()[0]
            s.close()
            if ip not in ips:
                ips.insert(0, ip)
        except Exception:
            pass
        return ips

    def start(self) -> None:
        if self._running:
            return
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._running = False
        if self._thread:
            self._thread.join(timeout=1.5)
        self.disconnect_all()

    def connect_serial(self, port: str, baudrate: int = 115200) -> None:
        with self._lock:
            self._close_serial_unlocked()
            self._close_wifi_unlocked()
            ser = serial.Serial(port=port, baudrate=baudrate, timeout=0.1)
            self.serial_port = ser
            self.port_name = port
            self.baudrate = baudrate
            self.mode = "serial"
            self._last_serial_rx_time = time.time()
            self._reset_hw_sync_state()

    def start_wifi(self, listen_port: int = 8888) -> None:
        with self._lock:
            self._close_serial_unlocked()
            self._close_wifi_unlocked()
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind(("0.0.0.0", int(listen_port)))
            sock.setblocking(False)
            self.udp_socket = sock
            self.udp_listen_port = int(listen_port)
            self.wifi_remote_addr = None
            self._latest_wifi_frame = None
            self._last_wifi_rx_time = time.time()
            self.mode = "wifi"
            self._reset_hw_sync_state()

    def disconnect_all(self) -> None:
        with self._lock:
            self._close_serial_unlocked()
            self._close_wifi_unlocked()
            self.mode = "sim"
            self._reset_hw_sync_state()

    def _close_serial_unlocked(self) -> None:
        if self.serial_port is not None:
            try:
                self.serial_port.close()
            except Exception:
                pass
            self.serial_port = None
            self.port_name = ""

    def _close_wifi_unlocked(self) -> None:
        if self.udp_socket is not None:
            try:
                self.udp_socket.close()
            except Exception:
                pass
            self.udp_socket = None
            self.wifi_remote_addr = None
            self._latest_wifi_frame = None

    def _reset_hw_sync_state(self) -> None:
        self._last_synced_alarm = None
        self._last_synced_targets = None
        self._last_alarm_sync_time = 0.0
        self._last_target_sync_time = 0.0
        self._last_heartbeat_tx_time = 0.0

    def _is_sim_active(self) -> bool:
        return self.mode == "sim" or self.linkage_mode in ("hybrid", "sim_master")

    def set_linkage_mode(self, linkage_mode: str) -> str:
        if linkage_mode not in self.VALID_LINKAGE_MODES:
            raise ValueError(f"不支持的联动模式: {linkage_mode}")
        with self._lock:
            self.linkage_mode = linkage_mode
            self._reset_hw_sync_state()
            return self.linkage_mode

    def _send_hardware_cmd(self, raw_bytes: bytes) -> None:
        if self.mode == "serial" and self.serial_port and self.serial_port.is_open:
            self.serial_port.write(raw_bytes)
        elif self.mode == "wifi" and self.udp_socket and self.wifi_remote_addr:
            # 下位机本地接收端口默认为 8889，也可直接回发至来源端口
            self.udp_socket.sendto(raw_bytes, (self.wifi_remote_addr[0], 8889))

    def acknowledge_alarms(self, alarm_id: Optional[str]) -> int:
        with self._lock:
            if alarm_id is None:
                return self.detector.acknowledge_all()
            return int(self.detector.acknowledge_one(alarm_id))

    def restore_alarm(self, alarm_id: str) -> bool:
        with self._lock:
            return self.detector.restore_alarm(alarm_id)

    def set_ignore_stuck(self, enabled: bool) -> None:
        with self._lock:
            self.detector.set_ignore_stuck(enabled)

    def set_buzzer_muted(self, muted: bool) -> None:
        with self._lock:
            if self.mode == "sim" or not isinstance(self._latest_frame.get("buzzer_muted"), bool):
                raise ValueError("请连接支持蜂鸣器控制的 A6 固件")
            if self.mode == "wifi" and not (self.udp_socket and self.wifi_remote_addr):
                raise ValueError("Wi-Fi 未连接")
            if self.mode == "serial" and not (self.serial_port and self.serial_port.is_open):
                raise ValueError("串口未连接")
            self._send_hardware_cmd(encode_command("set_buzzer", muted=muted))

    def send_heartbeat(self) -> None:
        """向硬件下发通信看门狗心跳包（防止 3s 断联急停误触发）。"""
        with self._lock:
            if self.mode != "sim":
                self._send_hardware_cmd(encode_command("heartbeat"))
                self._last_heartbeat_tx_time = time.time()

    def set_motor_armed(self, armed: bool) -> Dict[str, Any]:
        with self._lock:
            applied = self.simulator.set_motor_armed(bool(armed)) if self._is_sim_active() else bool(armed)
            if self.mode != "sim":
                self._send_hardware_cmd(encode_command("motor_arm", armed=bool(armed)))
            return {
                "motor_armed": applied,
                "estop_active": self.simulator.estop_active,
                "mpu_fault": self.simulator.mpu_fault,
                "servo_test_mode": self.simulator.servo_test_mode,
            }

    def set_estop(self, active: bool) -> Dict[str, Any]:
        with self._lock:
            if self._is_sim_active():
                self.simulator.set_estop(bool(active), reason="REMOTE ESTOP" if active else "NONE")
            if self.mode != "sim":
                self._send_hardware_cmd(encode_command("estop", active=bool(active)))
            return {
                "estop_active": self.simulator.estop_active if self._is_sim_active() else bool(active),
                "motor_armed": False,
            }

    def set_servo_test(
        self,
        active: bool,
        rudder: Optional[float] = None,
        fin: Optional[float] = None,
    ) -> Dict[str, Any]:
        with self._lock:
            state = self.simulator.set_servo_test(bool(active), rudder=rudder, fin=fin)
            if self.mode != "sim":
                self._send_hardware_cmd(
                    encode_command(
                        "servo_test",
                        active=state["active"],
                        rudder=state["rudder"],
                        fin=state["fin"],
                    )
                )
            rud_cal = self.simulator.servo_cal["rudder"]
            fin_cal = self.simulator.servo_cal["fin"]
            fin_stbd, fin_port = compute_fin_blade_angles(state["fin"])
            return {
                **state,
                "motor_armed": self.simulator.motor_armed,
                "rudder_blade_angle": compute_rudder_blade_angle(state["rudder"]),
                "rudder_us": compute_servo_pulse_us(state["rudder"], rud_cal, RUDDER_SERVO_MAX_DEG),
                "fin_port_angle": fin_port,
                "fin_starboard_angle": fin_stbd,
                "fin_us": compute_servo_pulse_us(state["fin"], fin_cal, FIN_SERVO_MAX_DEG),
            }

    def update_servo_calibration(
        self,
        channel: str,
        updates: Dict[str, Any],
        save: bool = False,
    ) -> Dict[str, Any]:
        with self._lock:
            cal = self.simulator.set_servo_cal(channel, updates)
            if save:
                self._persist_config_unlocked()
            if self.mode != "sim":
                self._send_hardware_cmd(
                    encode_command(
                        "servo_cal",
                        channel=channel,
                        center_us=cal["center_us"],
                        trim_deg=cal["trim_deg"],
                        min_deg=cal["min_deg"],
                        max_deg=cal["max_deg"],
                        reversed=cal["reversed"],
                        save=bool(save),
                    )
                )
            return self._get_servo_config_unlocked()

    def save_config(self) -> Dict[str, Any]:
        with self._lock:
            self._persist_config_unlocked()
            if self.mode != "sim":
                for ch in ("rudder", "fin"):
                    cal = self.simulator.servo_cal[ch]
                    self._send_hardware_cmd(
                        encode_command(
                            "servo_cal",
                            channel=ch,
                            center_us=cal["center_us"],
                            trim_deg=cal["trim_deg"],
                            min_deg=cal["min_deg"],
                            max_deg=cal["max_deg"],
                            reversed=cal["reversed"],
                            save=False,
                        )
                    )
                self._send_hardware_cmd(encode_command("save_config"))
            return self._get_servo_config_unlocked()

    def reset_config(self) -> Dict[str, Any]:
        with self._lock:
            self.simulator.reset_config_defaults()
            try:
                if self._config_path.exists():
                    self._config_path.unlink()
            except Exception:
                pass
            if self.mode != "sim":
                self._send_hardware_cmd(encode_command("reset_config"))
            return self._get_servo_config_unlocked()

    def _get_servo_config_unlocked(self) -> Dict[str, Any]:
        return {
            "servo_cal": {
                "rudder": dict(self.simulator.servo_cal["rudder"]),
                "fin": dict(self.simulator.servo_cal["fin"]),
            },
            "servo_test": {
                "active": self.simulator.servo_test_mode,
                "rudder": round(self.simulator.servo_test_rudder, 2),
                "fin": round(self.simulator.servo_test_fin, 2),
            },
            "limits": {
                "rudder_max_deg": RUDDER_SERVO_MAX_DEG,
                "fin_max_deg": FIN_SERVO_MAX_DEG,
                "rudder_blade_range_deg": list(A6_PCB_PROFILE["rudder_blade_range_deg"]),
            },
            "pid": {
                "heading": {
                    "kp": self.simulator.heading_pid.kp,
                    "ki": self.simulator.heading_pid.ki,
                    "kd": self.simulator.heading_pid.kd,
                },
                "rpm": {
                    "kp": self.simulator.rpm_pid.kp,
                    "ki": self.simulator.rpm_pid.ki,
                    "kd": self.simulator.rpm_pid.kd,
                },
                "roll": {
                    "kp": self.simulator.roll_pid.kp,
                    "ki": self.simulator.roll_pid.ki,
                    "kd": self.simulator.roll_pid.kd,
                },
            },
            "saved": self.simulator.config_saved,
            "config_file": self._config_path.name,
        }

    def get_servo_config(self) -> Dict[str, Any]:
        with self._lock:
            return self._get_servo_config_unlocked()

    def send_targets(
        self,
        heading: Optional[float] = None,
        rpm: Optional[float] = None,
        roll: Optional[float] = None,
        fin_enabled: Optional[bool] = None,
    ) -> None:
        with self._lock:
            if self._is_sim_active():
                self.simulator.set_targets(heading=heading, rpm=rpm, roll=roll, fin_enabled=fin_enabled)
            if self.mode != "sim":
                payload: Dict[str, Any] = {}
                if heading is not None:
                    payload["heading"] = float(heading)
                if rpm is not None:
                    payload["rpm"] = float(rpm)
                if roll is not None:
                    payload["roll"] = float(roll)
                if fin_enabled is not None:
                    payload["fin_enabled"] = bool(fin_enabled)
                if payload:
                    self._send_hardware_cmd(encode_command("set_targets", **payload))
                    self._last_synced_targets = None

    def send_pid(self, loop: str, kp: float, ki: float, kd: float, save: bool = False) -> None:
        with self._lock:
            if self._is_sim_active():
                self.simulator.set_pid(loop, kp, ki, kd)
            if save:
                self._persist_config_unlocked()
            if self.mode != "sim":
                self._send_hardware_cmd(
                    encode_command(
                        "set_pid",
                        loop=loop,
                        kp=float(kp),
                        ki=float(ki),
                        kd=float(kd),
                        save=bool(save),
                    )
                )

    def inject_fault(self, channel: str, fault_type: str) -> None:
        with self._lock:
            if self._is_sim_active():
                self.simulator.inject_fault(channel, fault_type)
            else:
                self._send_hardware_cmd(
                    encode_command("inject_fault", channel=channel, fault=fault_type)
                )

    def clear_faults(self) -> None:
        with self._lock:
            if self._is_sim_active():
                self.simulator.clear_all_faults()
            if self.mode != "sim":
                self._send_hardware_cmd(encode_command("inject_fault", channel="all", fault="none"))

    def inject_scenario(self, scenario: str) -> None:
        with self._lock:
            if not self._is_sim_active():
                raise ValueError("场景注入需在仿真模式或开启硬件-仿真联动后使用")
            self.simulator.inject_scenario(scenario)

    def trigger_random_event(self) -> Dict[str, Any]:
        with self._lock:
            if not self._is_sim_active():
                raise ValueError("随机事件演练需在仿真模式或开启硬件-仿真联动后使用")
            return self.simulator.trigger_random_event()

    def set_voyage_mode(self, mode: str) -> None:
        with self._lock:
            if not self._is_sim_active():
                raise ValueError("自主航行任务模式需在仿真模式或开启硬件-仿真联动后使用")
            self.simulator.set_voyage_mode(mode)

    def trigger_wave(self, magnitude: float = 18.0) -> None:
        with self._lock:
            if self._is_sim_active():
                self.simulator.trigger_wave_disturbance(magnitude)

    def add_listener(self, cb: Callable[[Dict[str, Any]], None]) -> None:
        self._listeners.append(cb)

    def remove_listener(self, cb: Callable[[Dict[str, Any]], None]) -> None:
        if cb in self._listeners:
            self._listeners.remove(cb)

    def get_snapshot(self) -> Dict[str, Any]:
        with self._lock:
            return {
                "mode": self.mode,
                "linkage_mode": self.linkage_mode,
                "port": self.port_name,
                "wifi_port": self.udp_listen_port,
                "wifi_remote": self.wifi_remote_addr[0] if self.wifi_remote_addr else None,
                "local_ips": self.get_local_ips(),
                "channels": get_default_thresholds(),
                "pcb_profile": A6_PCB_PROFILE,
                "servo_config": self._get_servo_config_unlocked(),
                "latest": self._latest_frame,
            }

    @staticmethod
    def _disconnect_frame() -> Dict[str, Any]:
        return {
            "type": "telemetry",
            "ts": int(time.time() * 1000),
            "sensors": {k: None for k in get_default_thresholds()},
            "actuators": {
                "rudder_angle": 0.0,
                "rudder_blade_angle": 0.0,
                "rudder_us": 1500,
                "fin_angle": 0.0,
                "fin_port_angle": 0.0,
                "fin_starboard_angle": 0.0,
                "fin_us": 1500,
                "fin_enabled": False,
                "motor_pwm": 0.0,
            },
            "targets": {"heading": 0.0, "rpm": 0.0, "roll": 0.0},
            "safety": {
                "motor_armed": False,
                "estop_active": True,
                "estop_reason": "LINK LOST",
                "link_lost": True,
                "mpu_fault": True,
                "mpu_reason": "LINK LOST",
                "servo_test_mode": False,
            },
            "alarm_active": True,
        }

    def _enrich_actuators_kinematics(self, frame: Dict[str, Any]) -> None:
        """补齐 10:16 舵片角、差动减摇鳍角与脉宽估算（兼容旧版/STM32 固件遥测帧）。"""
        act = frame.get("actuators")
        if not isinstance(act, dict):
            return
        rud = float(act.get("rudder_angle") or 0.0)
        fin = float(act.get("fin_angle") or 0.0)
        if "rudder_blade_angle" not in act or act["rudder_blade_angle"] is None:
            act["rudder_blade_angle"] = compute_rudder_blade_angle(rud)
        if "fin_port_angle" not in act or "fin_starboard_angle" not in act:
            fin_stbd, fin_port = compute_fin_blade_angles(fin)
            act.setdefault("fin_port_angle", fin_port)
            act.setdefault("fin_starboard_angle", fin_stbd)
        if "rudder_us" not in act:
            act["rudder_us"] = compute_servo_pulse_us(rud, self.simulator.servo_cal["rudder"], RUDDER_SERVO_MAX_DEG)
        if "fin_us" not in act:
            act["fin_us"] = compute_servo_pulse_us(fin, self.simulator.servo_cal["fin"], FIN_SERVO_MAX_DEG)

    def _drain_udp_packets(self) -> Optional[Dict[str, Any]]:
        if not self.udp_socket:
            return None
        latest_parsed: Optional[Dict[str, Any]] = None
        while True:
            try:
                data, addr = self.udp_socket.recvfrom(4096)
            except BlockingIOError:
                break
            except Exception:
                break
            text = data.decode("utf-8", errors="ignore")
            for line in text.splitlines():
                parsed = parse_telemetry_line(line)
                if parsed:
                    latest_parsed = parsed
                    self.wifi_remote_addr = addr
                    self._last_wifi_rx_time = time.time()
        return latest_parsed

    def _fuse_hybrid_frame(self, hw_frame: Dict[str, Any], sim_frame: Dict[str, Any]) -> Dict[str, Any]:
        """方案 A（半物理混合）：融合 MPU6050 实测姿态与仿真器多系统/未接通道数据。"""
        hw_sensors = hw_frame.get("sensors", {})
        sim_sensors = sim_frame.get("sensors", {})
        sim_targets = sim_frame.get("targets", {})

        merged_sensors: Dict[str, Any] = dict(sim_sensors)
        wave_active = (
            abs(self.simulator.wave_disturbance) > 0.05
            or self.simulator.active_scenario == "wave_large"
        )
        for ch in ("heading", "roll", "pitch"):
            hw_val = hw_sensors.get(ch)
            if hw_val is None:
                # 真实硬件断线（如拔掉 MPU6050 PB7/GPIO17-18）始终最高优先级
                merged_sensors[ch] = None
            elif ch not in self.simulator.faults:
                val = float(hw_val)
                if ch == "roll" and wave_active and sim_sensors.get("roll") is not None:
                    val += float(sim_sensors["roll"]) - float(sim_targets.get("roll", 0.0))
                merged_sensors[ch] = round(val, 2)

        if (
            "rpm" not in self.simulator.faults
            and self.simulator.active_scenario not in ("clutch_slip", "neutral_gear")
            and hw_sensors.get("rpm") is not None
        ):
            merged_sensors["rpm"] = round(float(hw_sensors["rpm"]), 1)

        hw_act = hw_frame.get("actuators", {})
        sim_act = sim_frame.get("actuators", {})
        merged_act = dict(sim_act)
        for k, v in hw_act.items():
            if v is not None:
                merged_act[k] = v

        subsystems = dict(sim_frame.get("subsystems", {}))
        if self.simulator.active_scenario == "fin_jam":
            merged_act["fin_angle"] = sim_act.get("fin_angle", merged_act.get("fin_angle", 0.0))
        else:
            subsystems["fin_actual"] = merged_act.get("fin_angle", subsystems.get("fin_actual", 0.0))

        if self.simulator.active_scenario == "rudder_bypass_open":
            merged_act["rudder_angle"] = sim_act.get("rudder_angle", merged_act.get("rudder_angle", 0.0))
        else:
            subsystems["rudder_actual"] = merged_act.get("rudder_angle", subsystems.get("rudder_actual", 0.0))

        # 融合安全状态：硬件急停 / 断联 / MPU故障 均优先透传
        hw_safety = hw_frame.get("safety") or {}
        sim_safety = sim_frame.get("safety") or {}
        merged_safety = {
            **sim_safety,
            **{k: v for k, v in hw_safety.items() if v is not None},
        }
        if hw_safety.get("estop_active") or sim_safety.get("estop_active"):
            merged_safety["estop_active"] = True
            merged_safety["motor_armed"] = False
        if hw_safety.get("mpu_fault") or sim_safety.get("mpu_fault"):
            merged_safety["mpu_fault"] = True

        fused: Dict[str, Any] = {
            **sim_frame,
            "ts": hw_frame.get("ts", sim_frame.get("ts")),
            "sensors": merged_sensors,
            "actuators": merged_act,
            "safety": merged_safety,
            "subsystems": subsystems,
            "hw_alarm_active": bool(hw_frame.get("alarm_active", False)),
        }
        if hw_frame.get("servo_cal") is not None:
            fused["servo_cal"] = hw_frame["servo_cal"]
        if hw_frame.get("board_rev") is not None:
            fused["hw_board_rev"] = hw_frame["board_rev"]
        if hw_frame.get("battery_cells") is not None:
            fused["hw_battery_cells"] = hw_frame["battery_cells"]
        if hw_frame.get("battery_present") is not None:
            fused["hw_battery_present"] = bool(hw_frame["battery_present"])
        self._enrich_actuators_kinematics(fused)
        return fused

    _OLED_FAULT_MAP = {
        "COOLING_LOW_FLOW": "COOLING LOW FLOW",
        "COOLING_TEMP_HIGH": "ENGINE TEMP HIGH",
        "BILGE_HIGH": "BILGE WATER HIGH",
        "PUMP_NO_START": "PUMP NO START",
        "PUMP_INEFFECTIVE": "PUMP DRAIN LOW",
        "ROLL_OVER_LIMIT": "ROLL OVER LIMIT",
        "FIN_JAM": "FIN JAMMED",
        "MAIN_POWER_LOSS": "MAIN POWER LOSS",
        "BACKUP_START_FAIL": "GEN START FAIL",
        "BACKUP_OUTPUT_ABNORMAL": "GEN OUTPUT ERR",
        "BACKUP_BREAKER_FAIL": "BREAKER FAIL",
        "BUS_NOT_RECOVERED": "BUS NO POWER",
        "CLUTCH_DISENGAGED": "CLUTCH SLIP",
        "RUDDER_HYD_WEAK": "RUDDER HYD WEAK",
        "ESTOP_ACTIVE": "E-STOP ACTIVE",
        "LINK_LOST": "LINK LOST STOP",
        "MPU_FAULT": "MPU6050 FAULT",
    }

    @classmethod
    def _format_oled_alarm_msg(cls, diag: Optional[Dict[str, Any]]) -> str:
        if not diag:
            return "NONE"
        active = diag.get("active_alarms") or []
        if not active:
            return "NONE"
        top = sorted(
            active,
            key=lambda a: (
                0 if a.get("channel") == "safety" else 1,
                0 if a.get("severity") == "critical" else 1,
                -float(a.get("timestamp", 0.0)),
            ),
        )[0]
        ftype = str(top.get("fault_type", "ALARM"))
        if ftype in cls._OLED_FAULT_MAP:
            return cls._OLED_FAULT_MAP[ftype]
        ch = str(top.get("channel", "")).upper()[:5]
        return f"{ch} {ftype}"[:17].strip()

    def _sync_hardware_outputs(
        self,
        alarm_active: bool,
        sim_frame: Optional[Dict[str, Any]] = None,
        alarm_msg: str = "NONE",
    ) -> None:
        """将上位机诊断报警（含 OLED/LCD 故障文本）与联动目标同步下发至 STM32/ESP32 硬件。"""
        now = time.time()
        clean_msg = (alarm_msg or "NONE")[:17] if alarm_active else "NONE"
        alarm_sig = (bool(alarm_active), clean_msg)
        try:
            if (
                self._last_synced_alarm != alarm_sig
                or (now - self._last_alarm_sync_time) >= 1.0
            ):
                self._send_hardware_cmd(
                    encode_command("set_alarm", active=bool(alarm_active), msg=clean_msg)
                )
                self._last_synced_alarm = alarm_sig
                self._last_alarm_sync_time = now

            if sim_frame is not None and self.linkage_mode in ("hybrid", "sim_master"):
                targets = sim_frame.get("targets", {})
                act = sim_frame.get("actuators", {})
                sim_sensors = sim_frame.get("sensors", {})

                tgt_heading = round(float(targets.get("heading", 90.0)), 1)
                tgt_rpm = round(float(targets.get("rpm", 1400.0)), 1)
                fin_en = bool(act.get("fin_enabled", True))
                if self.linkage_mode == "sim_master":
                    # 仿真主控模式：将仿真横摇反向映射为目标角，使平放台架上的 SG90 随仿真波浪实时纠偏摆动
                    sim_roll = float(sim_sensors.get("roll") or 0.0)
                    tgt_roll = round(max(-25.0, min(25.0, float(targets.get("roll", 0.0)) - sim_roll)), 1)
                else:
                    tgt_roll = round(float(targets.get("roll", 0.0)), 1)

                sig = (tgt_heading, tgt_rpm, tgt_roll, fin_en)
                if sig != self._last_synced_targets and (now - self._last_target_sync_time) >= 0.15:
                    self._send_hardware_cmd(
                        encode_command(
                            "set_targets",
                            heading=tgt_heading,
                            rpm=tgt_rpm,
                            roll=tgt_roll,
                            fin_enabled=fin_en,
                        )
                    )
                    self._last_synced_targets = sig
                    self._last_target_sync_time = now
        except Exception:
            pass

    def _maybe_send_heartbeat_unlocked(self, now: float) -> None:
        """在硬件接入模式下按 1Hz 下发心跳，维持 ESP32 3.0s 断联急停看门狗。"""
        if self.mode != "sim" and (now - self._last_heartbeat_tx_time) >= 1.0:
            try:
                self._send_hardware_cmd(encode_command("heartbeat"))
                self._last_heartbeat_tx_time = now
            except Exception:
                pass

    def _loop(self) -> None:
        while self._running:
            frame: Optional[Dict[str, Any]] = None
            sim_frame: Optional[Dict[str, Any]] = None
            hw_frame = None
            with self._lock:
                now = time.time()
                self._maybe_send_heartbeat_unlocked(now)
                if self.mode == "sim":
                    frame = self.simulator.step()
                    sim_frame = frame
                elif self.mode == "serial" and self.serial_port and self.serial_port.is_open:
                    try:
                        raw = self.serial_port.readline().decode("utf-8", errors="ignore")
                        parsed = parse_telemetry_line(raw)
                        if parsed:
                            hw_frame = parsed
                            self._last_serial_rx_time = time.time()
                        elif time.time() - self._last_serial_rx_time > 2.0:
                            hw_frame = self._disconnect_frame()
                    except Exception:
                        self.mode = "sim"
                        self._close_serial_unlocked()
                        self._reset_hw_sync_state()

                    if self.mode == "serial":
                        if self.linkage_mode == "sim_master":
                            sim_frame = self.simulator.step()
                            frame = sim_frame
                        elif self.linkage_mode == "hybrid":
                            if hw_frame is not None:
                                sim_frame = self.simulator.step()
                                frame = self._fuse_hybrid_frame(hw_frame, sim_frame)
                        else:
                            frame = hw_frame
                elif self.mode == "wifi" and self.udp_socket:
                    hw_frame = None
                    parsed = self._drain_udp_packets()
                    if parsed:
                        self._latest_wifi_frame = parsed
                        hw_frame = parsed
                    elif self._latest_wifi_frame and time.time() - self._last_wifi_rx_time <= 2.5:
                        hw_frame = self._latest_wifi_frame
                    elif time.time() - self._last_wifi_rx_time > 2.5:
                        hw_frame = self._disconnect_frame()

                    if self.linkage_mode == "sim_master":
                        sim_frame = self.simulator.step()
                        frame = sim_frame
                    elif self.linkage_mode == "hybrid":
                        if hw_frame is not None:
                            sim_frame = self.simulator.step()
                            frame = self._fuse_hybrid_frame(hw_frame, sim_frame)
                    else:
                        frame = hw_frame

                if frame:
                    self._enrich_actuators_kinematics(frame)
                    diag = self.detector.evaluate(frame.get("sensors", {}), frame=frame, dt=0.1)
                    alarm_active = diag["summary"]["overall"] != "normal"
                    if self._is_sim_active():
                        self.simulator.alarm_active = alarm_active
                        self.simulator.apply_detector_commands(diag.get("commands", {}))
                    if self.mode != "sim":
                        hw_alarm = bool(alarm_active or frame.get("hw_alarm_active", False))
                        alarm_msg = self._format_oled_alarm_msg(diag)
                        self._sync_hardware_outputs(hw_alarm, sim_frame=sim_frame, alarm_msg=alarm_msg)

                    enriched = {
                        **frame,
                        "mode": self.mode,
                        "linkage_mode": self.linkage_mode,
                        "port": self.port_name,
                        "wifi_port": self.udp_listen_port,
                        "wifi_remote": self.wifi_remote_addr[0] if self.wifi_remote_addr else None,
                        "buzzer_muted": (hw_frame or {}).get("buzzer_muted"),
                        "diagnostics": diag,
                        "server_time": time.time(),
                    }
                    self._latest_frame = enriched
                    listeners = list(self._listeners)
                else:
                    listeners = []

            if frame:
                for cb in listeners:
                    try:
                        cb(enriched)
                    except Exception:
                        pass

            time.sleep(0.1)

