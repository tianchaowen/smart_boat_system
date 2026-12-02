"""串口、Wi-Fi UDP 无线与仿真模式统一管理器，支持三模热切换与后台 10Hz 推流。"""

from __future__ import annotations

import socket
import threading
import time
from typing import Any, Callable, Dict, List, Optional, Tuple

import serial
import serial.tools.list_ports

from .fault_detector import FaultDetector
from .protocol import encode_command, get_default_thresholds, parse_telemetry_line
from .simulator import ShipSimulator


class TelemetryManager:
    """统一管理内置仿真、USB 串口硬件与 Wi-Fi UDP 无线硬件三种接入模式。"""

    def __init__(self) -> None:
        self.mode: str = "sim"  # "sim" | "serial" | "wifi"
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

        self._lock = threading.Lock()
        self._running = False
        self._thread: Optional[threading.Thread] = None
        self._latest_frame: Dict[str, Any] = {}
        self._listeners: List[Callable[[Dict[str, Any]], None]] = []
        self._last_serial_rx_time: float = 0.0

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

    def disconnect_all(self) -> None:
        with self._lock:
            self._close_serial_unlocked()
            self._close_wifi_unlocked()
            self.mode = "sim"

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

    def _send_hardware_cmd(self, raw_bytes: bytes) -> None:
        if self.mode == "serial" and self.serial_port and self.serial_port.is_open:
            self.serial_port.write(raw_bytes)
        elif self.mode == "wifi" and self.udp_socket and self.wifi_remote_addr:
            # 下位机本地接收端口默认为 8889，也可直接回发至来源端口
            self.udp_socket.sendto(raw_bytes, (self.wifi_remote_addr[0], 8889))

    def send_targets(
        self,
        heading: Optional[float] = None,
        rpm: Optional[float] = None,
        roll: Optional[float] = None,
        fin_enabled: Optional[bool] = None,
    ) -> None:
        with self._lock:
            if self.mode == "sim":
                self.simulator.set_targets(heading=heading, rpm=rpm, roll=roll, fin_enabled=fin_enabled)
            else:
                payload: Dict[str, Any] = {}
                if heading is not None:
                    payload["heading"] = float(heading)
                if rpm is not None:
                    payload["rpm"] = float(rpm)
                if roll is not None:
                    payload["roll"] = float(roll)
                if fin_enabled is not None:
                    payload["fin_enabled"] = bool(fin_enabled)
                self._send_hardware_cmd(encode_command("set_targets", **payload))

    def send_pid(self, loop: str, kp: float, ki: float, kd: float) -> None:
        with self._lock:
            if self.mode == "sim":
                self.simulator.set_pid(loop, kp, ki, kd)
            else:
                self._send_hardware_cmd(
                    encode_command("set_pid", loop=loop, kp=float(kp), ki=float(ki), kd=float(kd))
                )

    def inject_fault(self, channel: str, fault_type: str) -> None:
        with self._lock:
            if self.mode == "sim":
                self.simulator.inject_fault(channel, fault_type)
            else:
                self._send_hardware_cmd(
                    encode_command("inject_fault", channel=channel, fault=fault_type)
                )

    def clear_faults(self) -> None:
        with self._lock:
            if self.mode == "sim":
                self.simulator.clear_all_faults()
            else:
                self._send_hardware_cmd(encode_command("inject_fault", channel="all", fault="none"))

    def inject_scenario(self, scenario: str) -> None:
        with self._lock:
            if self.mode == "sim":
                self.simulator.inject_scenario(scenario)

    def trigger_random_event(self) -> Dict[str, Any]:
        with self._lock:
            if self.mode != "sim":
                raise ValueError("随机事件演练仅在内置仿真模式下可用")
            return self.simulator.trigger_random_event()

    def set_voyage_mode(self, mode: str) -> None:
        with self._lock:
            if self.mode != "sim":
                raise ValueError("自主航行任务模式仅在内置仿真模式下可用")
            self.simulator.set_voyage_mode(mode)

    def trigger_wave(self, magnitude: float = 18.0) -> None:
        with self._lock:
            if self.mode == "sim":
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
                "port": self.port_name,
                "wifi_port": self.udp_listen_port,
                "wifi_remote": self.wifi_remote_addr[0] if self.wifi_remote_addr else None,
                "local_ips": self.get_local_ips(),
                "channels": get_default_thresholds(),
                "latest": self._latest_frame,
            }

    @staticmethod
    def _disconnect_frame() -> Dict[str, Any]:
        return {
            "type": "telemetry",
            "ts": int(time.time() * 1000),
            "sensors": {k: None for k in get_default_thresholds()},
            "actuators": {"rudder_angle": 0.0, "fin_angle": 0.0, "fin_enabled": False, "motor_pwm": 0.0},
            "targets": {"heading": 0.0, "rpm": 0.0, "roll": 0.0},
            "alarm_active": True,
        }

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

    def _loop(self) -> None:
        while self._running:
            frame: Optional[Dict[str, Any]] = None
            with self._lock:
                if self.mode == "sim":
                    frame = self.simulator.step()
                elif self.mode == "serial" and self.serial_port and self.serial_port.is_open:
                    try:
                        raw = self.serial_port.readline().decode("utf-8", errors="ignore")
                        parsed = parse_telemetry_line(raw)
                        if parsed:
                            frame = parsed
                            self._last_serial_rx_time = time.time()
                        elif time.time() - self._last_serial_rx_time > 2.0:
                            frame = self._disconnect_frame()
                    except Exception:
                        self.mode = "sim"
                        self._close_serial_unlocked()
                elif self.mode == "wifi" and self.udp_socket:
                    parsed = self._drain_udp_packets()
                    if parsed:
                        self._latest_wifi_frame = parsed
                        frame = parsed
                    elif self._latest_wifi_frame and time.time() - self._last_wifi_rx_time <= 2.5:
                        frame = self._latest_wifi_frame
                    elif time.time() - self._last_wifi_rx_time > 2.5:
                        frame = self._disconnect_frame()

                if frame:
                    diag = self.detector.evaluate(frame.get("sensors", {}), frame=frame, dt=0.1)
                    alarm_active = diag["summary"]["overall"] != "normal"
                    if self.mode == "sim":
                        self.simulator.alarm_active = alarm_active
                        self.simulator.apply_detector_commands(diag.get("commands", {}))
                    else:
                        try:
                            self._send_hardware_cmd(encode_command("set_alarm", active=alarm_active))
                        except Exception:
                            pass

                    enriched = {
                        **frame,
                        "mode": self.mode,
                        "port": self.port_name,
                        "wifi_port": self.udp_listen_port,
                        "wifi_remote": self.wifi_remote_addr[0] if self.wifi_remote_addr else None,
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
