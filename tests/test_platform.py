import csv
import json
from pathlib import Path
import re
import socket
import tempfile
import time
import unittest

from backend.app import app, manager
from backend.fault_detector import FaultDetector
from backend.protocol import (
    A6_PCB_PROFILE,
    FIN_SERVO_MAX_DEG,
    RUDDER_SERVO_MAX_DEG,
    compute_fin_blade_angles,
    compute_rudder_blade_angle,
    compute_servo_pulse_us,
    encode_command,
    parse_telemetry_line,
    sanitize_servo_cal,
)
from backend.serial_manager import TelemetryManager
from backend.simulator import ShipSimulator


class TestShipControlPlatform(unittest.TestCase):
    def test_protocol_roundtrip(self) -> None:
        cmd_bytes = encode_command("set_targets", heading=135.0, rpm=1600.0)
        decoded = json.loads(cmd_bytes.decode("utf-8"))
        self.assertEqual(decoded["cmd"], "set_targets")
        self.assertEqual(decoded["heading"], 135.0)

        line = '{"type":"telemetry","ts":100,"sensors":{"heading":90.0,"roll":1.2}}'
        parsed = parse_telemetry_line(line)
        self.assertIsNotNone(parsed)
        self.assertEqual(parsed["sensors"]["heading"], 90.0)
        self.assertIsNone(parse_telemetry_line("invalid json"))

    def test_simulator_pid_convergence(self) -> None:
        sim = ShipSimulator()
        sim.set_targets(heading=150.0, rpm=1800.0, roll=8.0, fin_enabled=True)
        for _ in range(120):
            frame = sim.step(dt=0.1)
        self.assertAlmostEqual(frame["sensors"]["heading"], 150.0, delta=8.0)
        self.assertAlmostEqual(frame["sensors"]["rpm"], 1800.0, delta=120.0)
        self.assertAlmostEqual(frame["sensors"]["roll"], 8.0, delta=2.5)
        self.assertTrue(frame["actuators"]["fin_enabled"])

    def test_fin_stabilizer_toggle(self) -> None:
        sim = ShipSimulator()
        sim.set_targets(roll=0.0, fin_enabled=False)
        for _ in range(40):
            frame_off = sim.step(dt=0.1)
        self.assertEqual(frame_off["actuators"]["fin_angle"], 0.0)
        self.assertFalse(frame_off["actuators"]["fin_enabled"])

        sim.set_targets(roll=0.0, fin_enabled=True)
        sim.trigger_wave_disturbance(20.0)
        for _ in range(60):
            frame_on = sim.step(dt=0.1)
        self.assertAlmostEqual(frame_on["sensors"]["roll"], 0.0, delta=2.5)

    def test_fault_detector_all_modes(self) -> None:
        det = FaultDetector(stuck_window=5, drift_window=10)
        base = {
            "heading": 90.0,
            "roll": 1.0,
            "pitch": 0.5,
            "rpm": 1400.0,
            "temp": 35.0,
            "water_level": 2.0,
            "voltage": 12.0,
        }

        # 1. 断线检测
        s_disc = dict(base, temp=None)
        res = det.evaluate(s_disc)
        self.assertEqual(res["channel_status"]["temp"], "critical")
        self.assertTrue(any(a["fault_type"] == "DISCONNECT" for a in res["active_alarms"]))

        # 2. 越限报警
        s_over = dict(base, water_level=75.0)
        res = det.evaluate(s_over)
        self.assertEqual(res["channel_status"]["water_level"], "critical")
        self.assertTrue(any(a["fault_type"] == "CRIT_HIGH" for a in res["active_alarms"]))

        # 3. 卡死检测
        for _ in range(6):
            res = det.evaluate(dict(base, temp=42.0))
        self.assertEqual(res["channel_status"]["temp"], "critical")
        self.assertTrue(any(a["fault_type"] == "STUCK" for a in res["active_alarms"]))

        # 4. 漂移检测
        det2 = FaultDetector(stuck_window=10, drift_window=12)
        for i in range(14):
            res = det2.evaluate(dict(base, temp=35.0 + i * 0.8))
        self.assertTrue(any(a["fault_type"] == "DRIFT" and a["channel"] == "temp" for a in res["active_alarms"]))

        # 5. 2S 电池模式自适应阈值（7.8V 正常不误报欠压，11.2V 触发 DRV8833 过压报警）
        det_2s = FaultDetector()
        s_2s_ok = dict(base, voltage=7.8)
        res_2s_ok = det_2s.evaluate(s_2s_ok, frame={"sensors": s_2s_ok, "battery_cells": 2})
        self.assertEqual(res_2s_ok["channel_status"]["voltage"], "normal")

        s_2s_ov = dict(base, voltage=11.2)
        res_2s_ov = det_2s.evaluate(s_2s_ov, frame={"sensors": s_2s_ov, "battery_cells": 2})
        self.assertEqual(res_2s_ov["channel_status"]["voltage"], "critical")

    def test_flask_endpoints(self) -> None:
        client = app.test_client()
        self.assertEqual(client.get("/").status_code, 200)
        self.assertEqual(client.get("/api/ports").status_code, 200)
        res = client.post("/api/targets", json={"heading": 120.0, "rpm": 1500.0, "roll": 5.0, "fin_enabled": True})
        self.assertEqual(res.status_code, 200)
        res = client.post("/api/fault/inject", json={"channel": "temp", "fault": "over_limit"})
        self.assertEqual(res.status_code, 200)
        res = client.post("/api/fault/clear")
        self.assertEqual(res.status_code, 200)

    def test_ack_ignore_and_restore(self) -> None:
        from unittest.mock import patch
        client = app.test_client()
        det = FaultDetector()
        values = dict(heading=90, roll=0, pitch=0, rpm=0, temp=28, water_level=44, voltage=7.5)
        det.evaluate(values)
        rec = det.active_alarms["water_level:WARN_HIGH"]
        with patch.object(manager, "detector", det):
            ack = "/api/alarms/ack"
            self.assertEqual(client.post(ack, json={"id": rec.id}).status_code, 200)
            self.assertFalse(rec.active)
            self.assertTrue(rec.acknowledged)
            det.evaluate(dict(values, water_level=2))
            result = det.evaluate(values)
            self.assertNotIn("water_level:WARN_HIGH", det.active_alarms)
            self.assertEqual(result["ignored_alarms"][0]["id"], rec.id)
            det.evaluate(dict(values, water_level=None))
            self.assertIn("water_level:DISCONNECT", det.active_alarms)
            det.clear_log()
            self.assertEqual(client.post("/api/alarms/restore", json={"id": rec.id}).status_code, 200)
            det.evaluate(values)
            self.assertIn("water_level:WARN_HIGH", det.active_alarms)

    def test_ack_all_and_escalation(self) -> None:
        det = FaultDetector()
        for ch in ("cooling", "temp"):
            det._raise_alarm(ch, "HIGH", "warning", ch, 1, 0)
        det._raise_alarm("safety", "LINK_LOST", "critical", "lost", 0, 0)
        self.assertEqual(det.acknowledge_all(), 3)
        self.assertEqual(set(det.active_alarms), {"safety:LINK_LOST"})
        det._raise_alarm("cooling", "HIGH", "critical", "hot", 2, 1)
        self.assertIn("cooling:HIGH", det.active_alarms)
        self.assertEqual(set(det.ignored_alarms), {"temp:HIGH"})

    def test_ignore_stuck(self) -> None:
        from unittest.mock import patch
        client = app.test_client()
        det = FaultDetector(stuck_window=3)
        values = dict(heading=90, roll=0, pitch=0, rpm=0, temp=28, water_level=44, voltage=7.5)
        url = "/api/alarms/ignore_stuck"
        with patch.object(manager, "detector", det):
            for _ in range(3):
                det.evaluate(values)
            self.assertIn("temp:STUCK", det.active_alarms)
            self.assertEqual(client.post(url, json={"enabled": "false"}).status_code, 400)
            self.assertTrue(client.post(url, json={"enabled": True}).json["ignore_stuck"])
            result = det.evaluate(dict(values, pitch=None))
            self.assertTrue(result["ignore_stuck"])
            self.assertFalse(any(a["fault_type"] == "STUCK" for a in result["active_alarms"]))
            self.assertTrue(any(a["fault_type"] == "STUCK" for a in result["alarm_log"]))
            self.assertIn("pitch:DISCONNECT", det.active_alarms)
            self.assertIn("water_level:WARN_HIGH", det.active_alarms)
            self.assertFalse(client.post(url, json={"enabled": False}).json["ignore_stuck"])
            det.evaluate(values)
            self.assertIn("temp:STUCK", det.active_alarms)

    def test_buzzer_command(self) -> None:
        from unittest.mock import patch
        client = app.test_client()
        self.assertEqual(client.post("/api/buzzer", json={"muted": "false"}).status_code, 400)
        with patch.object(manager, "_send_hardware_cmd") as send, patch.object(manager, "mode", "wifi"), patch.object(manager, "wifi_remote_addr", ("127.0.0.1", 8889)), patch.object(manager, "udp_socket"), patch.object(manager, "_latest_frame", {}):
            self.assertEqual(client.post("/api/buzzer", json={"muted": True}).status_code, 409)
            send.assert_not_called()
            manager._latest_frame["buzzer_muted"] = False
            for muted in (True, False):
                self.assertEqual(client.post("/api/buzzer", json={"muted": muted}).status_code, 200)
                send.assert_called_with(encode_command("set_buzzer", muted=muted))

    def test_wifi_udp_mode(self) -> None:
        client = app.test_client()
        # 使用随机高端口避免冲突
        res = client.post("/api/wifi/start", json={"port": 18888})
        self.assertEqual(res.status_code, 200)
        self.assertEqual(manager.mode, "wifi")

        # 模拟 ESP32 发送一帧 UDP 遥测包
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        payload = json.dumps({
            "type": "telemetry",
            "ts": 1024,
            "sensors": {
                "heading": 115.5,
                "roll": 3.2,
                "pitch": -1.1,
                "rpm": 1650.0,
                "temp": 38.0,
                "water_level": 2.0,
                "voltage": 11.9,
            },
            "actuators": {"rudder_angle": -5.0, "motor_pwm": 62.0},
            "targets": {"heading": 120.0, "rpm": 1700.0},
            "alarm_active": False,
        }).encode("utf-8") + b"\n"
        sock.sendto(payload, ("127.0.0.1", 18888))
        sock.close()

        time.sleep(0.05)
        parsed = manager._drain_udp_packets()
        self.assertIsNotNone(parsed)
        self.assertEqual(parsed["sensors"]["heading"], 115.5)
        self.assertIsNotNone(manager.wifi_remote_addr)

        res_stop = client.post("/api/wifi/stop")
        self.assertEqual(res_stop.status_code, 200)
        self.assertEqual(manager.mode, "sim")

    def test_multi_system_scenarios(self) -> None:
        def run_scenario(name: str, steps: int = 30, target_heading: float = 90.0):
            sim = ShipSimulator()
            det = FaultDetector()
            sim.set_targets(heading=target_heading, rpm=1800.0, roll=0.0, fin_enabled=True)
            sim.inject_scenario(name)
            diag = {}
            for _ in range(steps):
                frame = sim.step(dt=0.1)
                diag = det.evaluate(frame["sensors"], frame=frame, dt=0.1)
                sim.apply_detector_commands(diag["commands"])
            return frame, diag

        # 1. 主机冷却不足
        _, diag = run_scenario("cooling_low_flow", steps=25)
        self.assertTrue(any(a["fault_type"] == "COOLING_LOW_FLOW" for a in diag["active_alarms"]))

        # 2. 机舱进水：泵未启动 vs 正常排水
        _, diag_no_pump = run_scenario("bilge_pump_no_start", steps=20)
        self.assertIn("排水泵未启动", diag_no_pump["subsystem_states"]["bilge"])

        _, diag_drain = run_scenario("bilge_normal_drain", steps=55)
        self.assertEqual(diag_drain["subsystem_states"]["bilge"], "正常")

        # 3. 减摇鳍卡滞
        _, diag_jam = run_scenario("fin_jam", steps=25)
        self.assertTrue(any(a["fault_type"] == "FIN_JAM" for a in diag_jam["active_alarms"]))

        # 4. 主电源失电 -> 备用供电恢复 vs 启动失败
        _, diag_pwr_ok = run_scenario("power_loss_ok", steps=30)
        self.assertEqual(diag_pwr_ok["subsystem_states"]["power"], "备用供电已恢复")

        _, diag_pwr_fail = run_scenario("power_backup_start_fail", steps=20)
        self.assertEqual(diag_pwr_fail["subsystem_states"]["power"], "备用发电机启动失败")

        # 5. 离合器意外脱开 vs 主动空挡
        _, diag_clutch = run_scenario("clutch_slip", steps=25)
        self.assertTrue(any(a["fault_type"] == "CLUTCH_DISENGAGED" for a in diag_clutch["active_alarms"]))

        _, diag_neutral = run_scenario("neutral_gear", steps=25)
        self.assertEqual(diag_neutral["subsystem_states"]["propulsion"], "主动空挡")
        self.assertFalse(any(a["fault_type"] == "CLUTCH_DISENGAGED" for a in diag_neutral["active_alarms"]))

        # 6. 舵机高负载旁通开启跟踪异常
        _, diag_rudder = run_scenario("rudder_bypass_open", steps=25, target_heading=150.0)
        self.assertTrue(any(a["fault_type"] == "RUDDER_HYD_WEAK" for a in diag_rudder["active_alarms"]))

    def test_random_event_endpoint(self) -> None:
        client = app.test_client()
        r1 = client.post("/api/scenario/random")
        self.assertEqual(r1.status_code, 200)
        d1 = r1.get_json()
        self.assertTrue(d1["ok"])
        self.assertIn("id", d1["event"])
        self.assertIn("name", d1["event"])

        r2 = client.post("/api/scenario/random")
        self.assertEqual(r2.status_code, 200)
        d2 = r2.get_json()
        self.assertTrue(d2["ok"])
        self.assertNotEqual(d1["event"]["id"], d2["event"]["id"])
        self.assertGreaterEqual(len(manager.simulator.scenario_log), 2)
        self.assertTrue(manager.simulator.scenario_log[0]["is_random"])

        res_norm = client.post("/api/scenario/inject", json={"scenario": "normal"})
        self.assertEqual(res_norm.status_code, 200)

    def test_voyage_modes(self) -> None:
        client = app.test_client()
        for mode in ("patrol", "zigzag", "circle"):
            res = client.post("/api/voyage/mode", json={"mode": mode})
            self.assertEqual(res.status_code, 200)
            self.assertEqual(res.get_json()["mode"], mode)

        sim = ShipSimulator()
        sim.set_voyage_mode("circle")
        h0 = sim.target_heading
        for _ in range(20):
            sim.step(dt=0.1)
        self.assertNotAlmostEqual(sim.target_heading, h0, delta=1.0)

        sim.set_voyage_mode("zigzag")
        f1 = sim.step(dt=0.1)
        self.assertIn(f1["targets"]["heading"], (55.0, 125.0))

        sim.set_targets(heading=90.0)
        self.assertEqual(sim.voyage_mode, "manual")

        res_man = client.post("/api/voyage/mode", json={"mode": "manual"})
        self.assertEqual(res_man.status_code, 200)

    def test_hardware_sim_linkage_modes(self) -> None:
        class DummySerial:
            def __init__(self) -> None:
                self.is_open = True
                self.written: list[bytes] = []

            def write(self, data: bytes) -> int:
                self.written.append(data)
                return len(data)

            def close(self) -> None:
                self.is_open = False

        client = app.test_client()
        # 1. API 校验：合法与非法联动模式
        self.assertEqual(client.post("/api/linkage", json={"mode": "invalid"}).status_code, 400)
        r_hyb = client.post("/api/linkage", json={"mode": "hybrid"})
        self.assertEqual(r_hyb.status_code, 200)
        self.assertEqual(r_hyb.get_json()["linkage_mode"], "hybrid")

        # 模拟连接串口
        dummy = DummySerial()
        with manager._lock:
            manager.serial_port = dummy
            manager.port_name = "COM8"
            manager.mode = "serial"
            manager._reset_hw_sync_state()

        try:
            # 2. 方案 A（半物理混合）：串口模式下允许触发场景、随机事件与航行任务
            self.assertEqual(client.post("/api/scenario/inject", json={"scenario": "bilge_pump_no_start"}).status_code, 200)
            self.assertEqual(client.post("/api/voyage/mode", json={"mode": "patrol"}).status_code, 200)
            self.assertEqual(client.post("/api/scenario/random").status_code, 200)
            self.assertEqual(client.post("/api/scenario/inject", json={"scenario": "normal"}).status_code, 200)

            sim_frame = manager.simulator.step(dt=0.1)
            hw_frame = {
                "type": "telemetry",
                "ts": 12345,
                "sensors": {
                    "heading": 101.25,
                    "roll": -12.34,
                    "pitch": 3.45,
                    "rpm": 1410.0,
                    "temp": 32.0,
                    "water_level": 0.0,
                    "voltage": 12.0,
                },
                "actuators": {"rudder_angle": 1.5, "fin_angle": 18.0, "fin_enabled": True, "motor_pwm": 47.0},
                "targets": {"heading": 90.0, "rpm": 1400.0, "roll": 0.0},
                "alarm_active": False,
            }
            fused = manager._fuse_hybrid_frame(hw_frame, sim_frame)
            self.assertEqual(fused["sensors"]["roll"], -12.34)
            self.assertEqual(fused["sensors"]["pitch"], 3.45)
            self.assertEqual(fused["sensors"]["heading"], 101.25)
            self.assertEqual(fused["sensors"]["water_level"], sim_frame["sensors"]["water_level"])

            # MPU6050 真实断线（null）必须最高优先级保留
            hw_disc = {**hw_frame, "sensors": {**hw_frame["sensors"], "roll": None, "pitch": None}}
            fused_disc = manager._fuse_hybrid_frame(hw_disc, sim_frame)
            self.assertIsNone(fused_disc["sensors"]["roll"])
            self.assertIsNone(fused_disc["sensors"]["pitch"])

            # 下发报警（含 OLED 故障文本）与目标到串口
            oled_msg = manager._format_oled_alarm_msg({
                "active_alarms": [{"severity": "critical", "fault_type": "PUMP_NO_START", "channel": "bilge", "timestamp": 1.0}]
            })
            self.assertEqual(oled_msg, "PUMP NO START")
            manager._sync_hardware_outputs(True, sim_frame=sim_frame, alarm_msg=oled_msg)
            cmds = [json.loads(b.decode("utf-8")) for b in dummy.written]
            self.assertTrue(any(c["cmd"] == "set_alarm" and c["active"] is True and c.get("msg") == "PUMP NO START" for c in cmds))
            self.assertTrue(any(c["cmd"] == "set_targets" for c in cmds))

            # 3. 方案 B（仿真主控硬件）：将仿真横摇反向映射为 roll 目标以驱动台架 SG90
            dummy.written.clear()
            r_sim = client.post("/api/linkage", json={"mode": "sim_master"})
            self.assertEqual(r_sim.status_code, 200)
            sim_wave_frame = {
                **sim_frame,
                "sensors": {**sim_frame["sensors"], "roll": 14.5},
                "targets": {"heading": 120.0, "rpm": 1800.0, "roll": 0.0},
            }
            manager._sync_hardware_outputs(False, sim_frame=sim_wave_frame)
            cmds_b = [json.loads(b.decode("utf-8")) for b in dummy.written]
            tgt_cmds = [c for c in cmds_b if c["cmd"] == "set_targets"]
            self.assertEqual(len(tgt_cmds), 1)
            self.assertEqual(tgt_cmds[0]["roll"], -14.5)
            self.assertEqual(tgt_cmds[0]["rpm"], 1800.0)

            # 4. 纯硬件模式（off）下拒绝仿真场景/随机事件
            self.assertEqual(client.post("/api/linkage", json={"mode": "off"}).status_code, 200)
            self.assertEqual(client.post("/api/scenario/inject", json={"scenario": "fin_jam"}).status_code, 400)
            self.assertEqual(client.post("/api/scenario/random").status_code, 400)
        finally:
            manager.disconnect_all()
            manager.set_linkage_mode("off")

    def test_a6_pcb_thresholds_and_metadata(self) -> None:
        # 1. /api/state 暴露 A6 硬件配置档案
        client = app.test_client()
        snap = client.get("/api/state").get_json()
        self.assertIn("pcb_profile", snap)
        self.assertEqual(snap["pcb_profile"]["board_rev"], "A6")
        self.assertAlmostEqual(snap["pcb_profile"]["volt_divider_ratio"], 11.8 / 1.8, places=3)
        self.assertAlmostEqual(snap["pcb_profile"]["water_ref_max_mv"], 3300.0 * 10.0 / 32.0, places=2)

        # 2. A6 2S 电压自适应阈值（含 TPS56339 ~6.7V UVLO 与 DRV8833 >=9.6V 过压保护）
        base = {
            "heading": 90.0,
            "roll": 0.5,
            "pitch": 0.2,
            "rpm": 1200.0,
            "temp": 30.0,
            "water_level": 5.0,
        }
        cases = [
            (6.5, "critical", "CRIT_LOW"),
            (6.9, "warning", "WARN_LOW"),
            (7.4, "normal", None),
            (8.4, "normal", None),
            (8.8, "warning", "WARN_HIGH"),
            (9.7, "critical", "CRIT_HIGH"),
            (11.2, "critical", "CRIT_HIGH"),
        ]
        for volt, expected_status, expected_fault in cases:
            det = FaultDetector()
            sensors = dict(base, voltage=volt)
            frame = {"sensors": sensors, "battery_cells": 2, "battery_present": True, "board_rev": "A6"}
            res = det.evaluate(sensors, frame=frame)
            self.assertEqual(res["channel_status"]["voltage"], expected_status, f"voltage={volt}V")
            if expected_fault:
                self.assertTrue(
                    any(a["channel"] == "voltage" and a["fault_type"] == expected_fault for a in res["active_alarms"]),
                    f"Expected {expected_fault} at {volt}V",
                )

        # 3. A6 遥测帧解析与半物理混合元数据透传（不误触发 12V 仿真母线 2S 过压报警）
        raw_line = json.dumps({
            "type": "telemetry",
            "ts": 2048,
            "board_rev": "A6",
            "sensors": {**base, "voltage": 7.81},
            "actuators": {"rudder_angle": 0.0, "fin_angle": 1.2, "fin_enabled": True, "motor_pwm": 0.0},
            "targets": {"heading": 90.0, "rpm": 0.0, "roll": 0.0},
            "battery_cells": 2,
            "battery_present": False,
            "alarm_active": False,
        })
        parsed = parse_telemetry_line(raw_line)
        self.assertIsNotNone(parsed)
        self.assertEqual(parsed["board_rev"], "A6")
        self.assertFalse(parsed["battery_present"])

        sim_frame = ShipSimulator().step(dt=0.1)
        fused = manager._fuse_hybrid_frame(parsed, sim_frame)
        self.assertEqual(fused["hw_board_rev"], "A6")
        self.assertEqual(fused["hw_battery_cells"], 2)
        self.assertFalse(fused["hw_battery_present"])
        self.assertNotIn("battery_cells", fused)
        det_hyb = FaultDetector()
        hyb_diag = det_hyb.evaluate(fused["sensors"], frame=fused)
        self.assertEqual(hyb_diag["channel_status"]["voltage"], "normal")

    def test_a6_firmware_matches_pcb_netlist_and_bom(self) -> None:
        root = Path(__file__).resolve().parent.parent
        a6_dir = root / "hardware" / "esp32_carrier_pcb_a6" / "04_核对"
        ino_path = root / "firmware" / "ship_mcu_controller" / "ship_mcu_controller.ino"

        self.assertTrue((a6_dir / "A6_引脚网络.csv").exists())
        self.assertTrue((a6_dir / "A6_全板清单.csv").exists())

        # 读取 A6_引脚网络.csv 中 U2 (ESP32-S3-N16R8 44P) 各焊盘网络
        u2_nets: dict[int, str] = {}
        with (a6_dir / "A6_引脚网络.csv").open(encoding="utf-8-sig") as f:
            for row in csv.DictReader(f):
                if row["位号"] == "U2":
                    u2_nets[int(row["焊盘"])] = row["网络"]

        # YD-ESP32-S3-N16R8 物理焊盘编号 -> GPIO 编号映射
        u2_pad_to_gpio = {
            4: 4, 5: 5, 6: 6, 7: 7, 8: 15, 9: 16, 10: 17, 11: 18, 12: 8, 15: 9, 20: 14,
            26: 1, 27: 2, 28: 42, 29: 41, 30: 40, 31: 39, 32: 38, 40: 21,
        }
        net_to_gpio = {u2_nets[pad]: gpio for pad, gpio in u2_pad_to_gpio.items()}

        ino_text = ino_path.read_text(encoding="utf-8")
        self.assertIn('#define PCB_REVISION       "A6"', ino_text)

        expected_fw_pins = {
            "PIN_WATER_ADC": "WATER_ADC",
            "PIN_VOLT_ADC": "VOLT_ADC",
            "PIN_DRV_IN1": "DRV_IN1",
            "PIN_DRV_IN2": "DRV_IN2",
            "PIN_DS18B20": "TEMP_DQ",
            "PIN_DRV_SLEEP": "DRV_SLP_MCU",
            "PIN_SERVO_PWM": "SERVO_PWM",
            "PIN_FIN_PWM": "FIN_PWM",
            "PIN_I2C_SDA": "I2C_SDA",
            "PIN_I2C_SCL": "I2C_SCL",
            "PIN_BUZZER": "BUZZER_CTRL",
            "PIN_LED_OK": "LED_OK",
            "PIN_LED_ALARM": "LED_ALARM",
            "PIN_ENCODER_A": "ENC_A",
            "PIN_ENCODER_B": "ENC_B",
            "PIN_LCD_CS": "LCD_CS_3V",
            "PIN_LCD_SID": "LCD_SID_3V",
            "PIN_LCD_SCLK": "LCD_SCLK_3V",
            "PIN_LCD_RST": "LCD_RST_3V",
        }
        for const_name, net_name in expected_fw_pins.items():
            m = re.search(rf"const\s+int\s+{const_name}\s*=\s*(\d+)\s*;", ino_text)
            self.assertIsNotNone(m, f"Missing {const_name} in firmware")
            self.assertEqual(int(m.group(1)), net_to_gpio[net_name], f"{const_name} mismatch for net {net_name}")

        # 核对 A6_全板清单.csv 关键分压阻值与固件/后端常量一致
        bom_params: dict[str, str] = {}
        with (a6_dir / "A6_全板清单.csv").open(encoding="utf-8-sig") as f:
            for row in csv.DictReader(f):
                bom_params[row["位号"]] = row["参数"]

        self.assertIn("10k", bom_params["R1"])
        self.assertIn("1.8k", bom_params["R2"])
        self.assertIn("22k", bom_params["R34"])
        self.assertIn("10k", bom_params["RV2"])

        def fw_float(name: str) -> float:
            m = re.search(rf"const\s+float\s+{name}\s*=\s*([0-9.]+)f\s*;", ino_text)
            self.assertIsNotNone(m, f"Missing {name} in firmware")
            return float(m.group(1))

        self.assertAlmostEqual(fw_float("VOLT_R1_KOHM"), A6_PCB_PROFILE["volt_divider_r1_kohm"])
        self.assertAlmostEqual(fw_float("VOLT_R2_KOHM"), A6_PCB_PROFILE["volt_divider_r2_kohm"])
        self.assertAlmostEqual(fw_float("WATER_R34_KOHM"), A6_PCB_PROFILE["water_r34_kohm"])
        self.assertAlmostEqual(fw_float("WATER_POT_KOHM"), A6_PCB_PROFILE["water_pot_kohm"])

    def test_motor_arming_and_estop_interlock(self) -> None:
        sim = ShipSimulator()
        sim.set_targets(heading=150.0, rpm=2000.0, roll=0.0, fin_enabled=True)

        # 1. 上锁电机：目标转速非零也必须强行输出 0% PWM
        self.assertFalse(sim.set_motor_armed(False))
        frame_locked = sim.step(dt=0.1)
        self.assertFalse(frame_locked["safety"]["motor_armed"])
        self.assertEqual(frame_locked["actuators"]["motor_pwm"], 0.0)

        # 2. 重新解锁后正常输出推进 PWM
        self.assertTrue(sim.set_motor_armed(True))
        frame_armed = sim.step(dt=0.1)
        self.assertTrue(frame_armed["safety"]["motor_armed"])
        self.assertGreater(frame_armed["actuators"]["motor_pwm"], 0.0)

        # 3. 急停锁存：停桨、双舵回中、拒绝直接解锁
        sim.set_estop(True)
        self.assertFalse(sim.set_motor_armed(True))
        frame_estop = sim.step(dt=0.1)
        self.assertTrue(frame_estop["safety"]["estop_active"])
        self.assertFalse(frame_estop["safety"]["motor_armed"])
        self.assertEqual(frame_estop["actuators"]["motor_pwm"], 0.0)
        self.assertEqual(frame_estop["actuators"]["rudder_angle"], 0.0)
        self.assertEqual(frame_estop["actuators"]["fin_angle"], 0.0)

        # 4. 解除急停后保持电机锁定，须显式再次解锁
        sim.set_estop(False)
        self.assertFalse(sim.motor_armed)
        self.assertTrue(sim.set_motor_armed(True))

        # 5. 断联帧自动触发 ESTOP_ACTIVE / LINK_LOST / MPU_FAULT 严重报警及 OLED 文本映射
        det = FaultDetector()
        disc = TelemetryManager._disconnect_frame()
        diag = det.evaluate(disc["sensors"], frame=disc)
        ftypes = {a["fault_type"] for a in diag["active_alarms"]}
        self.assertIn("ESTOP_ACTIVE", ftypes)
        self.assertIn("LINK_LOST", ftypes)
        self.assertIn("MPU_FAULT", ftypes)
        self.assertIn(TelemetryManager._format_oled_alarm_msg(diag), ("E-STOP ACTIVE", "LINK LOST STOP", "MPU6050 FAULT"))

        # 6. 心跳包保活指令下发测试
        class DummySer:
            def __init__(self) -> None:
                self.is_open = True
                self.buf: list[bytes] = []

            def write(self, data: bytes) -> int:
                self.buf.append(data)
                return len(data)

            def close(self) -> None:
                self.is_open = False

        with tempfile.TemporaryDirectory() as td:
            mgr = TelemetryManager(config_path=Path(td) / "cfg.json")
            ser = DummySer()
            mgr.serial_port = ser
            mgr.mode = "serial"
            mgr._maybe_send_heartbeat_unlocked(time.time())
            self.assertTrue(any(json.loads(b.decode())["cmd"] == "heartbeat" for b in ser.buf))

    def test_servo_independent_debug_calibration_and_persistence(self) -> None:
        # 1. 校准限幅与反向脉宽换算
        rud_cal = sanitize_servo_cal(
            "rudder",
            {"center_us": 1520, "trim_deg": 2.0, "min_deg": -60.0, "max_deg": 55.0, "reversed": True},
        )
        self.assertEqual(rud_cal["min_deg"], -RUDDER_SERVO_MAX_DEG)
        self.assertEqual(rud_cal["max_deg"], RUDDER_SERVO_MAX_DEG)
        us_pos = compute_servo_pulse_us(10.0, rud_cal, RUDDER_SERVO_MAX_DEG)
        # reversed: -10 + trim(+2) = -8 deg -> 1520 - 8*(2000/180) ≈ 1431 us
        self.assertAlmostEqual(us_pos, 1431, delta=1)

        fin_cal = sanitize_servo_cal("fin", {"min_deg": -45.0, "max_deg": 45.0})
        self.assertEqual(fin_cal["min_deg"], -FIN_SERVO_MAX_DEG)
        self.assertEqual(fin_cal["max_deg"], FIN_SERVO_MAX_DEG)

        # 2. 独立持久化保存、重启加载、恢复默认 + 独立调试自动锁电机
        with tempfile.TemporaryDirectory() as td:
            cfg_file = Path(td) / "cal.json"
            mgr1 = TelemetryManager(config_path=cfg_file)
            st = mgr1.set_servo_test(True, rudder=-40.0, fin=35.0)
            self.assertTrue(st["active"])
            self.assertFalse(st["motor_armed"])
            self.assertEqual(st["rudder"], -34.0)
            self.assertEqual(st["fin"], 30.0)
            self.assertAlmostEqual(st["rudder_blade_angle"], 20.22, delta=0.05)

            mgr1.update_servo_calibration(
                "rudder",
                {"center_us": 1515, "trim_deg": -1.5, "min_deg": -32.0, "max_deg": 32.0, "reversed": True},
                save=False,
            )
            mgr1.send_pid("heading", 1.8, 0.2, 0.5, save=False)
            saved = mgr1.save_config()
            self.assertTrue(saved["saved"])
            self.assertTrue(cfg_file.exists())

            # 重新实例化应自动恢复已保存参数
            mgr2 = TelemetryManager(config_path=cfg_file)
            loaded = mgr2.get_servo_config()
            self.assertTrue(loaded["saved"])
            self.assertEqual(loaded["servo_cal"]["rudder"]["center_us"], 1515.0)
            self.assertEqual(loaded["servo_cal"]["rudder"]["trim_deg"], -1.5)
            self.assertTrue(loaded["servo_cal"]["rudder"]["reversed"])
            self.assertAlmostEqual(loaded["pid"]["heading"]["kp"], 1.8)

            # 恢复出厂默认并删除持久化文件
            reset = mgr2.reset_config()
            self.assertFalse(reset["saved"])
            self.assertEqual(reset["servo_cal"]["rudder"]["center_us"], 1500.0)
            self.assertEqual(reset["servo_cal"]["rudder"]["max_deg"], 34.0)
            self.assertFalse(cfg_file.exists())

        # 3. Flask API 端到端校验（并在结束后恢复默认避免污染工作区）
        client = app.test_client()
        orig_cfg_path = manager._config_path
        with tempfile.TemporaryDirectory() as td:
            manager._config_path = Path(td) / "api_cal.json"
            try:
                self.assertEqual(client.get("/api/servo/config").status_code, 200)
                r_test = client.post("/api/servo/test", json={"active": True, "rudder": 34.0, "fin": -20.0})
                self.assertEqual(r_test.status_code, 200)
                self.assertFalse(r_test.get_json()["motor_armed"])
                r_cal = client.post("/api/servo/calibrate", json={"channel": "rudder", "center_us": 1510, "max_deg": 34})
                self.assertEqual(r_cal.status_code, 200)
                self.assertEqual(client.post("/api/servo/calibrate", json={"channel": "bad"}).status_code, 400)
                self.assertEqual(client.post("/api/config/save").status_code, 200)
                self.assertEqual(client.post("/api/config/reset").status_code, 200)
                self.assertEqual(client.post("/api/servo/test", json={"active": False}).status_code, 200)
                self.assertEqual(client.post("/api/safety/estop", json={"active": True}).status_code, 200)
                self.assertEqual(client.post("/api/safety/estop", json={"active": False}).status_code, 200)
                self.assertEqual(client.post("/api/safety/arm", json={"armed": True}).status_code, 200)
            finally:
                manager._config_path = orig_cfg_path

    def test_steering_34deg_limit_and_kinematics(self) -> None:
        self.assertEqual(RUDDER_SERVO_MAX_DEG, 34.0)
        self.assertEqual(A6_PCB_PROFILE["rudder_servo_max_deg"], 34.0)
        self.assertAlmostEqual(compute_rudder_blade_angle(-34.0), 20.22, delta=0.05)
        self.assertAlmostEqual(compute_rudder_blade_angle(0.0), 0.0, delta=0.02)
        self.assertAlmostEqual(compute_rudder_blade_angle(34.0), -20.70, delta=0.05)

        stbd_neg, port_neg = compute_fin_blade_angles(-30.0)
        stbd_pos, port_pos = compute_fin_blade_angles(30.0)
        self.assertLess(stbd_neg * port_neg, 0.0)
        self.assertAlmostEqual(port_neg, 32.11, delta=0.1)
        self.assertAlmostEqual(stbd_pos, 32.11, delta=0.1)

        # 航向大误差下仿真器舵机输出严格不超过 ±34°
        sim = ShipSimulator()
        sim.set_targets(heading=270.0, rpm=1500.0)
        frame = sim.step(dt=0.1)
        self.assertLessEqual(abs(frame["actuators"]["rudder_angle"]), 34.0)

        # 核对 ESP32 与 STM32 固件均已同步 ±34° 限位
        root = Path(__file__).resolve().parent.parent
        ino_text = (root / "firmware" / "ship_mcu_controller" / "ship_mcu_controller.ino").read_text(encoding="utf-8")
        stm32_text = (root / "firmware" / "stm32f103_keil" / "main.c").read_text(encoding="utf-8")
        self.assertIn("RUDDER_MECH_MAX_DEG = 34.0f", ino_text)
        self.assertIn("34.0f", stm32_text)

    def test_mpu6050_fault_protection(self) -> None:
        sim = ShipSimulator()
        det = FaultDetector()
        sim.set_targets(heading=140.0, rpm=1800.0, roll=0.0, fin_enabled=True)
        sim.inject_fault("roll", "disconnect")
        frame = sim.step(dt=0.1)
        self.assertTrue(frame["safety"]["mpu_fault"])
        self.assertFalse(frame["safety"]["motor_armed"])
        self.assertEqual(frame["actuators"]["rudder_angle"], 0.0)
        self.assertEqual(frame["actuators"]["fin_angle"], 0.0)
        self.assertEqual(frame["actuators"]["motor_pwm"], 0.0)

        diag = det.evaluate(frame["sensors"], frame=frame, dt=0.1)
        self.assertTrue(any(a["fault_type"] == "MPU_FAULT" for a in diag["active_alarms"]))
        self.assertIn("回中保护", diag["subsystem_states"]["fin"])
        self.assertIn("回中保护", diag["subsystem_states"]["rudder"])

        # 核对 ESP32 固件包含完整安全联锁、I2C 恢复、MPU6050 保护与 NVS 持久化实现
        root = Path(__file__).resolve().parent.parent
        ino_text = (root / "firmware" / "ship_mcu_controller" / "ship_mcu_controller.ino").read_text(encoding="utf-8")
        self.assertRegex(ino_text, r"bool\s+motorArmed\s*=\s*false\s*;")
        for token in (
            "Preferences.h",
            "LINK_WATCHDOG_MS",
            "recoverI2cBus()",
            "enterMpuFaultProtection",
            "saveConfigToNvs()",
            "loadConfigFromNvs()",
        ):
            self.assertIn(token, ino_text, f"Missing firmware safeguard: {token}")

    def test_a6_hull_stls_and_digital_twin_sync(self) -> None:
        hull_dir = Path(__file__).resolve().parent.parent / "hardware" / "boat_hull_3d"
        for stl_name in (
            "hull_main_a6.stl",
            "pcb_a6_clamp.stl",
            "pcb_fit_jig_a6.stl",
            "deck_lid_12864_a6.stl",
            "deck_lid_blank_a6.stl",
        ):
            p = hull_dir / stl_name
            self.assertTrue(p.exists() and p.stat().st_size > 1000, f"Missing or empty {stl_name}")

        demo_html = (hull_dir / "assembly_demo.html").read_text(encoding="utf-8")
        self.assertIn('<option value="A6" selected>', demo_html)
        raw_line = demo_html.splitlines()[41]
        raw = json.loads(raw_line.split("const raw=", 1)[1].rstrip(";"))
        for key in ("hull_main_a6", "deck_lid_12864_a6", "deck_lid_blank_a6", "pcb_a6_clamp_installed", "A6"):
            self.assertIn(key, raw, f"Missing {key} in assembly_demo.html")
        self.assertEqual(len(raw["A6"]), 81)


if __name__ == "__main__":
    unittest.main()

