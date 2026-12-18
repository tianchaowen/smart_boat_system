import csv
import json
from pathlib import Path
import re
import socket
import time
import unittest

from backend.app import app, manager
from backend.fault_detector import FaultDetector
from backend.protocol import A6_PCB_PROFILE, encode_command, parse_telemetry_line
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
        a6_dir = root / "hardware" / "A6_最终版" / "04_核对"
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


if __name__ == "__main__":
    unittest.main()
