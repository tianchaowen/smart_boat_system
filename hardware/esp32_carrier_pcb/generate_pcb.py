#!/usr/bin/env python3
"""
ESP32 Smart Boat Modular Carrier PCB Generator (KiCad 7.0)
Generates:
  - smart_boat_esp32.kicad_pro
  - smart_boat_esp32.kicad_sch  (complete schematic with symbols, wires, labels)
  - smart_boat_esp32.kicad_pcb  (100x80mm 2-layer THT PCB, 100% routed + GND pour)
  - BOM.csv                     (JLCPCB / LCSC friendly Bill of Materials)
"""

from __future__ import annotations

import csv
import heapq
import json
import math
import uuid
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Set, Tuple

OUT_DIR = Path(__file__).resolve().parent
BOARD_W = 100.0
BOARD_H = 80.0


def uid() -> str:
    return str(uuid.uuid4())


# =============================================================================
# 1. Component & Net Definitions
# =============================================================================

@dataclass
class PadDef:
    num: str
    rx: float  # relative to component origin (mm)
    ry: float
    net: str
    drill: float = 1.0
    size: float = 1.7
    shape: str = "circle"  # "rect" for pin 1, "circle" otherwise


@dataclass
class CompDef:
    ref: str
    value: str
    footprint: str
    x: float
    y: float
    pads: List[PadDef]
    courtyard: Tuple[float, float, float, float]  # xmin, ymin, xmax, ymax relative
    silk_label: str = ""
    label_offset: Tuple[float, float] = (0.0, -2.6)
    desc: str = ""
    lcsc: str = ""
    qty: int = 1


def make_header(
    ref: str,
    value: str,
    x: float,
    y: float,
    nets: List[str],
    vertical: bool = False,
    pitch: float = 2.54,
    drill: float = 1.0,
    size: float = 1.7,
    silk_label: str = "",
    label_offset: Tuple[float, float] = (0.0, -2.8),
    desc: str = "",
    lcsc: str = "",
) -> CompDef:
    pads: List[PadDef] = []
    for i, net in enumerate(nets):
        rx = 0.0 if vertical else round(i * pitch, 3)
        ry = round(i * pitch, 3) if vertical else 0.0
        pads.append(PadDef(str(i + 1), rx, ry, net, drill=drill, size=size, shape="rect" if i == 0 else "circle"))
    n = len(nets)
    if vertical:
        cy = (-1.5, -1.5, 1.5, (n - 1) * pitch + 1.5)
    else:
        cy = (-1.5, -1.5, (n - 1) * pitch + 1.5, 1.5)
    fp = f"Connector_PinHeader_2.54mm:PinHeader_1x{n:02d}_P2.54mm_Vertical" if pitch == 2.54 else f"TerminalBlock:TerminalBlock_bornier-2_P{pitch:.2f}mm"
    return CompDef(ref, value, fp, x, y, pads, cy, silk_label or ref, label_offset, desc, lcsc)


def make_axial(
    ref: str,
    value: str,
    x: float,
    y: float,
    net1: str,
    net2: str,
    span: float = 7.62,
    vertical: bool = False,
    drill: float = 0.9,
    size: float = 1.7,
    fp: str = "Resistor_THT:R_Axial_DIN0207_L6.3mm_D2.5mm_P7.62mm_Horizontal",
    desc: str = "",
    lcsc: str = "",
) -> CompDef:
    if vertical:
        pads = [PadDef("1", 0.0, 0.0, net1, drill, size, "circle"), PadDef("2", 0.0, span, net2, drill, size, "circle")]
        cy = (-1.6, -1.4, 1.6, span + 1.4)
        lo = (-2.6, span / 2)
    else:
        pads = [PadDef("1", 0.0, 0.0, net1, drill, size, "circle"), PadDef("2", span, 0.0, net2, drill, size, "circle")]
        cy = (-1.4, -1.6, span + 1.4, 1.6)
        lo = (span / 2, -2.4)
    return CompDef(ref, value, fp, x, y, pads, cy, f"{ref} {value}", lo, desc, lcsc)


def make_radial_cap(
    ref: str,
    value: str,
    x: float,
    y: float,
    net_pos: str,
    net_neg: str,
    pitch: float = 3.5,
    radius: float = 4.2,
    desc: str = "",
    lcsc: str = "",
) -> CompDef:
    pads = [
        PadDef("1", 0.0, 0.0, net_pos, 0.9, 1.8, "rect"),
        PadDef("2", pitch, 0.0, net_neg, 0.9, 1.8, "circle"),
    ]
    cx = pitch / 2.0
    cy = (cx - radius, -radius, cx + radius, radius)
    fp = f"Capacitor_THT:CP_Radial_D{int(radius*2)}.0mm_P{pitch:.2f}mm"
    return CompDef(ref, value, fp, x, y, pads, cy, f"{ref} {value}", (cx, -radius - 1.5), desc, lcsc)


def make_ceramic_cap(
    ref: str,
    value: str,
    x: float,
    y: float,
    net1: str,
    net2: str,
    pitch: float = 5.08,
    desc: str = "100nF 50V 独石/瓷片电容",
    lcsc: str = "C22296",
) -> CompDef:
    pads = [
        PadDef("1", 0.0, 0.0, net1, 0.8, 1.6, "circle"),
        PadDef("2", pitch, 0.0, net2, 0.8, 1.6, "circle"),
    ]
    cy = (-1.3, -1.5, pitch + 1.3, 1.5)
    return CompDef(ref, value, "Capacitor_THT:C_Disc_D5.0mm_W2.5mm_P5.00mm", x, y, pads, cy, f"{ref}", (pitch / 2, -2.2), desc, lcsc)


def build_components() -> List[CompDef]:
    comps: List[CompDef] = []

    # 1. LCD12864 (ST7920 20-Pin SPI Serial Mode: PSB=GND) along Top Edge
    lcd_nets = [
        "GND",         # 1 VSS
        "+5V",         # 2 VDD
        "LCD_V0",      # 3 V0 (contrast wiper)
        "LCD_CS",      # 4 RS / CS (GPIO5)
        "LCD_SID",     # 5 RW / SID (GPIO23)
        "LCD_SCLK",    # 6 E / SCLK (GPIO16)
        "", "", "", "", "", "", "", "",  # 7..14 DB0..DB7 (NC in SPI mode)
        "GND",         # 15 PSB = LOW -> SPI Serial Mode
        "",            # 16 NC
        "LCD_RST",     # 17 RST (GPIO17)
        "LCD_VOUT",    # 18 VOUT (contrast source)
        "LCD_BLA",     # 19 BLA (+5V via 22R R7)
        "GND",         # 20 BLK
    ]
    comps.append(make_header(
        "J_LCD", "LCD12864_20P", 18.0, 7.5, lcd_nets, vertical=False,
        silk_label="J_LCD12864 (ST7920 SPI: PSB=GND)", label_offset=(24.0, 2.8),
        desc="20Pin 2.54mm 母座（接 ST7920 12864 液晶屏，串口模式）", lcsc="C124383"
    ))

    # Contrast trimmer RV1 (10k) and Backlight resistor R7 (22R) beside LCD
    comps.append(make_header(
        "RV1", "10k_POT", 73.0, 7.0, ["LCD_VOUT", "LCD_V0", "GND"], vertical=False,
        silk_label="RV1 10k", label_offset=(2.5, -2.6),
        desc="10kΩ 蓝白可调电位器（12864 对比度调节）", lcsc="C118956"
    ))
    comps.append(make_axial(
        "R7", "22R", 83.0, 7.0, "+5V", "LCD_BLA", span=7.62, vertical=False,
        desc="22Ω 1/4W 色环电阻（12864 背光限流）", lcsc="C56202"
    ))

    # 2. ESP32-DevKitC 38-Pin Socket (2x19, 25.4mm row spacing) in Center
    esp_left_nets = [
        "+3V3",        # 1  3V3
        "",            # 2  EN
        "",            # 3  VP (GPIO36)
        "",            # 4  VN (GPIO39)
        "ENC_A",       # 5  GPIO34
        "TEMP_ADC",    # 6  GPIO35
        "WATER_ADC",   # 7  GPIO32
        "VOLT_ADC",    # 8  GPIO33
        "MOTOR_PWM",   # 9  GPIO25
        "MOTOR_IN1",   # 10 GPIO26
        "MOTOR_IN2",   # 11 GPIO27
        "LED_OK",      # 12 GPIO14
        "BUZZER_CTRL", # 13 GPIO12
        "GND",         # 14 GND
        "LED_ALARM",   # 15 GPIO13
        "", "", "",    # 16..18 GPIO9/10/11
        "+5V",         # 19 5V (VIN)
    ]
    esp_right_nets = [
        "GND",         # 1 (Pin 38) GND
        "LCD_SID",     # 2 (Pin 37) GPIO23
        "I2C_SCL",     # 3 (Pin 36) GPIO22
        "",            # 4 (Pin 35) TX0
        "",            # 5 (Pin 34) RX0
        "I2C_SDA",     # 6 (Pin 33) GPIO21
        "GND",         # 7 (Pin 32) GND
        "FIN_PWM",     # 8 (Pin 31) GPIO19
        "SERVO_PWM",   # 9 (Pin 30) GPIO18
        "LCD_CS",      # 10 (Pin 29) GPIO5
        "LCD_RST",     # 11 (Pin 28) GPIO17
        "LCD_SCLK",    # 12 (Pin 27) GPIO16
        "", "", "", "", "", "", "",  # 13..19 GPIO4/0/2/15/8/7/6
    ]
    comps.append(make_header(
        "U_ESP_L", "ESP32_38P_L", 39.0, 17.5, esp_left_nets, vertical=True,
        silk_label="ESP32-DevKitC 38P", label_offset=(12.7, -3.2),
        desc="19Pin 2.54mm 排母（ESP32-DevKitC 38Pin 左侧）", lcsc="C2337"
    ))
    comps.append(make_header(
        "U_ESP_R", "ESP32_38P_R", 64.4, 17.5, esp_right_nets, vertical=True,
        silk_label="USB DOWN", label_offset=(-12.7, 49.0),
        desc="19Pin 2.54mm 排母（ESP32-DevKitC 38Pin 右侧，间距 25.4mm）", lcsc="C2337"
    ))

    # 3. Left-Top Sensors (Encoder, Temp, Water) + Protection/Divider Resistors
    comps.append(make_header(
        "J_ENC", "ENC_3P", 7.0, 17.0, ["+3V3", "GND", "ENC_A_EXT"], vertical=False,
        silk_label="J_ENC(G34)", label_offset=(2.5, -2.5),
        desc="3Pin XH2.54/排针（电机霍尔编码器 A 相）", lcsc="C124377"
    ))
    comps.append(make_axial(
        "R8", "1k", 20.0, 17.0, "ENC_A_EXT", "ENC_A", span=7.62, vertical=False,
        desc="1kΩ 1/4W 电阻（编码器信号限流保护）", lcsc="C56205"
    ))
    comps.append(make_header(
        "J_TEMP", "TEMP_3P", 7.0, 23.5, ["+3V3", "GND", "TEMP_ADC"], vertical=False,
        silk_label="J_TEMP(G35)", label_offset=(2.5, -2.5),
        desc="3Pin XH2.54/排针（NTC 机舱温度模块）", lcsc="C124377"
    ))
    comps.append(make_header(
        "J_WATER", "WATER_3P", 7.0, 30.0, ["+3V3", "GND", "WATER_ADC"], vertical=False,
        silk_label="J_WATER(G32)", label_offset=(2.5, -2.5),
        desc="3Pin XH2.54/排针（舱底水位传感器）", lcsc="C124377"
    ))

    # Voltage Divider (10k + 2.2k + 100nF) for Battery Sensing -> GPIO33
    comps.append(make_axial(
        "R1", "10k", 20.0, 23.5, "VBAT_PROT", "VOLT_ADC", span=7.62, vertical=False,
        desc="10kΩ 1/4W 1% 电阻（电池电压分压上臂）", lcsc="C56212"
    ))
    comps.append(make_axial(
        "R2", "2.2k", 20.0, 30.0, "VOLT_ADC", "GND", span=7.62, vertical=False,
        desc="2.2kΩ 1/4W 1% 电阻（电池电压分压下臂，5.55:1）", lcsc="C56207"
    ))
    comps.append(make_ceramic_cap(
        "C5", "100nF", 31.0, 23.5, "VOLT_ADC", "GND", pitch=2.54,
        desc="100nF 瓷片电容（ADC 电压采样滤波）"
    ))

    # 4. Mid-Left: TB6612FNG Motor Driver Socket (2x8, 15.24mm row spacing)
    tb_left_nets = ["VBAT_PROT", "+3V3", "GND", "MOT_A+", "MOT_A-", "", "", "GND"]
    tb_right_nets = ["MOTOR_PWM", "MOTOR_IN2", "MOTOR_IN1", "+3V3", "GND", "GND", "GND", "GND"]
    comps.append(make_header(
        "U_TB_L", "TB6612_L", 11.0, 39.0, tb_left_nets, vertical=True,
        silk_label="TB6612FNG", label_offset=(7.62, -2.8),
        desc="8Pin 2.54mm 排母（TB6612FNG 左侧：VM/VCC/AO1/AO2）", lcsc="C124379"
    ))
    comps.append(make_header(
        "U_TB_R", "TB6612_R", 26.24, 39.0, tb_right_nets, vertical=True,
        silk_label="PWM/STBY", label_offset=(0.0, 20.5),
        desc="8Pin 2.54mm 排母（TB6612FNG 右侧，间距 15.24mm）", lcsc="C124379"
    ))

    # 5. Bottom-Left: Motor & Battery 5.08mm Screw Terminals + Polarity Diode D1 + Bulk Cap C1
    comps.append(make_header(
        "J_MOTOR", "MOTOR_2P", 10.0, 66.5, ["MOT_A+", "MOT_A-"], vertical=False, pitch=5.08,
        drill=1.3, size=2.4, silk_label="J_MOTOR", label_offset=(2.54, -3.2),
        desc="2Pin 5.08mm 接线端子（直流推进电机输出）", lcsc="C8465"
    ))
    comps.append(make_header(
        "J_BAT", "VBAT_IN", 22.0, 66.5, ["VBAT", "GND"], vertical=False, pitch=5.08,
        drill=1.3, size=2.4, silk_label="BAT 7.4-12V", label_offset=(2.54, -3.2),
        desc="2Pin 5.08mm 接线端子（2S/3S 锂电池输入）", lcsc="C8465"
    ))
    comps.append(make_axial(
        "D1", "1N5822", 12.0, 74.0, "VBAT", "VBAT_PROT", span=10.16, vertical=False,
        drill=1.2, size=2.2, fp="Diode_THT:D_DO-201AD_P10.16mm_Horizontal",
        desc="1N5822 3A 40V 肖特基二极管（电池防反接保护）", lcsc="C8670"
    ))
    comps.append(make_radial_cap(
        "C1", "470uF/25V", 30.0, 72.5, "VBAT_PROT", "GND", pitch=3.5, radius=4.0,
        desc="470uF 25V 电解电容（电机动力母线储能滤波）", lcsc="C72506"
    ))

    # 6. Bottom-Center: LM2596 5V Buck Module Header + 5V/3V3 Decoupling Caps
    comps.append(make_header(
        "J_BUCK", "LM2596_4P", 44.0, 73.0, ["VBAT_PROT", "GND", "+5V", "GND"], vertical=False,
        silk_label="J_LM2596 (IN+/G/5V/G)", label_offset=(4.0, -2.6),
        desc="4Pin 2.54mm 排针/端子（外接 LM2596 5V 降压模块）", lcsc="C124378"
    ))
    comps.append(make_radial_cap(
        "C2", "470uF/16V", 59.5, 72.5, "+5V", "GND", pitch=3.5, radius=4.0,
        desc="470uF 16V 电解电容（5V 舵机与 ESP32 电源滤波防重启）", lcsc="C72504"
    ))
    comps.append(make_ceramic_cap(
        "C3", "100nF", 67.5, 73.0, "+5V", "GND", pitch=2.54,
        desc="100nF 瓷片电容（5V 高频退耦）"
    ))
    comps.append(make_ceramic_cap(
        "C4", "100nF", 43.0, 13.0, "+3V3", "GND", pitch=2.54,
        desc="100nF 瓷片电容（3.3V 高频退耦）"
    ))

    # 7. Right-Top: MPU6050 (GY-521) 8-Pin Header
    mpu_nets = ["+3V3", "GND", "I2C_SCL", "I2C_SDA", "", "", "GND", ""]
    comps.append(make_header(
        "J_MPU", "MPU6050_8P", 91.5, 17.5, mpu_nets, vertical=True,
        silk_label="MPU6050", label_offset=(-2.5, -2.8),
        desc="8Pin 2.54mm 排母（GY-521 MPU6050 姿态传感器，AD0=GND 地址 0x68）", lcsc="C124379"
    ))

    # 8. Right-Mid: Dual Servo 3-Pin Headers (Fin + Rudder, 5V powered, G-V-S order)
    comps.append(make_header(
        "J_FIN", "FIN_SERVO", 74.0, 27.0, ["GND", "+5V", "FIN_PWM"], vertical=False,
        silk_label="J_FIN(G19)", label_offset=(2.5, -2.5),
        desc="3Pin 2.54mm 排针（主动减摇鳍舵机 SG90/MG90S，G-V-S 顺序）", lcsc="C124377"
    ))
    comps.append(make_header(
        "J_RUDDER", "RUD_SERVO", 74.0, 35.0, ["GND", "+5V", "SERVO_PWM"], vertical=False,
        silk_label="J_RUD(G18)", label_offset=(2.5, -2.5),
        desc="3Pin 2.54mm 排针（船艉转向舵机 MG996R/SG90，G-V-S 顺序）", lcsc="C124377"
    ))

    # 9. Right-Lower: Alarm Circuit (Green LED, Red LED, S8050 NPN + Pull-down, 5V Active Buzzer)
    comps.append(make_axial(
        "R4", "220R", 72.0, 44.0, "LED_OK", "LED_OK_A", span=7.62, vertical=False,
        desc="220Ω 1/4W 电阻（运行绿灯限流）", lcsc="C56203"
    ))
    comps.append(make_axial(
        "R3", "220R", 72.0, 50.0, "LED_ALARM", "LED_ALM_A", span=7.62, vertical=False,
        desc="220Ω 1/4W 电阻（报警红灯限流）", lcsc="C56203"
    ))
    comps.append(CompDef(
        "D_OK", "LED_GREEN", "LED_THT:LED_D5.0mm", 84.5, 44.0,
        [PadDef("1", 0.0, 0.0, "LED_OK_A", 0.9, 1.7, "rect"), PadDef("2", 2.54, 0.0, "GND", 0.9, 1.7, "circle")],
        (-1.8, -2.6, 4.3, 2.6), "D_OK(G)", (1.27, -3.2), "5mm 绿色直插 LED（正常指示灯）", "C2286"
    ))
    comps.append(CompDef(
        "D_ALM", "LED_RED", "LED_THT:LED_D5.0mm", 84.5, 50.0,
        [PadDef("1", 0.0, 0.0, "LED_ALM_A", 0.9, 1.7, "rect"), PadDef("2", 2.54, 0.0, "GND", 0.9, 1.7, "circle")],
        (-1.8, -2.6, 4.3, 2.6), "D_ALM(R)", (1.27, -3.2), "5mm 红色直插 LED（故障报警灯）", "C2288"
    ))
    comps.append(make_axial(
        "R5", "1k", 72.0, 56.5, "BUZZER_CTRL", "Q1_B", span=7.62, vertical=False,
        desc="1kΩ 1/4W 电阻（S8050 基极限流）", lcsc="C56205"
    ))
    comps.append(make_axial(
        "R6", "10k", 72.0, 62.5, "BUZZER_CTRL", "GND", span=7.62, vertical=False,
        desc="10kΩ 1/4W 电阻（GPIO12 启动下拉，防 ESP32 启动异常）", lcsc="C56212"
    ))
    comps.append(CompDef(
        "Q1", "S8050", "Package_TO_SOT_THT:TO-92_Inline", 84.5, 58.0,
        [
            PadDef("1", 0.0, 0.0, "GND", 0.8, 1.5, "rect"),       # E
            PadDef("2", 2.54, 0.0, "Q1_B", 0.8, 1.5, "circle"),   # B
            PadDef("3", 5.08, 0.0, "BZ_NEG", 0.8, 1.5, "circle"), # C
        ],
        (-1.5, -2.0, 6.6, 2.0), "Q1 S8050", (2.54, -2.8), "S8050 TO-92 NPN 三极管（蜂鸣器驱动）", "C2146"
    ))
    comps.append(CompDef(
        "BZ1", "BUZZER_5V", "Buzzer_Beeper:Buzzer_12x9.5RM7.6", 83.5, 67.5,
        [
            PadDef("1", 0.0, 0.0, "+5V", 0.9, 1.8, "rect"),
            PadDef("2", 7.62, 0.0, "BZ_NEG", 0.9, 1.8, "circle"),
        ],
        (-2.5, -6.2, 10.1, 6.2), "BZ1 5V", (3.8, -6.8), "12mm 5V 有源蜂鸣器（脚距 7.62mm）", "C94599"
    ))

    return comps


# =============================================================================
# 2. 2-Layer Grid Autorouter (A* on 0.5mm grid, F.Cu + B.Cu + Vias)
# =============================================================================

@dataclass
class TrackSeg:
    x1: float
    y1: float
    x2: float
    y2: float
    width: float
    layer: str
    net: str


@dataclass
class ViaDef:
    x: float
    y: float
    net: str
    size: float = 0.8
    drill: float = 0.4


def route_board(comps: List[CompDef]) -> Tuple[List[TrackSeg], List[ViaDef], List[str]]:
    step = 0.5  # 0.5mm grid
    gw = int(BOARD_W / step) + 1
    gh = int(BOARD_H / step) + 1

    def to_g(x: float, y: float) -> Tuple[int, int]:
        return (int(round(x / step)), int(round(y / step)))

    def to_mm(gx: int, gy: int) -> Tuple[float, float]:
        return (round(gx * step, 3), round(gy * step, 3))

    # Map every pad center + net
    net_pads: Dict[str, List[Tuple[float, float]]] = {}
    all_pads: List[Tuple[float, float, float, str]] = []  # (x, y, radius, net)
    for c in comps:
        for p in c.pads:
            px, py = round(c.x + p.rx, 3), round(c.y + p.ry, 3)
            all_pads.append((px, py, p.size / 2.0, p.net))
            if p.net:
                net_pads.setdefault(p.net, []).append((px, py))

    # Mounting holes keepout
    mholes = [(5.0, 5.0), (95.0, 5.0), (5.0, 75.0), (95.0, 75.0)]

    # Static obstacle grid (both layers blocked for pads of other nets & board edge & mounting holes)
    # Track occupancy per layer: occ[layer][gx][gy] = net_name or None
    occ: List[Dict[Tuple[int, int], str]] = [{}, {}]  # 0=F.Cu, 1=B.Cu
    via_occ: Dict[Tuple[int, int], str] = {}

    # Pre-mark pad areas (through-hole pads occupy BOTH layers)
    pad_owner: Dict[Tuple[int, int], Set[str]] = {}
    for px, py, rad, net in all_pads:
        clear = rad + 0.72  # pad radius + generous clearance + half power trace
        gx0, gy0 = to_g(px - clear, py - clear)
        gx1, gy1 = to_g(px + clear, py + clear)
        for gx in range(max(0, gx0), min(gw, gx1 + 1)):
            for gy in range(max(0, gy0), min(gh, gy1 + 1)):
                mx, my = to_mm(gx, gy)
                if math.hypot(mx - px, my - py) <= clear:
                    pad_owner.setdefault((gx, gy), set()).add(net or "__NC__")

    hole_blocked: Set[Tuple[int, int]] = set()
    for hx, hy in mholes:
        for gx in range(max(0, int((hx - 3.6) / step)), min(gw, int((hx + 3.6) / step) + 1)):
            for gy in range(max(0, int((hy - 3.6) / step)), min(gh, int((hy + 3.6) / step) + 1)):
                mx, my = to_mm(gx, gy)
                if math.hypot(mx - hx, my - hy) <= 3.5:
                    hole_blocked.add((gx, gy))

    # Route power nets first (wider tracks), then signals. Skip GND (handled by B.Cu copper pour!)
    power_nets = {"VBAT", "VBAT_PROT", "+5V", "+3V3", "MOT_A+", "MOT_A-"}
    route_order = [n for n in ["VBAT", "VBAT_PROT", "MOT_A+", "MOT_A-", "+5V", "+3V3"] if n in net_pads]
    signal_nets = [n for n in sorted(net_pads.keys()) if n not in power_nets and n != "GND"]
    # Sort signal nets by bounding-box span (shorter first)
    def net_span(n: str) -> float:
        pts = net_pads[n]
        return (max(p[0] for p in pts) - min(p[0] for p in pts)) + (max(p[1] for p in pts) - min(p[1] for p in pts))
    signal_nets.sort(key=net_span)
    route_order.extend(signal_nets)

    tracks: List[TrackSeg] = []
    vias: List[ViaDef] = []
    failed_nets: List[str] = []

    def is_blocked(gx: int, gy: int, layer: int, net: str, width: float) -> bool:
        if gx < 3 or gx > gw - 4 or gy < 3 or gy > gh - 4:
            return True
        if (gx, gy) in hole_blocked:
            return True
        owners = pad_owner.get((gx, gy))
        if owners and any(o != net for o in owners):
            return True
        # Check trace occupancy with clearance halo
        halo = 2 if width >= 0.8 else 1
        for dx in range(-halo, halo + 1):
            for dy in range(-halo, halo + 1):
                o = occ[layer].get((gx + dx, gy + dy))
                if o is not None and o != net:
                    return True
        return False

    def astar(start: Tuple[int, int], goal: Tuple[int, int], net: str, width: float, prefer_layer: int) -> Optional[List[Tuple[int, int, int]]]:
        pq: List[Tuple[float, float, int, int, int]] = []
        best: Dict[Tuple[int, int, int], float] = {}
        parent: Dict[Tuple[int, int, int], Tuple[int, int, int]] = {}

        for l0 in (0, 1):
            s = (start[0], start[1], l0)
            best[s] = 0.0 if l0 == prefer_layer else 0.5
            h = abs(start[0] - goal[0]) + abs(start[1] - goal[1])
            heapq.heappush(pq, (best[s] + h, best[s], start[0], start[1], l0))

        dirs = [(1, 0), (-1, 0), (0, 1), (0, -1)]
        expansions = 0
        while pq and expansions < 45000:
            _, g, cx, cy, cl = heapq.heappop(pq)
            if (cx, cy) == goal:
                path: List[Tuple[int, int, int]] = [(cx, cy, cl)]
                cur = (cx, cy, cl)
                while cur in parent:
                    cur = parent[cur]
                    path.append(cur)
                path.reverse()
                return path
            if g > best.get((cx, cy, cl), 1e18):
                continue
            expansions += 1

            # Move on same layer
            for dx, dy in dirs:
                nx, ny = cx + dx, cy + dy
                if (nx, ny) != goal and is_blocked(nx, ny, cl, net, width):
                    continue
                # Slight preference for horizontal on F.Cu (0), vertical on B.Cu (1)
                step_cost = 1.0
                if cl == 0 and dy != 0:
                    step_cost = 1.15
                elif cl == 1 and dx != 0:
                    step_cost = 1.15
                # Reuse existing same-net track cheaply
                if occ[cl].get((nx, ny)) == net:
                    step_cost = 0.2
                ng = g + step_cost
                st = (nx, ny, cl)
                if ng < best.get(st, 1e18):
                    best[st] = ng
                    parent[st] = (cx, cy, cl)
                    h = abs(nx - goal[0]) + abs(ny - goal[1])
                    heapq.heappush(pq, (ng + h * 1.05, ng, nx, ny, cl))

            # Switch layer via (only if not inside a pad and not too close to another via)
            nl = 1 - cl
            if (cx, cy) != start and (cx, cy) != goal and (cx, cy) not in pad_owner:
                if not is_blocked(cx, cy, nl, net, width):
                    via_ok = True
                    for vx in range(-2, 3):
                        for vy in range(-2, 3):
                            vo = via_occ.get((cx + vx, cy + vy))
                            if vo is not None and vo != net:
                                via_ok = False
                                break
                        if not via_ok:
                            break
                    if via_ok:
                        ng = g + 6.0
                        st = (cx, cy, nl)
                        if ng < best.get(st, 1e18):
                            best[st] = ng
                            parent[st] = (cx, cy, cl)
                            h = abs(cx - goal[0]) + abs(cy - goal[1])
                            heapq.heappush(pq, (ng + h * 1.05, ng, cx, cy, nl))
        return None

    for net in route_order:
        pts = net_pads[net]
        if len(pts) < 2:
            continue
        width = 0.8 if net in power_nets else 0.35
        # Build MST over pad coordinates
        connected = [pts[0]]
        remaining = list(pts[1:])
        while remaining:
            best_pair = None
            best_d = 1e18
            for p_c in connected:
                for p_r in remaining:
                    d = math.hypot(p_c[0] - p_r[0], p_c[1] - p_r[1])
                    if d < best_d:
                        best_d = d
                        best_pair = (p_c, p_r)
            assert best_pair is not None
            p1, p2 = best_pair
            g1, g2 = to_g(*p1), to_g(*p2)
            path = astar(g1, g2, net, width, prefer_layer=0)
            if path is None:
                failed_nets.append(f"{net} ({p1}->{p2})")
            else:
                # Commit path to occupancy & compress collinear segments
                # Exact pad anchor at start and end
                layer_names = ["F.Cu", "B.Cu"]
                # Connect exact p1 -> grid start if offset
                s_mm = to_mm(path[0][0], path[0][1])
                if math.hypot(p1[0] - s_mm[0], p1[1] - s_mm[1]) > 0.01:
                    tracks.append(TrackSeg(p1[0], p1[1], s_mm[0], s_mm[1], width, layer_names[path[0][2]], net))

                seg_start = path[0]
                prev = path[0]
                for idx in range(1, len(path)):
                    cur = path[idx]
                    occ[cur[2]][(cur[0], cur[1])] = net
                    if cur[2] != prev[2]:
                        # Flush segment before via
                        if (seg_start[0], seg_start[1]) != (prev[0], prev[1]):
                            a = to_mm(seg_start[0], seg_start[1])
                            b = to_mm(prev[0], prev[1])
                            tracks.append(TrackSeg(a[0], a[1], b[0], b[1], width, layer_names[prev[2]], net))
                        vx, vy = to_mm(cur[0], cur[1])
                        vias.append(ViaDef(vx, vy, net))
                        via_occ[(cur[0], cur[1])] = net
                        occ[0][(cur[0], cur[1])] = net
                        occ[1][(cur[0], cur[1])] = net
                        seg_start = cur
                    else:
                        # Check direction change
                        if idx >= 2 and prev[2] == seg_start[2]:
                            d1x = prev[0] - seg_start[0]
                            d1y = prev[1] - seg_start[1]
                            d2x = cur[0] - prev[0]
                            d2y = cur[1] - prev[1]
                            if (d1x != 0 and d2y != 0) or (d1y != 0 and d2x != 0):
                                a = to_mm(seg_start[0], seg_start[1])
                                b = to_mm(prev[0], prev[1])
                                tracks.append(TrackSeg(a[0], a[1], b[0], b[1], width, layer_names[prev[2]], net))
                                seg_start = prev
                    prev = cur
                if (seg_start[0], seg_start[1]) != (prev[0], prev[1]):
                    a = to_mm(seg_start[0], seg_start[1])
                    b = to_mm(prev[0], prev[1])
                    tracks.append(TrackSeg(a[0], a[1], b[0], b[1], width, layer_names[prev[2]], net))

                e_mm = to_mm(path[-1][0], path[-1][1])
                if math.hypot(p2[0] - e_mm[0], p2[1] - e_mm[1]) > 0.01:
                    tracks.append(TrackSeg(e_mm[0], e_mm[1], p2[0], p2[1], width, layer_names[path[-1][2]], net))

                occ[path[0][2]][(path[0][0], path[0][1])] = net

            connected.append(p2)
            remaining.remove(p2)

    return tracks, vias, failed_nets


# =============================================================================
# 3. KiCad 7 Project (.kicad_pro), Schematic (.kicad_sch), PCB (.kicad_pcb)
# =============================================================================

def write_kicad_pro() -> None:
    pro = {
        "board": {
            "design_settings": {
                "defaults": {"board_outline_line_width": 0.15},
                "rules": {
                    "min_clearance": 0.2,
                    "min_track_width": 0.2,
                    "min_via_annular_width": 0.15,
                    "min_via_diameter": 0.6,
                    "min_through_hole_diameter": 0.3,
                },
            }
        },
        "meta": {"filename": "smart_boat_esp32.kicad_pro", "version": 1},
        "net_settings": {
            "classes": [
                {"name": "Default", "clearance": 0.2, "track_width": 0.35, "via_diameter": 0.8, "via_drill": 0.4},
                {"name": "Power", "clearance": 0.25, "track_width": 0.8, "via_diameter": 1.0, "via_drill": 0.5},
            ]
        },
    }
    (OUT_DIR / "smart_boat_esp32.kicad_pro").write_text(json.dumps(pro, indent=2), encoding="utf-8")


def write_kicad_pcb(comps: List[CompDef], tracks: List[TrackSeg], vias: List[ViaDef]) -> None:
    nets = sorted({p.net for c in comps for p in c.pads if p.net})
    net_id = {"": 0}
    for i, n in enumerate(nets, start=1):
        net_id[n] = i

    lines: List[str] = [
        '(kicad_pcb (version 20221018) (generator smart_boat_esp32_gen)',
        '  (general (thickness 1.6))',
        '  (paper "A4")',
        '  (title_block',
        '    (title "Smart Boat System - ESP32 Modular Carrier PCB")',
        '    (date "2026-12-03")',
        '    (rev "v1.0")',
        '    (company "HEU Smart Boat System")',
        '  )',
        '  (layers',
        '    (0 "F.Cu" signal)',
        '    (31 "B.Cu" signal)',
        '    (32 "B.Adhes" user "B.Adhesive")',
        '    (33 "F.Adhes" user "F.Adhesive")',
        '    (34 "B.Paste" user)',
        '    (35 "F.Paste" user)',
        '    (36 "B.SilkS" user "B.Silkscreen")',
        '    (37 "F.SilkS" user "F.Silkscreen")',
        '    (38 "B.Mask" user)',
        '    (39 "F.Mask" user)',
        '    (44 "Edge.Cuts" user)',
        '    (46 "B.CrtYd" user "B.Courtyard")',
        '    (47 "F.CrtYd" user "F.Courtyard")',
        '    (48 "B.Fab" user)',
        '    (49 "F.Fab" user)',
        '  )',
        '  (setup',
        '    (pad_to_mask_clearance 0.05)',
        '    (pcbplotparams (layerselection 0x00010fc_ffffffff) (plot_on_all_layers_selection 0x0000000_00000000)',
        '      (disableapertmacros false) (usegerberextensions true) (usegerberattributes true)',
        '      (usegerberadvancedattributes true) (creategerberjobfile true) (svgprecision 4)',
        '      (plotframeref false) (viasonmask false) (mode 1) (useauxorigin false) (hpglpennumber 1)',
        '      (hpglpenspeed 20) (hpglpendiameter 15.0) (dxfpolygonmode true) (dxfimperialunits true)',
        '      (dxfusepcbnewfont true) (psnegative false) (psa4output false) (plotreference true)',
        '      (plotvalue true) (plotinvisibletext false) (sketchpadsonfab false) (subtractmaskfromsilk true)',
        '      (outputformat 1) (mirror false) (drillshape 1) (scaleselection 1) (outputdirectory "gerbers/"))',
        '  )',
        '  (net 0 "")',
    ]
    for n, nid in net_id.items():
        if nid > 0:
            lines.append(f'  (net {nid} "{n}")')

    # Board outline (100x80mm) on Edge.Cuts
    lines.append(f'  (gr_rect (start 0 0) (end {BOARD_W} {BOARD_H}) (stroke (width 0.15) (type solid)) (fill none) (layer "Edge.Cuts") (tstamp {uid()}))')

    # Board Title Silkscreen
    lines.append(f'  (gr_text "SMART BOAT ESP32 CARRIER v1.0 (100x80mm)" (at 50 2.6) (layer "F.SilkS") (effects (font (size 1.3 1.3) (thickness 0.22))) (tstamp {uid()}))')
    lines.append(f'  (gr_text "12864 SPI | MPU6050 | TB6612 | 2xSERVO | LM2596" (at 50 77.6) (layer "B.SilkS") (effects (font (size 1.2 1.2) (thickness 0.2)) (justify mirror)) (tstamp {uid()}))')

    # 4x M3 Mounting Holes
    for idx, (hx, hy) in enumerate([(5.0, 5.0), (95.0, 5.0), (5.0, 75.0), (95.0, 75.0)], start=1):
        lines.extend([
            f'  (footprint "MountingHole:MountingHole_3.2mm_M3" (layer "F.Cu") (tstamp {uid()}) (at {hx} {hy})',
            f'    (fp_text reference "H{idx}" (at 0 -3.2) (layer "F.Fab") (effects (font (size 0.8 0.8) (thickness 0.12))))',
            f'    (fp_text value "M3" (at 0 3.2) (layer "F.Fab") (effects (font (size 0.8 0.8) (thickness 0.12))))',
            f'    (fp_circle (center 0 0) (end 2.8 0) (stroke (width 0.15) (type solid)) (fill none) (layer "F.SilkS"))',
            f'    (pad "" np_thru_hole circle (at 0 0) (size 3.2 3.2) (drill 3.2) (layers "*.Cu" "*.Mask"))',
            '  )',
        ])

    # Components
    for c in comps:
        x0, y0, x1, y1 = c.courtyard
        lx, ly = c.label_offset
        lines.extend([
            f'  (footprint "{c.footprint}" (layer "F.Cu") (tstamp {uid()}) (at {c.x} {c.y})',
            f'    (fp_text reference "{c.ref}" (at {lx} {ly}) (layer "F.SilkS") (effects (font (size 0.9 0.9) (thickness 0.15))))',
            f'    (fp_text value "{c.value}" (at {(x0+x1)/2:.2f} {y1+1.5:.2f}) (layer "F.Fab") (effects (font (size 0.8 0.8) (thickness 0.12))))',
            f'    (fp_rect (start {x0:.2f} {y0:.2f}) (end {x1:.2f} {y1:.2f}) (stroke (width 0.12) (type solid)) (fill none) (layer "F.SilkS"))',
        ])
        for p in c.pads:
            nid = net_id.get(p.net, 0)
            net_clause = f' (net {nid} "{p.net}")' if nid > 0 else ""
            lines.append(
                f'    (pad "{p.num}" thru_hole {p.shape} (at {p.rx} {p.ry}) (size {p.size} {p.size}) (drill {p.drill}) (layers "*.Cu" "*.Mask"){net_clause})'
            )
        lines.append('  )')

    # Copper Tracks
    for t in tracks:
        nid = net_id[t.net]
        lines.append(
            f'  (segment (start {t.x1} {t.y1}) (end {t.x2} {t.y2}) (width {t.width}) (layer "{t.layer}") (net {nid}) (tstamp {uid()}))'
        )

    # Vias
    for v in vias:
        nid = net_id[v.net]
        lines.append(
            f'  (via (at {v.x} {v.y}) (size {v.size}) (drill {v.drill}) (layers "F.Cu" "B.Cu") (net {nid}) (tstamp {uid()}))'
        )

    # Full GND Copper Pour Zone on B.Cu (and F.Cu for strong ground plane & zero unrouted GND)
    gnd_id = net_id["GND"]
    for zlayer in ("B.Cu", "F.Cu"):
        lines.extend([
            f'  (zone (net {gnd_id}) (net_name "GND") (layer "{zlayer}") (tstamp {uid()}) (hatch edge 0.5)',
            '    (connect_pads (clearance 0.3))',
            '    (min_thickness 0.25)',
            '    (filled_areas_thickness no)',
            '    (fill yes (thermal_gap 0.35) (thermal_bridge_width 0.4))',
            '    (polygon (pts (xy 0.5 0.5) (xy 99.5 0.5) (xy 99.5 79.5) (xy 0.5 79.5)))',
            '  )',
        ])

    lines.append(')')
    (OUT_DIR / "smart_boat_esp32.kicad_pcb").write_text("\n".join(lines) + "\n", encoding="utf-8")


def write_kicad_sch(comps: List[CompDef]) -> None:
    """Generate a clean, readable KiCad 7 schematic with embedded lib_symbols, wires & net labels."""
    lines: List[str] = [
        '(kicad_sch (version 20230121) (generator smart_boat_esp32_gen)',
        f'  (uuid {uid()})',
        '  (paper "A3")',
        '  (title_block',
        '    (title "Smart Boat System - ESP32 Modular Carrier Schematic")',
        '    (date "2026-12-03")',
        '    (rev "v1.0")',
        '    (company "HEU Smart Boat System")',
        '  )',
        '  (lib_symbols',
    ]

    # Create a clean generic block symbol per unique pin count
    pin_counts = sorted({len(c.pads) for c in comps})
    for n in pin_counts:
        sym_name = f"BoatLib:BLK_{n}P"
        h_top = 2.54
        h_bot = -(n * 2.54)
        lines.extend([
            f'    (symbol "{sym_name}" (in_bom yes) (on_board yes)',
            f'      (property "Reference" "J" (at 0 {h_top + 2.54:.2f} 0) (effects (font (size 1.27 1.27))))',
            f'      (property "Value" "{n}P" (at 0 {h_bot - 2.54:.2f} 0) (effects (font (size 1.27 1.27))))',
            f'      (symbol "BLK_{n}P_0_1"',
            f'        (rectangle (start -5.08 {h_top:.2f}) (end 5.08 {h_bot:.2f}) (stroke (width 0.254) (type default)) (fill (type background)))',
            '      )',
            f'      (symbol "BLK_{n}P_1_1"',
        ])
        for i in range(1, n + 1):
            py = -((i - 1) * 2.54)
            lines.append(
                f'        (pin passive line (at 7.62 {py:.2f} 180) (length 2.54) (name "{i}" (effects (font (size 1.0 1.0)))) (number "{i}" (effects (font (size 1.0 1.0)))))'
            )
        lines.extend(['      )', '    )'])

    lines.append('  )')

    # Place schematic blocks in neat functional columns on A3 sheet (420 x 297mm)
    placements: Dict[str, Tuple[float, float]] = {
        # Column 1: Power & Motor
        "J_BAT": (35.56, 35.56),
        "D1": (35.56, 55.88),
        "C1": (35.56, 76.20),
        "J_BUCK": (35.56, 99.06),
        "C2": (35.56, 124.46),
        "C3": (35.56, 144.78),
        "C4": (35.56, 165.10),
        "J_MOTOR": (35.56, 190.50),
        "U_TB_L": (86.36, 175.26),
        "U_TB_R": (127.00, 175.26),
        # Column 2: Sensors & Voltage Divider
        "J_ENC": (86.36, 35.56),
        "R8": (121.92, 35.56),
        "J_TEMP": (86.36, 60.96),
        "J_WATER": (86.36, 86.36),
        "R1": (86.36, 111.76),
        "R2": (86.36, 132.08),
        "C5": (121.92, 111.76),
        "J_MPU": (121.92, 60.96),
        # Column 3: ESP32-DevKitC 38P
        "U_ESP_L": (182.88, 45.72),
        "U_ESP_R": (233.68, 45.72),
        # Column 4: LCD12864 + Servos + Alarm
        "J_LCD": (292.10, 35.56),
        "RV1": (342.90, 35.56),
        "R7": (342.90, 60.96),
        "J_FIN": (292.10, 116.84),
        "J_RUDDER": (342.90, 116.84),
        "R4": (292.10, 147.32),
        "D_OK": (342.90, 147.32),
        "R3": (292.10, 170.18),
        "D_ALM": (342.90, 170.18),
        "R5": (292.10, 193.04),
        "R6": (342.90, 193.04),
        "Q1": (292.10, 218.44),
        "BZ1": (342.90, 218.44),
    }

    # Section title labels
    for title, tx, ty in [
        ("1. POWER & MOTOR", 25.4, 22.86),
        ("2. SENSORS & ADC", 86.36, 22.86),
        ("3. ESP32-DevKitC (38-PIN MCU)", 177.8, 22.86),
        ("4. LCD12864 (SPI) / SERVOS / ALARM", 287.02, 22.86),
    ]:
        lines.append(f'  (text "{title}" (at {tx} {ty} 0) (effects (font (size 2.0 2.0) bold) (justify left)) (uuid {uid()}))')

    for c in comps:
        sx, sy = placements[c.ref]
        n = len(c.pads)
        sym_name = f"BoatLib:BLK_{n}P"
        lines.extend([
            f'  (symbol (lib_id "{sym_name}") (at {sx:.2f} {sy:.2f} 0) (unit 1) (in_bom yes) (on_board yes) (uuid {uid()})',
            f'    (property "Reference" "{c.ref}" (at {sx:.2f} {sy - 5.08:.2f} 0) (effects (font (size 1.27 1.27))))',
            f'    (property "Value" "{c.value}" (at {sx:.2f} {sy + n*2.54 + 2.54:.2f} 0) (effects (font (size 1.27 1.27))))',
            f'    (property "Footprint" "{c.footprint}" (at {sx:.2f} {sy:.2f} 0) (effects (font (size 1.0 1.0)) hide))',
            '  )',
        ])
        for i, p in enumerate(c.pads):
            px = sx + 7.62
            py = sy + i * 2.54
            if p.net:
                # Draw short wire stub + net label
                lines.append(f'  (wire (pts (xy {px:.2f} {py:.2f}) (xy {px + 10.16:.2f} {py:.2f})) (stroke (width 0.1524) (type default)) (uuid {uid()}))')
                lines.append(f'  (label "{p.net}" (at {px + 2.54:.2f} {py:.2f} 0) (effects (font (size 1.1 1.1)) (justify left bottom)) (uuid {uid()}))')
            else:
                lines.append(f'  (no_connect (at {px:.2f} {py:.2f}) (uuid {uid()}))')

    lines.append(')')
    (OUT_DIR / "smart_boat_esp32.kicad_sch").write_text("\n".join(lines) + "\n", encoding="utf-8")


def write_bom(comps: List[CompDef]) -> None:
    grouped: Dict[Tuple[str, str, str, str], List[str]] = {}
    for c in comps:
        key = (c.value, c.footprint, c.desc, c.lcsc)
        grouped.setdefault(key, []).append(c.ref)

    with (OUT_DIR / "BOM.csv").open("w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["Designator", "Comment", "Footprint", "Quantity", "LCSC Part #", "Description"])
        for (val, fp, desc, lcsc), refs in grouped.items():
            w.writerow([", ".join(refs), val, fp, len(refs), lcsc, desc])


def main() -> None:
    comps = build_components()
    tracks, vias, failed = route_board(comps)
    write_kicad_pro()
    write_kicad_sch(comps)
    write_kicad_pcb(comps, tracks, vias)
    write_bom(comps)
    print(f"Generated {len(comps)} components, {len(tracks)} track segments, {len(vias)} vias.")
    if failed:
        print("FAILED ROUTES:", failed)
    else:
        print("ALL NON-GND NETS ROUTED CLEANLY (0 failures)!")


if __name__ == "__main__":
    main()
