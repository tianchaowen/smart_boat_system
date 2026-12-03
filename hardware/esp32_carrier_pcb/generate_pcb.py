#!/usr/bin/env python3
"""
ESP32 Smart Boat Modular Carrier PCB Generator (KiCad 7.0) — Rev v1.2 (30-Pin Edition)
Tailored 100% to user's Excel BOM (ESP32 30Pin + DS18B20 + EC11 A/B + Water Pot + Power Switch):
  1. ESP32 DevKit V1 30-Pin (2x15, 25.4mm spacing) with top Wi-Fi antenna keepout
  2. DS18B20 1-Wire temperature sensor on bidirectional GPIO15 + onboard 4.7k pull-up R12
  3. EC11 3.3V A/B quadrature encoder header J_ENC (4P: 3V3, GND, GPIO34, GPIO35)
  4. Bilge water level potentiometer / sensor header J_WATER (3P: 3V3, GPIO32, GND)
  5. Onboard power switch header SW_PWR in series with J_BAT -> D1 (1N5822 with cathode K silk)
  6. TB6612 STBY safe pull-down R9 (10k) + GPIO4 via JP_STBY; split 5V rails via JP_5V
  7. Matches Excel BOM: R3/R4 = 330R, Q1 = S9013, RV1 = 10k contrast pot, 12864 SPI
"""

from __future__ import annotations

import csv
import heapq
import json
import math
import uuid
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Set, Tuple

OUT_DIR = Path(__file__).resolve().parent
BOARD_W = 100.0
BOARD_H = 80.0


def uid() -> str:
    return str(uuid.uuid4())


@dataclass
class PadDef:
    num: str
    rx: float
    ry: float
    net: str
    drill: float = 1.0
    size: float = 1.7
    shape: str = "circle"


@dataclass
class CompDef:
    ref: str
    value: str
    footprint: str
    x: float
    y: float
    pads: List[PadDef]
    courtyard: Tuple[float, float, float, float]
    silk_label: str = ""
    label_offset: Tuple[float, float] = (0.0, -2.6)
    desc: str = ""
    lcsc: str = ""
    extra_silk: Tuple[str, ...] = ()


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
    extra_silk: Tuple[str, ...] = (),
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
    fp = (
        f"Connector_PinHeader_2.54mm:PinHeader_1x{n:02d}_P2.54mm_Vertical"
        if pitch == 2.54
        else f"TerminalBlock:TerminalBlock_bornier-2_P{pitch:.2f}mm"
    )
    return CompDef(ref, value, fp, x, y, pads, cy, silk_label or ref, label_offset, desc, lcsc, extra_silk)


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
    extra_silk: Tuple[str, ...] = (),
) -> CompDef:
    if vertical:
        pads = [PadDef("1", 0.0, 0.0, net1, drill, size, "circle"), PadDef("2", 0.0, span, net2, drill, size, "circle")]
        cy = (-1.6, -1.4, 1.6, span + 1.4)
        lo = (-2.6, span / 2)
    else:
        pads = [PadDef("1", 0.0, 0.0, net1, drill, size, "circle"), PadDef("2", span, 0.0, net2, drill, size, "circle")]
        cy = (-1.4, -1.6, span + 1.4, 1.6)
        lo = (span / 2, -2.4)
    return CompDef(ref, value, fp, x, y, pads, cy, f"{ref} {value}", lo, desc, lcsc, extra_silk)


def make_radial_cap(
    ref: str,
    value: str,
    x: float,
    y: float,
    net_pos: str,
    net_neg: str,
    pitch: float = 3.5,
    radius: float = 4.0,
    desc: str = "",
    lcsc: str = "",
) -> CompDef:
    pads = [
        PadDef("1", 0.0, 0.0, net_pos, 0.9, 1.8, "rect"),
        PadDef("2", pitch, 0.0, net_neg, 0.9, 1.8, "circle"),
    ]
    cx = pitch / 2.0
    cy = (cx - radius, -radius, cx + radius, radius)
    fp = f"Capacitor_THT:CP_Radial_D{int(radius * 2)}.0mm_P{pitch:.2f}mm"
    plus_silk = ('    (fp_text user "+" (at -1.6 -1.6) (layer "F.SilkS") (effects (font (size 1.0 1.0) (thickness 0.18))))',)
    return CompDef(ref, value, fp, x, y, pads, cy, f"{ref} {value}", (cx, -radius - 1.5), desc, lcsc, plus_silk)


def make_ceramic_cap(
    ref: str,
    value: str,
    x: float,
    y: float,
    net1: str,
    net2: str,
    pitch: float = 2.54,
    desc: str = "100nF 50V 独石/瓷片电容",
    lcsc: str = "C22296",
) -> CompDef:
    pads = [
        PadDef("1", 0.0, 0.0, net1, 0.8, 1.6, "circle"),
        PadDef("2", pitch, 0.0, net2, 0.8, 1.6, "circle"),
    ]
    cy = (-1.3, -1.5, pitch + 1.3, 1.5)
    return CompDef(ref, value, "Capacitor_THT:C_Disc_D5.0mm_W2.5mm_P2.50mm", x, y, pads, cy, ref, (pitch / 2, -2.2), desc, lcsc)


def build_components() -> List[CompDef]:
    comps: List[CompDef] = []

    # 1. LCD12864 (ST7920 20-Pin SPI Serial Mode: PSB=GND) along Top Edge
    lcd_nets = [
        "GND",         # 1 VSS
        "+5V_BUCK",    # 2 VDD
        "LCD_V0",      # 3 V0 (contrast wiper)
        "LCD_CS",      # 4 RS / CS (GPIO5)
        "LCD_SID",     # 5 RW / SID (GPIO23)
        "LCD_SCLK",    # 6 E / SCLK (GPIO16)
        "", "", "", "", "", "", "", "",  # 7..14 DB0..DB7 (NC in SPI mode)
        "GND",         # 15 PSB = LOW -> SPI Serial Mode
        "",            # 16 NC
        "LCD_RST",     # 17 RST (GPIO17)
        "LCD_VOUT",    # 18 VOUT
        "LCD_BLA",     # 19 BLA (+5V_BUCK via R7)
        "GND",         # 20 BLK
    ]
    comps.append(make_header(
        "J_LCD", "LCD12864_20P", 18.0, 6.8, lcd_nets, vertical=False,
        silk_label="J_LCD12864 (ST7920 SPI: PSB=GND)", label_offset=(24.0, 2.7),
        desc="20Pin 2.54mm 排母（ST7920 12864 液晶屏，PSB=GND 串口模式）", lcsc="C124383"
    ))
    comps.append(make_header(
        "RV1", "10k_POT", 73.0, 6.8, ["LCD_VOUT", "LCD_V0", "GND"], vertical=False,
        silk_label="RV1 10k", label_offset=(2.5, 2.7),
        desc="10kΩ 可调电位器（12864 对比度调节）", lcsc="C118956"
    ))
    comps.append(make_axial(
        "R7", "10R/0R", 83.0, 6.8, "+5V_BUCK", "LCD_BLA", span=7.62, vertical=False,
        desc="10Ω 电阻（若 12864 背面已带背光电阻则直接短接）", lcsc="C56202"
    ))

    # 2. DOIT ESP32 DevKit V1 30-Pin Socket (2x15, 25.4mm spacing) in Center
    #    Pin 1 at top (Y=26.0, near Antenna keepout Y=13..24), Pin 15 at bottom (Y=61.56, USB side)
    esp30_left_nets = [
        "",            # 1  EN
        "",            # 2  VP (GPIO36)
        "",            # 3  VN (GPIO39)
        "ENC_A",       # 4  GPIO34 (EC11 A相，3.3V)
        "ENC_B",       # 5  GPIO35 (EC11 B相，3.3V)
        "WATER_ADC",   # 6  GPIO32 (水位模拟电位器)
        "VOLT_ADC",    # 7  GPIO33 (电池电压分压 5.545x)
        "MOTOR_PWM",   # 8  GPIO25
        "MOTOR_IN1",   # 9  GPIO26
        "MOTOR_IN2",   # 10 GPIO27
        "LED_OK",      # 11 GPIO14
        "BUZZER_CTRL", # 12 GPIO12 (10k下拉 R6 保启动安全)
        "LED_ALARM",   # 13 GPIO13
        "GND",         # 14 GND
        "+5V_ESP",     # 15 VIN (经 JP_5V 隔离)
    ]
    esp30_right_nets = [
        "LCD_SID",     # 1  GPIO23
        "I2C_SCL",     # 2  GPIO22
        "",            # 3  TX0
        "",            # 4  RX0
        "I2C_SDA",     # 5  GPIO21
        "FIN_PWM",     # 6  GPIO19
        "SERVO_PWM",   # 7  GPIO18
        "LCD_CS",      # 8  GPIO5
        "LCD_RST",     # 9  GPIO17
        "LCD_SCLK",    # 10 GPIO16
        "STBY_GPIO",   # 11 GPIO4 -> JP_STBY -> MOTOR_STBY
        "",            # 12 GPIO2
        "TEMP_DQ",     # 13 GPIO15 (DS18B20 双向单总线 + 4.7k上拉)
        "GND",         # 14 GND
        "+3V3",        # 15 3V3
    ]
    comps.append(make_header(
        "U_ESP_L", "ESP32_30P_L", 39.0, 26.0, esp30_left_nets, vertical=True,
        silk_label="ESP32 30P (EN..VIN)", label_offset=(12.7, -2.5),
        desc="15Pin 2.54mm 排母（30Pin ESP32 左侧，用30P排母剪半）", lcsc="C2337"
    ))
    comps.append(make_header(
        "U_ESP_R", "ESP32_30P_R", 64.4, 26.0, esp30_right_nets, vertical=True,
        silk_label="USB SIDE", label_offset=(-12.7, 38.5),
        desc="15Pin 2.54mm 排母（30Pin ESP32 右侧，间距 25.4mm）", lcsc="C2337"
    ))

    # 3. Left-Top: EC11 A/B Encoder (4P, 3.3V) + Bilge Water Potentiometer (3P) + Voltage Divider
    comps.append(make_header(
        "J_ENC", "EC11_AB_4P", 6.5, 16.0, ["+3V3", "GND", "ENC_A", "ENC_B"], vertical=False,
        silk_label="J_EC11(G34/35)", label_offset=(3.8, -2.5),
        desc="4Pin 排针（EC11 编码器 3.3V A/B 相：3V3/GND/A/B）", lcsc="C124378"
    ))
    comps.append(make_header(
        "J_WATER", "POT_WATER_3P", 6.5, 23.0, ["+3V3", "WATER_ADC", "GND"], vertical=False,
        silk_label="J_WATER_POT(G32)", label_offset=(3.0, -2.5),
        desc="3Pin 2.54mm 焊位（直接焊10k电位器模拟水位，或外接水位传感器）", lcsc="C118956"
    ))
    comps.append(make_axial(
        "R1", "10k", 20.0, 16.0, "VBAT_PROT", "VOLT_ADC", span=7.62, vertical=False,
        desc="10kΩ 1/4W 电阻（电池电压分压上臂，倍率 5.545）", lcsc="C56212"
    ))
    comps.append(make_axial(
        "R2", "2.2k", 20.0, 23.0, "VOLT_ADC", "GND", span=7.62, vertical=False,
        desc="2.2kΩ 1/4W 电阻（电池电压分压下臂，倍率 5.545）", lcsc="C56207"
    ))
    comps.append(make_ceramic_cap(
        "C5", "100nF", 30.5, 23.0, "VOLT_ADC", "GND", pitch=2.54,
        desc="100nF 瓷片电容（ADC 电压采样滤波，可用 10uF 替代）"
    ))

    # 4. Mid-Left: TB6612FNG Socket (2x8, 15.24mm spacing) + Safe STBY Pull-Down R9 + JP_STBY
    tb_left_nets = ["VBAT_PROT", "+3V3", "GND", "MOT_A+", "MOT_A-", "", "", "GND"]
    tb_right_nets = ["MOTOR_PWM", "MOTOR_IN2", "MOTOR_IN1", "MOTOR_STBY", "GND", "GND", "GND", "GND"]
    comps.append(make_header(
        "U_TB_L", "TB6612_L", 10.5, 34.5, tb_left_nets, vertical=True,
        silk_label="TB6612FNG", label_offset=(7.62, -2.6),
        desc="8Pin 2.54mm 排母（TB6612FNG 左侧：VM/VCC/AO1/AO2）", lcsc="C124379"
    ))
    comps.append(make_header(
        "U_TB_R", "TB6612_R", 25.74, 34.5, tb_right_nets, vertical=True,
        silk_label="STBY=G4", label_offset=(0.0, 20.5),
        desc="8Pin 2.54mm 排母（TB6612FNG 右侧，间距 15.24mm）", lcsc="C124379"
    ))
    comps.append(make_axial(
        "R9", "10k", 28.5, 31.0, "MOTOR_STBY", "GND", span=7.62, vertical=False,
        desc="10kΩ 1/4W 电阻（TB6612 STBY 默认下拉，上电强制失能防自转）", lcsc="C56212"
    ))
    comps.append(make_header(
        "JP_STBY", "STBY_EN", 31.0, 56.0, ["STBY_GPIO", "MOTOR_STBY"], vertical=False,
        silk_label="JP_STBY", label_offset=(1.27, -2.4),
        desc="2Pin 跳帽（插上=GPIO4使能电机；拔掉=硬切断电机）", lcsc="C124375"
    ))

    # 5. Bottom-Left: Motor Terminal, Battery Terminal, Power Switch SW_PWR, D1 (Cathode K), C1, JP_5V
    comps.append(make_header(
        "J_MOTOR", "MOTOR_2P", 8.5, 65.0, ["MOT_A+", "MOT_A-"], vertical=False, pitch=5.08,
        drill=1.3, size=2.4, silk_label="J_MOTOR", label_offset=(2.54, -3.2),
        desc="2Pin 5.08mm 接线端子（直流推进电机 M+/M-）", lcsc="C8465",
        extra_silk=(
            '    (fp_text user "M+" (at 0 -2.1) (layer "F.SilkS") (effects (font (size 0.8 0.8) (thickness 0.15))))',
            '    (fp_text user "M-" (at 5.08 -2.1) (layer "F.SilkS") (effects (font (size 0.8 0.8) (thickness 0.15))))',
        ),
    ))
    comps.append(make_header(
        "J_BAT", "VBAT_IN", 20.5, 65.0, ["VBAT_RAW", "GND"], vertical=False, pitch=5.08,
        drill=1.3, size=2.4, silk_label="BAT 7.4-12V", label_offset=(2.54, -3.2),
        desc="2Pin 5.08mm 接线端子（2S/3S 锂电池输入 +/-）", lcsc="C8465",
        extra_silk=(
            '    (fp_text user "+" (at 0 -2.1) (layer "F.SilkS") (effects (font (size 1.0 1.0) (thickness 0.18))))',
            '    (fp_text user "-" (at 5.08 -2.1) (layer "F.SilkS") (effects (font (size 1.0 1.0) (thickness 0.18))))',
        ),
    ))
    comps.append(make_header(
        "SW_PWR", "PWR_SW_2P", 32.5, 65.0, ["VBAT_RAW", "VBAT"], vertical=False, pitch=2.54,
        drill=1.1, size=2.0, silk_label="SW_PWR", label_offset=(1.27, -2.5),
        desc="2Pin 电源总开关接口（串联在电池正极入口）", lcsc="C124375"
    ))
    d1_cathode_silk = (
        '    (fp_line (start 7.8 -1.5) (end 7.8 1.5) (stroke (width 0.45) (type solid)) (layer "F.SilkS"))',
        '    (fp_line (start 8.3 -1.5) (end 8.3 1.5) (stroke (width 0.45) (type solid)) (layer "F.SilkS"))',
        '    (fp_text user "A" (at -1.8 0) (layer "F.SilkS") (effects (font (size 0.9 0.9) (thickness 0.16))))',
        '    (fp_text user "K" (at 11.9 0) (layer "F.SilkS") (effects (font (size 0.9 0.9) (thickness 0.16))))',
    )
    comps.append(make_axial(
        "D1", "1N5822", 12.0, 73.5, "VBAT", "VBAT_PROT", span=10.16, vertical=False,
        drill=1.2, size=2.2, fp="Diode_THT:D_DO-201AD_P10.16mm_Horizontal",
        desc="1N5822 3A 肖特基防反接二极管（银环朝 K/2脚；无此料可短接）", lcsc="C8670",
        extra_silk=d1_cathode_silk,
    ))
    comps.append(make_radial_cap(
        "C1", "470uF/25V", 30.0, 72.5, "VBAT_PROT", "GND", pitch=3.5, radius=4.0,
        desc="470uF 25V 电解电容（动力母线滤波；应急可用 22uF）", lcsc="C72506"
    ))

    # 6. Bottom-Center: JP_5V (USB isolation) + LM2596 Header + Caps + DS18B20 (GPIO15 + 4.7k pull-up)
    comps.append(make_header(
        "JP_5V", "5V_SEL", 41.0, 73.0, ["+5V_BUCK", "+5V_ESP"], vertical=False,
        silk_label="JP_5V(USB:OFF)", label_offset=(1.27, -2.5),
        desc="2Pin 跳帽（插USB调试请拔掉防倒灌；电池独立运行时插上）", lcsc="C124375"
    ))
    comps.append(make_header(
        "J_BUCK", "LM2596_4P", 51.0, 73.0, ["VBAT_PROT", "GND", "+5V_BUCK", "GND"], vertical=False,
        silk_label="LM2596(IN+/G/5V/G)", label_offset=(3.8, -2.5),
        desc="4Pin 排针（外接稳压/LM2596 5V 降压模块）", lcsc="C124378"
    ))
    comps.append(make_radial_cap(
        "C2", "470uF/16V", 65.0, 72.5, "+5V_BUCK", "GND", pitch=3.5, radius=4.0,
        desc="470uF 16V 电解电容（5V 舵机/LCD 滤波；应急可用 22uF）", lcsc="C72504"
    ))
    comps.append(make_ceramic_cap(
        "C3", "100nF", 72.5, 73.0, "+5V_BUCK", "GND", pitch=2.54,
        desc="100nF 瓷片电容（5V 退耦）"
    ))
    comps.append(make_ceramic_cap(
        "C4", "100nF", 69.5, 63.5, "+3V3", "GND", pitch=2.54,
        desc="100nF 瓷片电容（3.3V 退耦）"
    ))

    # DS18B20 1-Wire Temperature Header (GPIO15 bidirectional) + 4.7k Pull-Up R12
    comps.append(make_header(
        "J_TEMP", "DS18B20_3P", 79.0, 73.0, ["+3V3", "TEMP_DQ", "GND"], vertical=False,
        silk_label="DS18B20(G15)", label_offset=(2.5, -2.5),
        desc="3Pin 排针（DS18B20 数字温度模块，双向 GPIO15）", lcsc="C124377"
    ))
    comps.append(make_axial(
        "R12", "4.7k", 79.0, 66.5, "+3V3", "TEMP_DQ", span=7.62, vertical=False,
        desc="4.7kΩ 1/4W 电阻（DS18B20 单总线上拉电阻）", lcsc="C56209"
    ))

    # 7. Right-Top: MPU6050 (GY-521) 8-Pin Header
    mpu_nets = ["+3V3", "GND", "I2C_SCL", "I2C_SDA", "", "", "GND", ""]
    comps.append(make_header(
        "J_MPU", "MPU6050_8P", 92.5, 16.0, mpu_nets, vertical=True,
        silk_label="MPU6050", label_offset=(-2.5, -2.6),
        desc="8Pin 2.54mm 排母（GY-521 MPU6050，AD0=GND 地址 0x68）", lcsc="C124379"
    ))

    # 8. Right-Mid: Dual Servo 3-Pin Headers (+5V_BUCK powered, G-5V-S)
    comps.append(make_header(
        "J_FIN", "FIN_MG90S", 74.0, 21.0, ["GND", "+5V_BUCK", "FIN_PWM"], vertical=False,
        silk_label="J_FIN(G19)", label_offset=(2.5, -2.4),
        desc="3Pin 排针（主动减摇鳍舵机 MG90S，G-5V-S 顺序）", lcsc="C124377"
    ))
    comps.append(make_header(
        "J_RUDDER", "RUD_SG90", 74.0, 28.0, ["GND", "+5V_BUCK", "SERVO_PWM"], vertical=False,
        silk_label="J_RUD(G18)", label_offset=(2.5, -2.4),
        desc="3Pin 排针（船艉转向舵机 SG90，G-5V-S 顺序）", lcsc="C124377"
    ))

    # 9. Right-Lower: Alarm Circuit (330R LEDs + S9013 NPN + GPIO12 10k Pull-down + 5V Buzzer)
    comps.append(make_axial(
        "R4", "330R", 71.5, 35.0, "LED_OK", "LED_OK_A", span=7.62, vertical=False,
        desc="330Ω 1/4W 电阻（运行绿灯限流，匹配清单 330Ω×2）", lcsc="C56204"
    ))
    comps.append(make_axial(
        "R3", "330R", 71.5, 41.0, "LED_ALARM", "LED_ALM_A", span=7.62, vertical=False,
        desc="330Ω 1/4W 电阻（报警红灯限流，匹配清单 330Ω×2）", lcsc="C56204"
    ))
    comps.append(CompDef(
        "D_OK", "LED_GREEN", "LED_THT:LED_D5.0mm", 84.5, 35.0,
        [PadDef("1", 0.0, 0.0, "LED_OK_A", 0.9, 1.7, "rect"), PadDef("2", 2.54, 0.0, "GND", 0.9, 1.7, "circle")],
        (-1.8, -2.6, 4.3, 2.6), "D_OK(G)", (1.27, -3.2), "5mm 绿色 LED（正常指示灯）", "C2286"
    ))
    comps.append(CompDef(
        "D_ALM", "LED_RED", "LED_THT:LED_D5.0mm", 84.5, 41.0,
        [PadDef("1", 0.0, 0.0, "LED_ALM_A", 0.9, 1.7, "rect"), PadDef("2", 2.54, 0.0, "GND", 0.9, 1.7, "circle")],
        (-1.8, -2.6, 4.3, 2.6), "D_ALM(R)", (1.27, -3.2), "5mm 红色 LED（故障报警灯）", "C2288"
    ))
    comps.append(make_axial(
        "R5", "1k", 71.5, 47.0, "BUZZER_CTRL", "Q1_B", span=7.62, vertical=False,
        desc="1kΩ 1/4W 电阻（S9013 基极限流）", lcsc="C56205"
    ))
    comps.append(make_axial(
        "R6", "10k", 71.5, 53.0, "BUZZER_CTRL", "GND", span=7.62, vertical=False,
        desc="10kΩ 1/4W 电阻（GPIO12 启动下拉，防 ESP32 启动异常）", lcsc="C56212"
    ))
    comps.append(CompDef(
        "Q1", "S9013", "Package_TO_SOT_THT:TO-92_Inline", 84.5, 48.0,
        [
            PadDef("1", 0.0, 0.0, "GND", 0.8, 1.5, "rect"),
            PadDef("2", 2.54, 0.0, "Q1_B", 0.8, 1.5, "circle"),
            PadDef("3", 5.08, 0.0, "BZ_NEG", 0.8, 1.5, "circle"),
        ],
        (-1.5, -2.0, 6.6, 2.0), "Q1 S9013", (2.54, -2.8), "S9013 TO-92 NPN 三极管（匹配清单，E-B-C 驱动蜂鸣器）", "C2146"
    ))
    comps.append(CompDef(
        "BZ1", "BUZZER_5V", "Buzzer_Beeper:Buzzer_12x9.5RM7.6", 83.0, 58.0,
        [
            PadDef("1", 0.0, 0.0, "+5V_BUCK", 0.9, 1.8, "rect"),
            PadDef("2", 7.62, 0.0, "BZ_NEG", 0.9, 1.8, "circle"),
        ],
        (-2.5, -5.8, 10.1, 5.8), "BZ1 5V", (3.8, -6.5), "12mm 5V 两脚有源蜂鸣器（脚距 7.62mm）", "C94599"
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
    step = 0.5
    gw = int(BOARD_W / step) + 1
    gh = int(BOARD_H / step) + 1

    def to_g(x: float, y: float) -> Tuple[int, int]:
        return (int(round(x / step)), int(round(y / step)))

    def to_mm(gx: int, gy: int) -> Tuple[float, float]:
        return (round(gx * step, 3), round(gy * step, 3))

    net_pads: Dict[str, List[Tuple[float, float]]] = {}
    all_pads: List[Tuple[float, float, float, str]] = []
    for c in comps:
        for p in c.pads:
            px, py = round(c.x + p.rx, 3), round(c.y + p.ry, 3)
            all_pads.append((px, py, p.size / 2.0, p.net))
            if p.net:
                net_pads.setdefault(p.net, []).append((px, py))

    mholes = [(5.0, 5.0), (95.0, 5.0), (5.0, 75.0), (95.0, 75.0)]
    occ: List[Dict[Tuple[int, int], str]] = [{}, {}]
    via_occ: Dict[Tuple[int, int], str] = {}

    pad_owner: Dict[Tuple[int, int], Set[str]] = {}
    for px, py, rad, net in all_pads:
        clear = rad + 0.72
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

    # Top Wi-Fi antenna keepout zone right above 30-Pin ESP32 Pin 1 (X=41..62.5, Y=12.5..24.0)
    for gx in range(int(41.0 / step), int(62.5 / step) + 1):
        for gy in range(int(12.5 / step), int(24.0 / step) + 1):
            hole_blocked.add((gx, gy))

    power_nets = {"VBAT_RAW", "VBAT", "VBAT_PROT", "+5V_BUCK", "+5V_ESP", "+3V3", "MOT_A+", "MOT_A-"}
    route_order = [n for n in ["VBAT_RAW", "VBAT", "VBAT_PROT", "MOT_A+", "MOT_A-", "+5V_BUCK", "+5V_ESP", "+3V3"] if n in net_pads]
    signal_nets = [n for n in sorted(net_pads.keys()) if n not in power_nets and n != "GND"]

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
        while pq and expansions < 60000:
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

            for dx, dy in dirs:
                nx, ny = cx + dx, cy + dy
                if (nx, ny) != goal and is_blocked(nx, ny, cl, net, width):
                    continue
                step_cost = 1.0
                if cl == 0 and dy != 0:
                    step_cost = 1.15
                elif cl == 1 and dx != 0:
                    step_cost = 1.15
                if occ[cl].get((nx, ny)) == net:
                    step_cost = 0.2
                ng = g + step_cost
                st = (nx, ny, cl)
                if ng < best.get(st, 1e18):
                    best[st] = ng
                    parent[st] = (cx, cy, cl)
                    h = abs(nx - goal[0]) + abs(ny - goal[1])
                    heapq.heappush(pq, (ng + h * 1.05, ng, nx, ny, cl))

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
                layer_names = ["F.Cu", "B.Cu"]
                s_mm = to_mm(path[0][0], path[0][1])
                if math.hypot(p1[0] - s_mm[0], p1[1] - s_mm[1]) > 0.01:
                    tracks.append(TrackSeg(p1[0], p1[1], s_mm[0], s_mm[1], width, layer_names[path[0][2]], net))

                seg_start = path[0]
                prev = path[0]
                for idx in range(1, len(path)):
                    cur = path[idx]
                    occ[cur[2]][(cur[0], cur[1])] = net
                    if cur[2] != prev[2]:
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
# 3. KiCad 7 Project, Schematic, PCB & BOM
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
        '    (title "Smart Boat System - ESP32 30-Pin Carrier PCB")',
        '    (date "2026-12-03")',
        '    (rev "v1.2")',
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

    lines.append(f'  (gr_rect (start 0 0) (end {BOARD_W} {BOARD_H}) (stroke (width 0.15) (type solid)) (fill none) (layer "Edge.Cuts") (tstamp {uid()}))')
    lines.append(f'  (gr_text "SMART BOAT ESP32-30P CARRIER v1.2 (100x80mm)" (at 50 2.4) (layer "F.SilkS") (effects (font (size 1.25 1.25) (thickness 0.22))) (tstamp {uid()}))')
    lines.append(f'  (gr_text "WIFI ANTENNA KEEPOUT" (at 51.7 18.2) (layer "F.SilkS") (effects (font (size 0.9 0.9) (thickness 0.16))) (tstamp {uid()}))')
    lines.append(f'  (gr_rect (start 41.0 12.5) (end 62.5 23.8) (stroke (width 0.15) (type dash)) (fill none) (layer "F.SilkS") (tstamp {uid()}))')
    lines.append(f'  (gr_text "ESP32-30P | DS18B20 | EC11 | 12864 SPI | v1.2" (at 50 77.6) (layer "B.SilkS") (effects (font (size 1.1 1.1) (thickness 0.2)) (justify mirror)) (tstamp {uid()}))')

    for idx, (hx, hy) in enumerate([(5.0, 5.0), (95.0, 5.0), (5.0, 75.0), (95.0, 75.0)], start=1):
        lines.extend([
            f'  (footprint "MountingHole:MountingHole_3.2mm_M3" (layer "F.Cu") (tstamp {uid()}) (at {hx} {hy})',
            f'    (fp_text reference "H{idx}" (at 0 -3.2) (layer "F.Fab") (effects (font (size 0.8 0.8) (thickness 0.12))))',
            f'    (fp_text value "M3" (at 0 3.2) (layer "F.Fab") (effects (font (size 0.8 0.8) (thickness 0.12))))',
            f'    (fp_circle (center 0 0) (end 2.8 0) (stroke (width 0.15) (type solid)) (fill none) (layer "F.SilkS"))',
            f'    (pad "" np_thru_hole circle (at 0 0) (size 3.2 3.2) (drill 3.2) (layers "*.Cu" "*.Mask"))',
            '  )',
        ])

    for c in comps:
        x0, y0, x1, y1 = c.courtyard
        lx, ly = c.label_offset
        lines.extend([
            f'  (footprint "{c.footprint}" (layer "F.Cu") (tstamp {uid()}) (at {c.x} {c.y})',
            f'    (fp_text reference "{c.ref}" (at {lx} {ly}) (layer "F.SilkS") (effects (font (size 0.9 0.9) (thickness 0.15))))',
            f'    (fp_text value "{c.value}" (at {(x0+x1)/2:.2f} {y1+1.5:.2f}) (layer "F.Fab") (effects (font (size 0.8 0.8) (thickness 0.12))))',
            f'    (fp_rect (start {x0:.2f} {y0:.2f}) (end {x1:.2f} {y1:.2f}) (stroke (width 0.12) (type solid)) (fill none) (layer "F.SilkS"))',
        ])
        for s_line in c.extra_silk:
            lines.append(s_line)
        for p in c.pads:
            nid = net_id.get(p.net, 0)
            net_clause = f' (net {nid} "{p.net}")' if nid > 0 else ""
            lines.append(
                f'    (pad "{p.num}" thru_hole {p.shape} (at {p.rx} {p.ry}) (size {p.size} {p.size}) (drill {p.drill}) (layers "*.Cu" "*.Mask"){net_clause})'
            )
        lines.append('  )')

    for t in tracks:
        nid = net_id[t.net]
        lines.append(
            f'  (segment (start {t.x1} {t.y1}) (end {t.x2} {t.y2}) (width {t.width}) (layer "{t.layer}") (net {nid}) (tstamp {uid()}))'
        )

    for v in vias:
        nid = net_id[v.net]
        lines.append(
            f'  (via (at {v.x} {v.y}) (size {v.size}) (drill {v.drill}) (layers "F.Cu" "B.Cu") (net {nid}) (tstamp {uid()}))'
        )

    # Full GND copper pour on B.Cu & F.Cu + Keepout zone for Wi-Fi antenna above ESP32 Pin 1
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
    # Rule-area keepout (no copper pour / no tracks under ESP32 top Wi-Fi antenna)
    lines.extend([
        f'  (zone (net 0) (net_name "") (layers "F.Cu" "B.Cu") (tstamp {uid()}) (hatch edge 0.5)',
        '    (keepout (tracks not_allowed) (vias not_allowed) (pads allowed) (copperpour not_allowed) (footprints allowed))',
        '    (polygon (pts (xy 41.0 12.5) (xy 62.5 12.5) (xy 62.5 23.8) (xy 41.0 23.8)))',
        '  )',
    ])

    lines.append(')')
    (OUT_DIR / "smart_boat_esp32.kicad_pcb").write_text("\n".join(lines) + "\n", encoding="utf-8")


def write_kicad_sch(comps: List[CompDef]) -> None:
    lines: List[str] = [
        '(kicad_sch (version 20230121) (generator smart_boat_esp32_gen)',
        f'  (uuid {uid()})',
        '  (paper "A3")',
        '  (title_block',
        '    (title "Smart Boat System - ESP32 30-Pin Carrier Schematic")',
        '    (date "2026-12-03")',
        '    (rev "v1.2")',
        '    (company "HEU Smart Boat System")',
        '  )',
        '  (lib_symbols',
    ]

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

    placements: Dict[str, Tuple[float, float]] = {
        "J_BAT": (33.02, 35.56),
        "SW_PWR": (33.02, 53.34),
        "D1": (33.02, 71.12),
        "C1": (33.02, 88.90),
        "J_BUCK": (33.02, 109.22),
        "JP_5V": (33.02, 134.62),
        "C2": (33.02, 152.40),
        "C3": (33.02, 170.18),
        "C4": (33.02, 187.96),
        "J_MOTOR": (33.02, 208.28),
        "U_TB_L": (86.36, 175.26),
        "U_TB_R": (127.00, 175.26),
        "R9": (86.36, 223.52),
        "JP_STBY": (127.00, 223.52),
        "J_ENC": (86.36, 35.56),
        "J_WATER": (86.36, 60.96),
        "J_TEMP": (86.36, 86.36),
        "R12": (124.46, 86.36),
        "R1": (86.36, 111.76),
        "R2": (86.36, 132.08),
        "C5": (124.46, 132.08),
        "J_MPU": (124.46, 35.56),
        "U_ESP_L": (182.88, 45.72),
        "U_ESP_R": (233.68, 45.72),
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

    for title, tx, ty in [
        ("1. POWER & MOTOR (SW_PWR / JP_5V)", 22.86, 22.86),
        ("2. EC11 / WATER POT / DS18B20 / MPU", 86.36, 22.86),
        ("3. ESP32 DevKit V1 (30-PIN)", 177.8, 22.86),
        ("4. LCD12864 (SPI) / SERVOS / ALARM", 287.02, 22.86),
    ]:
        lines.append(f'  (text "{title}" (at {tx} {ty} 0) (effects (font (size 1.8 1.8) bold) (justify left)) (uuid {uid()}))')

    for c in comps:
        sx, sy = placements[c.ref]
        n = len(c.pads)
        sym_name = f"BoatLib:BLK_{n}P"
        lines.extend([
            f'  (symbol (lib_id "{sym_name}") (at {sx:.2f} {sy:.2f} 0) (unit 1) (in_bom yes) (on_board yes) (uuid {uid()})',
            f'    (property "Reference" "{c.ref}" (at {sx:.2f} {sy - 5.08:.2f} 0) (effects (font (size 1.27 1.27))))',
            f'    (property "Value" "{c.value}" (at {sx:.2f} {sy + n * 2.54 + 2.54:.2f} 0) (effects (font (size 1.27 1.27))))',
            f'    (property "Footprint" "{c.footprint}" (at {sx:.2f} {sy:.2f} 0) (effects (font (size 1.0 1.0)) hide))',
            '  )',
        ])
        for i, p in enumerate(c.pads):
            px = sx + 7.62
            py = sy + i * 2.54
            if p.net:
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
    print(f"Generated v1.2 (30-Pin): {len(comps)} components, {len(tracks)} track segments, {len(vias)} vias.")
    if failed:
        print("FAILED ROUTES:", failed)
    else:
        print("ALL NON-GND NETS ROUTED CLEANLY (0 failures)!")


if __name__ == "__main__":
    main()
