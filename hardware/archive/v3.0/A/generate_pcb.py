#!/usr/bin/env python3
"""Option A v3.0. Run with Shapely 2, then refill and validate with KiCad 9."""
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


def symbol_id(ref: str) -> str:
    return str(uuid.uuid5(uuid.NAMESPACE_URL, "urn:smart-boat:v3-tht:" + ref))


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
    vertical: bool = False,
    desc: str = "100nF 50V 直插独石/瓷片电容 (P2.54mm，按规格采购)",
    lcsc: str = "",
) -> CompDef:
    if vertical:
        pads = [
            PadDef("1", 0.0, 0.0, net1, 0.8, 1.6, "circle"),
            PadDef("2", 0.0, pitch, net2, 0.8, 1.6, "circle"),
        ]
        cy = (-1.5, -1.3, 1.5, pitch + 1.3)
        lo = (-2.3, pitch / 2)
    else:
        pads = [
            PadDef("1", 0.0, 0.0, net1, 0.8, 1.6, "circle"),
            PadDef("2", pitch, 0.0, net2, 0.8, 1.6, "circle"),
        ]
        cy = (-1.3, -1.5, pitch + 1.3, 1.5)
        lo = (pitch / 2, -2.2)
    return CompDef(ref, value, "Capacitor_THT:C_Disc_D5.0mm_W2.5mm_P2.50mm", x, y, pads, cy, ref, lo, desc, lcsc)


def make_trimpot_3362p(
    ref: str,
    value: str,
    x: float,
    y: float,
    net1: str,
    net2: str,
    net3: str,
    silk_label: str = "",
    label_offset: Tuple[float, float] = (2.54, -2.9),
    desc: str = "10kΩ 3362P 蓝白可调电位器（品字形交错三脚，中间脚偏移 2.54mm）",
    lcsc: str = "C118956",
) -> CompDef:
    # Bourns 3362P / C118956 datasheet p.3: pins 1 & 3 spaced 5.08mm, wiper pin 2 staggered 2.54mm laterally.
    pads = [
        PadDef("1", 0.0, 0.0, net1, 0.9, 1.7, "rect"),
        PadDef("2", 2.54, 2.54, net2, 0.9, 1.7, "circle"),
        PadDef("3", 5.08, 0.0, net3, 0.9, 1.7, "circle"),
    ]
    cy = (-1.0, -2.0, 6.08, 4.6)  # 7.08 x 6.60 mm body
    return CompDef(
        ref, value, "Potentiometer_THT:Potentiometer_Bourns_3362P_Vertical", x, y,
        pads, cy, silk_label or f"{ref} {value}", label_offset, desc, lcsc
    )


def make_dip14(
    ref: str,
    value: str,
    x: float,
    y: float,
    nets_1_to_14: List[str],
    silk_label: str = "",
    label_offset: Tuple[float, float] = (7.62, 3.81),
    desc: str = "",
    lcsc: str = "",
) -> CompDef:
    # Horizontal DIP-14 (notch on left): bottom row pins 1..7 (L->R at y=7.62), top row pins 8..14 (R->L at y=0).
    assert len(nets_1_to_14) == 14
    pads: List[PadDef] = []
    for i in range(7):
        pads.append(PadDef(str(i + 1), round(i * 2.54, 3), 7.62, nets_1_to_14[i], 0.85, 1.6, "rect" if i == 0 else "circle"))
    for i in range(7):
        pads.append(PadDef(str(i + 8), round((6 - i) * 2.54, 3), 0.0, nets_1_to_14[i + 7], 0.85, 1.6, "circle"))
    cy = (-1.5, -1.4, 16.74, 9.02)
    notch = (
        '    (fp_line (start -1.5 2.5) (end -0.4 2.5) (stroke (width 0.2) (type solid)) (layer "F.SilkS"))',
        '    (fp_line (start -0.4 2.5) (end -0.4 5.1) (stroke (width 0.2) (type solid)) (layer "F.SilkS"))',
        '    (fp_line (start -0.4 5.1) (end -1.5 5.1) (stroke (width 0.2) (type solid)) (layer "F.SilkS"))',
    )
    return CompDef(
        ref, value, "Package_DIP:DIP-14_W7.62mm_Socket", x, y,
        pads, cy, silk_label or f"{ref} {value}", label_offset, desc, lcsc, notch
    )


def build_components() -> List[CompDef]:
    comps: List[CompDef] = []

    # 1. YD-ESP32-S3-N16R8 Dual Type-C 44-Pin (2x22, 25.4mm row spacing)
    #    Antenna at Top (Y=0.2..13.5 keepout), Dual Type-C at Bottom (Y=69.5, C1/JP_5V kept clear on sides!)
    s3_left_nets = [
        "+3V3",        # 1  3V3
        "+3V3",        # 2  3V3
        "",            # 3  RST
        "WATER_ADC",   # 4  GPIO4  (ADC1_CH3 - Wi-Fi safe!)
        "VOLT_ADC",    # 5  GPIO5  (ADC1_CH4 - Wi-Fi safe!)
        "DRV_IN1",     # 6  GPIO6  (DRV8833 AIN1 PWM)
        "DRV_IN2",     # 7  GPIO7  (DRV8833 AIN2 PWM)
        "TEMP_DQ",     # 8  GPIO15 (DS18B20 1-Wire + 4.7k pull-up)
        "DRV_SLP_MCU", # 9  GPIO16 (-> JP_SLP -> DRV8833 STBY)
        "SERVO_PWM",   # 10 GPIO17 (Rudder SG90 PWM)
        "FIN_PWM",     # 11 GPIO18 (Fin MG90S PWM)
        "I2C_SDA",     # 12 GPIO8  (MPU6050 SDA)
        "",            # 13 GPIO3  (JTAG strapping - NC)
        "",            # 14 GPIO46 (Strapping - NC)
        "I2C_SCL",     # 15 GPIO9  (MPU6050 SCL)
        "",            # 16 GPIO10
        "",            # 17 GPIO11
        "",            # 18 GPIO12
        "",            # 19 GPIO13
        "BUZZER_CTRL", # 20 GPIO14 (Buzzer S9013 base)
        "+5V_ESP",     # 21 5V0    (5V IN, isolated via JP_5V)
        "GND",         # 22 GND
    ]
    s3_right_nets = [
        "GND",         # 1  GND
        "",            # 2  U0TXD (GPIO43)
        "",            # 3  U0RXD (GPIO44)
        "LED_OK",      # 4  GPIO1 (Green LED)
        "LED_ALARM",   # 5  GPIO2 (Red LED)
        "ENC_A",       # 6  GPIO42 (JGA25-370 / EC11 Encoder A)
        "ENC_B",       # 7  GPIO41 (JGA25-370 / EC11 Encoder B)
        "LCD_CS_3V",   # 8  GPIO40 (-> U_LVL -> 12864 RS/CS)
        "LCD_SID_3V",  # 9  GPIO39 (-> U_LVL -> 12864 RW/SID)
        "LCD_SCLK_3V", # 10 GPIO38 (-> U_LVL -> 12864 E/SCLK)
        "",            # 11 GPIO37 (Octal PSRAM - DO NOT USE!)
        "",            # 12 GPIO36 (Octal PSRAM - DO NOT USE!)
        "",            # 13 GPIO35 (Octal PSRAM - DO NOT USE!)
        "",            # 14 GPIO0  (BOOT Strapping - NC)
        "",            # 15 GPIO45 (VDD_SPI Strapping - NC)
        "",            # 16 GPIO48 (Onboard WS2812 RGB LED - free)
        "",            # 17 GPIO47
        "LCD_RST_3V",  # 18 GPIO21 (-> U_LVL -> 12864 RST)
        "",            # 19 GPIO20 (USB D+)
        "",            # 20 GPIO19 (USB D-)
        "GND",         # 21 GND
        "GND",         # 22 GND
    ]
    comps.append(make_header(
        "U_S3_L", "Socket_1x22_F", 39.0, 15.0, s3_left_nets, vertical=True,
        silk_label="ESP32-S3-N16R8 (44P)", label_offset=(12.7, 6.0),
        desc="1x22P 2.54mm 直插排母（可由 1x40P 排母剪取，按规格采购）", lcsc=""
    ))
    comps.append(make_header(
        "U_S3_R", "Socket_1x22_F", 64.4, 15.0, s3_right_nets, vertical=True,
        silk_label="TYPE-C PLUG ZONE", label_offset=(-12.7, 56.5),
        desc="1x22P 2.54mm 直插排母（排距 25.40mm，按规格采购）", lcsc=""
    ))

    # 2. LCD12864 20-Pin Vertical Socket + JP_LCD_PWR (5V/3V3) + U_LVL (SN74AHCT125N DIP-14) + C6 + RV1 (3362P) + R7 (33R)
    lcd_nets = [
        "GND",         # 1 VSS
        "LCD_VDD",     # 2 VDD (via JP_LCD_PWR: 1-2=+5V_BUCK for 5V LCD, 2-3=+3V3 for 3.3V LCD)
        "LCD_V0",      # 3 V0
        "LCD_CS",      # 4 RS/CS (level-shifted from GPIO40)
        "LCD_SID",     # 5 RW/SID (level-shifted from GPIO39)
        "LCD_SCLK",    # 6 E/SCLK (level-shifted from GPIO38)
        "", "", "", "", "", "", "", "",  # 7..14 DB0..DB7 NC
        "GND",         # 15 PSB = GND (SPI Serial Mode)
        "",            # 16 NC
        "LCD_RST",     # 17 RST (level-shifted from GPIO21)
        "LCD_VOUT",    # 18 VOUT
        "LCD_BLA",     # 19 BLA
        "GND",         # 20 BLK
    ]
    comps.append(make_header(
        "J_LCD", "Socket_1x20_F", 95.0, 16.5, lcd_nets, vertical=True,
        silk_label="J_LCD12864", label_offset=(-2.2, -2.4),
        desc="1x20P 2.54mm 直插排母（ST7920 12864 液晶屏，PSB=GND 串口模式，按规格采购）", lcsc=""
    ))
    # SN74AHCT125N DIP-14 in 14P socket: 5V LCD -> plug IC & JP_LCD=5V; 3.3V LCD -> remove IC, bridge 2-3/5-6/8-9/11-12 & JP_LCD=3V
    lvl_nets = [
        "GND",          # 1  1OE#
        "LCD_CS_3V",    # 2  1A
        "LCD_CS",       # 3  1Y
        "GND",          # 4  2OE#
        "LCD_SID_3V",   # 5  2A
        "LCD_SID",      # 6  2Y
        "GND",          # 7  GND
        "LCD_SCLK",     # 8  3Y
        "LCD_SCLK_3V",  # 9  3A
        "GND",          # 10 3OE#
        "LCD_RST",      # 11 4Y
        "LCD_RST_3V",   # 12 4A
        "GND",          # 13 4OE#
        "LCD_VDD",      # 14 VCC
    ]
    comps.append(make_dip14(
        "U_LVL", "SN74AHCT125N", 69.0, 4.0, lvl_nets,
        silk_label="74AHCT125(5V)", label_offset=(7.62, 3.81),
        desc="SN74AHCT125N DIP-14 四路电平转换芯片 + 14P IC 座（5V屏插芯片+JP_LCD选5V；3.3V屏拔芯片短接2-3/5-6/8-9/11-12+JP_LCD选3V）",
        lcsc=""
    ))
    comps.append(make_ceramic_cap(
        "C6", "100nF", 65.5, 4.0, "LCD_VDD", "GND", pitch=2.54, vertical=True,
        desc="100nF 50V 直插独石电容（U_LVL 74AHCT125 电源退耦，紧邻 Pin 14）"
    ))
    comps.append(make_header(
        "JP_LCD_PWR", "Jumper_3P", 88.5, 4.0, ["+5V_BUCK", "LCD_VDD", "+3V3"], vertical=True,
        silk_label="JP_LCD", label_offset=(0.0, 7.2),
        desc="1x3P 2.54mm 排针+短路帽（1-2=5V屏供电；2-3=3.3V屏供电；拔掉=断电）", lcsc="C49257",
        extra_silk=(
            '    (fp_text user "5V" (at 2.3 0) (layer "F.SilkS") (effects (font (size 0.8 0.8) (thickness 0.15))))',
            '    (fp_text user "3V" (at 2.3 5.08) (layer "F.SilkS") (effects (font (size 0.8 0.8) (thickness 0.15))))',
        ),
    ))
    comps.append(make_trimpot_3362p(
        "RV1", "10k_3362P", 84.0, 57.5, "LCD_VOUT", "LCD_V0", "GND",
        silk_label="RV1 10k", label_offset=(2.54, -2.7),
        desc="10kΩ 3362P 蓝白可调电位器（品字形交错三脚，12864 对比度调节；屏自带电位器时可不焊）", lcsc="C118956"
    ))
    comps.append(make_axial(
        "R7", "33R", 82.5, 65.5, "LCD_VDD", "LCD_BLA", span=7.62, vertical=False,
        desc="33Ω 1/4W 直插电阻（12864 背光限流，5V下功耗~0.11W；核对屏幕背光电流后选值）", lcsc=""
    ))

    # 3. Left-Top: JGA25-370 6-Wire Cable Header (Verified Photo 2: M+/Vcc/A/B/G/M-) + EC11 + Water Pot (3362P) + DS18B20 + Divider
    # Photo 2 exact order: Pin1=M+(White), Pin2=Vcc_3V3(Blue), Pin3=ENC_A(Green), Pin4=ENC_B(Yellow), Pin5=GND(Black), Pin6=M-(Red)
    comps.append(make_header(
        "J_MENC", "Header_1x06_M", 6.5, 11.5,
        ["MOT_A+", "+3V3", "ENC_A", "ENC_B", "GND", "MOT_A-"], vertical=False,
        silk_label="JGA25 1M+ 2V3 3A 4B 5G 6M-", label_offset=(6.3, -2.5),
        desc="1x6P 2.54mm 排针（接 JGA25-370 编码器线：1白M+ 2蓝3V3 3绿A 4黄B 5黑GND 6红M-，按规格采购）", lcsc=""
    ))
    comps.append(make_header(
        "J_EC11", "Header_1x04_M", 25.5, 11.5, ["+3V3", "GND", "ENC_A", "ENC_B"], vertical=False,
        silk_label="3V G A B", label_offset=(3.8, -2.5),
        desc="1x4P 2.54mm 直插排针（备选 EC11 旋转编码器 3.3V A/B 相，按规格采购）", lcsc=""
    ))
    comps.append(make_trimpot_3362p(
        "J_WATER", "10k_3362P", 7.5, 17.5, "+3V3", "WATER_ADC", "GND",
        silk_label="WATER", label_offset=(2.54, -3.15),
        desc="10kΩ 3362P 蓝白可调电位器（品字形交错三脚，3V3-GPIO4-GND 模拟 0~100% 舱底水位）", lcsc="C118956"
    ))
    comps.append(make_header(
        "J_TEMP", "Header_1x03_M", 18.0, 18.5, ["+3V3", "TEMP_DQ", "GND"], vertical=False,
        silk_label="T 3V D G", label_offset=(2.5, -2.4),
        desc="1x3P 2.54mm 直插排针（接 DS18B20 温度传感器模块，GPIO15）", lcsc="C49257"
    ))
    comps.append(make_axial(
        "R12", "4.7k", 27.5, 18.5, "+3V3", "TEMP_DQ", span=7.62, vertical=False,
        desc="4.7kΩ 1/4W 直插电阻（DS18B20 单总线上拉）", lcsc="C61297"
    ))
    comps.append(make_axial(
        "R1", "10k_1%", 10.5, 25.0, "VBAT_PROT", "VOLT_ADC", span=7.62, vertical=False,
        desc="10kΩ 1/4W 1% 金属膜直插电阻（电池分压上臂，倍率 5.545，按规格采购）", lcsc=""
    ))
    comps.append(make_axial(
        "R2", "2.2k_1%", 21.0, 25.0, "VOLT_ADC", "GND", span=7.62, vertical=False,
        desc="2.2kΩ 1/4W 1% 金属膜直插电阻（电池分压下臂，接 GPIO5 ADC1，按规格采购）", lcsc=""
    ))
    comps.append(make_ceramic_cap(
        "C5", "100nF", 31.5, 25.0, "VOLT_ADC", "GND", pitch=2.54,
        desc="100nF 50V 直插独石电容（GPIO5 电池采样滤波，按规格采购）"
    ))

    # 4. Mid-Left: Red DRV8833 16-Pin (TB6612 replacement style, 2x8, 15.24mm spacing) — TOP-VIEW MIRRORED!
    # Verified from Photo 1 bottom silkscreen flipped to Top Component View:
    #   Left Row  (1..8): VM, NC, GND, AO1, AO2, BO2, BO1, GND
    #   Right Row (1..8): NC, AIN2, AIN1, STBY, BIN1, BIN2, NC, GND
    # PARALLEL MODE (TI DRV8833 datasheet): AIN1=BIN1, AIN2=BIN2, AOUT1=BOUT1, AOUT2=BOUT2
    #        (actual RMS depends on IC package & cooling: ~1A RMS for PW, up to 3A RMS for PWP/RTY).
    drv_left_nets  = ["VBAT_PROT", "", "GND", "MOT_A+", "MOT_A-", "MOT_A-", "MOT_A+", "GND"]
    drv_right_nets = ["", "DRV_IN2", "DRV_IN1", "DRV_SLP", "DRV_IN1", "DRV_IN2", "", "GND"]
    comps.append(make_header(
        "U_DRV_L", "Socket_1x08_F", 10.0, 30.5, drv_left_nets, vertical=True,
        silk_label="VM DRV8833", label_offset=(7.62, -2.4),
        desc="1x8P 2.54mm 直插排母（红色16针DRV8833左排顶视：VM/NC/GND/AO1/AO2/BO2/BO1/GND；并联模式，按规格采购）", lcsc=""
    ))
    comps.append(make_header(
        "U_DRV_R", "Socket_1x08_F", 25.24, 30.5, drv_right_nets, vertical=True,
        silk_label="-", label_offset=(0.0, 20.3),
        desc="1x8P 2.54mm 直插排母（红色16针DRV8833右排顶视，排距15.24mm；并联模式，按规格采购）", lcsc=""
    ))
    comps.append(make_axial(
        "R9", "10k", 13.8, 37.5, "DRV_SLP", "GND", span=7.62, vertical=False,
        desc="10kΩ 1/4W 直插电阻（DRV8833 STBY 默认下拉失能，防上电自转）", lcsc="C61299"
    ))
    comps.append(make_header(
        "JP_SLP", "Jumper_2P", 4.0, 40.0, ["DRV_SLP_MCU", "DRV_SLP"], vertical=True,
        silk_label="JP_SLP", label_offset=(0.0, -2.5),
        desc="1x2P 2.54mm 排针+短路帽（插上=GPIO16使能DRV8833；拔掉后核对 TP5 电平和模块自带上拉，按规格采购）", lcsc=""
    ))

    # 5. Lower-Left: TPS63070 / XL63070 16x30mm Auto Buck-Boost Module (26.82mm x 2.54/7.62mm)
    buck_pads = [
        PadDef("1", 0.0,   0.0,   "VBAT_PROT", 1.0, 1.8, "rect"),
        PadDef("2", 0.0,   2.54,  "VBAT_PROT", 1.0, 1.8, "circle"),
        PadDef("3", 0.0,   10.16, "GND",       1.0, 1.8, "circle"),
        PadDef("4", 0.0,   12.70, "GND",       1.0, 1.8, "circle"),
        PadDef("5", 26.82, 0.0,   "+5V_BUCK",  1.0, 1.8, "rect"),
        PadDef("6", 26.82, 2.54,  "+5V_BUCK",  1.0, 1.8, "circle"),
        PadDef("7", 26.82, 10.16, "GND",       1.0, 1.8, "circle"),
        PadDef("8", 26.82, 12.70, "GND",       1.0, 1.8, "circle"),
    ]
    buck_silk = (
        '    (fp_text user "VIN" (at 2.8 1.2) (layer "F.SilkS") (effects (font (size 0.8 0.8) (thickness 0.15))))',
        '    (fp_text user "VOUT(5V)" (at 21.5 1.2) (layer "F.SilkS") (effects (font (size 0.8 0.8) (thickness 0.15))))',
        '    (fp_text user "SHORT 5V PAD!" (at 13.4 6.5) (layer "F.SilkS") (effects (font (size 0.85 0.85) (thickness 0.15))))',
    )
    comps.append(CompDef(
        "U_BUCK", "XL63070_5V", "Converter_DCDC:TPS63070_XL63070_30x16mm", 7.5, 51.8,
        buck_pads, (-1.6, -1.65, 28.42, 14.35),
        "U_BUCK XL63070", (13.4, 10.7),
        "TPS63070/XL63070 自动升降压模块（自备，装板前仅短接模块上的 5V 焊盘）", "", buck_silk
    ))

    # 6. Bottom Power Area: Keep X=40..64, Y=69..80 COMPLETELY FREE for Dual Type-C USB plugs!
    # C8465 (康奈克斯 5.08mm 2P) datasheet: drill 1.50mm, body 10.7 x 10.0 mm (-2.8..7.88, -5.0..+5.0).
    #       Polarity labels M+/M- and +/- placed ABOVE the 10mm body (y=-5.8) so they remain readable after soldering!
    terminal_cy = (-2.8, -5.0, 7.88, 5.0)
    comps.append(make_header(
        "J_MOTOR", "Terminal_2P_5.08", 11.2, 74.0, ["MOT_A+", "MOT_A-"], vertical=False, pitch=5.08,
        drill=1.5, size=2.8, silk_label="J_MOTOR", label_offset=(2.54, -7.1),
        desc="2P 5.08mm 螺钉接线端子 康奈克斯 Ø1.5mm孔（备选两线马达接口，与 J_MENC M+/M- 并联）", lcsc="C8465",
        extra_silk=(
            '    (fp_text user "M+" (at 0 -5.8) (layer "F.SilkS") (effects (font (size 0.8 0.8) (thickness 0.15))))',
            '    (fp_text user "M-" (at 5.08 -5.8) (layer "F.SilkS") (effects (font (size 0.8 0.8) (thickness 0.15))))',
        ),
    ))
    comps[-1].courtyard = terminal_cy
    comps.append(make_header(
        "J_BAT", "Terminal_2P_5.08", 22.6, 74.0, ["VBAT_RAW", "GND"], vertical=False, pitch=5.08,
        drill=1.5, size=2.8, silk_label="BAT 2S", label_offset=(2.54, -7.1),
        desc="2P 5.08mm 螺钉接线端子 康奈克斯 Ø1.5mm孔（仅限 2S 7.4V 锂电池！DRV8833 严禁超 10.8V！）", lcsc="C8465",
        extra_silk=(
            '    (fp_text user "+" (at 0 -5.8) (layer "F.SilkS") (effects (font (size 0.95 0.95) (thickness 0.17))))',
            '    (fp_text user "-" (at 5.08 -5.8) (layer "F.SilkS") (effects (font (size 0.95 0.95) (thickness 0.17))))',
        ),
    ))
    comps[-1].courtyard = terminal_cy
    comps.append(make_header(
        "SW_PWR", "Header_1x02_M", 32.0, 69.0, ["VBAT_FUSED", "VBAT"], vertical=True,
        drill=1.1, size=2.0, silk_label="SW", label_offset=(0.0, -2.1),
        desc="1x2P 2.54mm 电源总开关接口（串联在电池正极入口，按规格采购）", lcsc=""
    ))
    comps[-1].courtyard = (-1.3, -1.3, 1.05, 3.84)
    comps.append(make_axial(
        "D1", "1N5822", 36.55, 71.5, "VBAT", "VBAT_PROT", span=5.08, vertical=True,
        drill=1.5, size=2.6, fp="Diode_THT:D_DO-201AD_P5.08mm_Vertical_AnodeUp",
        desc="1N5822 3A 40V 直插肖特基防反接二极管 DO-201AD（立式焊装：阳极A在1脚朝上，银环阴极K插2脚朝下，按规格采购）", lcsc="",
        extra_silk=(
            '    (fp_circle (center 0 5.08) (end 2.7 5.08) (stroke (width 0.25) (type solid)) (fill none) (layer "F.SilkS"))',
            '    (fp_text user "A" (at 2.05 0) (layer "F.SilkS") (effects (font (size 0.8 0.8) (thickness 0.15))))',
            '    (fp_text user "K" (at 3.6 5.08) (layer "F.SilkS") (effects (font (size 0.8 0.8) (thickness 0.15))))',
        ),
    ))
    comps[-1].courtyard = (-2.9, -1.5, 2.9, 9.3)
    comps[-1].silk_label = "D1"
    comps[-1].label_offset = (4.25, 3.8)
    comps.append(make_radial_cap(
        "C1", "470uF/25V", 2.75, 26.5, "VBAT_PROT", "GND",
        desc="470uF 25V 直插电解 Ø8mm P3.5mm，靠近驱动 VM，高度不超过 13mm"
    ))
    comps[-1].silk_label = "C1"
    comps[-1].label_offset = (1.75, 2.1)
    comps[-1].extra_silk = ('    (fp_text user "+" (at 0 -1.9) (layer "F.SilkS") (effects (font (size 0.9 0.9) (thickness 0.16))))',)
    comps.append(make_header(
        "JP_5V", "Jumper_2P", 69.0, 73.5, ["+5V_BUCK", "+5V_ESP"], vertical=False,
        silk_label="JP_5V(USB:OFF)", label_offset=(1.27, -2.5),
        desc="1x2P 2.54mm 5V 供电隔离跳帽（插 Type-C 调试时拔掉；电池独立航行时插上，按规格采购）", lcsc=""
    ))
    comps.append(make_radial_cap(
        "C2", "470uF/16V", 78.5, 73.5, "+5V_BUCK", "GND", pitch=3.5, radius=4.0,
        desc="470uF 16V 直插电解电容 Ø8x12mm P3.5mm（5V 舵机防重启储能，按规格采购）", lcsc=""
    ))
    comps.append(make_ceramic_cap(
        "C3", "100nF", 86.5, 73.5, "+5V_BUCK", "GND", pitch=2.54,
        desc="100nF 50V 5V 高频退耦直插独石电容（按规格采购）"
    ))
    comps.append(make_ceramic_cap(
        "C4", "100nF", 30.0, 5.5, "+3V3", "GND", pitch=2.54,
        desc="100nF 50V 3.3V 高频退耦直插独石电容（按规格采购）"
    ))

    # 7. Peripherals: MPU6050 + MG90S/SG90 Dual Servos + LEDs + THT S9013 Buzzer + MH-FMD 3-Pin Header
    mpu_nets = ["+3V3", "GND", "I2C_SCL", "I2C_SDA", "", "", "GND", ""]
    comps.append(make_header(
        "J_MPU", "Socket_1x08_F", 71.5, 17.5, mpu_nets, vertical=False,
        silk_label="MPU6050 3V3 G SCL SDA", label_offset=(8.8, -2.4),
        desc="1x8P 2.54mm 直插排母（GY-521 MPU6050：SCL=GPIO9, SDA=GPIO8, AD0=GND，按规格采购）", lcsc=""
    ))
    comps.append(make_header(
        "J_FIN", "Header_1x03_M", 30.0, 33.0, ["GND", "+5V_BUCK", "FIN_PWM"], vertical=False,
        silk_label="FIN G 5 S", label_offset=(2.5, -2.3),
        desc="1x3P 舵机排针（主动减摇鳍 MG90S 180°位置型：棕GND-红5V-橙GPIO18）", lcsc="C49257"
    ))
    comps.append(make_header(
        "J_RUDDER", "Header_1x03_M", 30.0, 39.0, ["GND", "+5V_BUCK", "SERVO_PWM"], vertical=False,
        silk_label="RUD G 5 S", label_offset=(2.5, -2.3),
        desc="1x3P 舵机排针（转向舵 SG90 180°位置型：棕GND-红5V-橙GPIO17）", lcsc="C49257"
    ))
    comps.append(make_axial(
        "R4", "330R", 71.5, 31.5, "LED_OK", "LED_OK_A", span=7.62, vertical=False,
        desc="330Ω 1/4W 直插电阻（正常绿灯限流，GPIO1，按规格采购）", lcsc=""
    ))
    comps.append(CompDef(
        "D_OK", "LED_GREEN_5mm", "LED_THT:LED_D5.0mm", 83.5, 31.5,
        [PadDef("1", 0.0, 0.0, "LED_OK_A", 0.9, 1.7, "rect"), PadDef("2", 2.54, 0.0, "GND", 0.9, 1.7, "circle")],
        (-1.8, -2.6, 4.3, 2.6), "D_OK", (1.27, -3.25), "5mm 绿色直插圆头 LED（按规格采购）", ""
    ))
    comps.append(make_axial(
        "R3", "330R", 71.5, 38.0, "LED_ALARM", "LED_ALM_A", span=7.62, vertical=False,
        desc="330Ω 1/4W 直插电阻（报警红灯限流，GPIO2，按规格采购）", lcsc=""
    ))
    comps.append(CompDef(
        "D_ALM", "LED_RED_5mm", "LED_THT:LED_D5.0mm", 83.5, 38.0,
        [PadDef("1", 0.0, 0.0, "LED_ALM_A", 0.9, 1.7, "rect"), PadDef("2", 2.54, 0.0, "GND", 0.9, 1.7, "circle")],
        (-1.8, -2.6, 4.3, 2.6), "D_ALM", (1.27, -3.25), "5mm 红色直插圆头 LED（按规格采购）", ""
    ))
    comps.append(make_axial(
        "R5", "1k", 71.5, 44.5, "BUZZER_CTRL", "Q1_B", span=7.62, vertical=False,
        desc="1kΩ 1/4W 直插电阻（S9013 基极限流，GPIO14，按规格采购）", lcsc=""
    ))
    comps.append(make_axial(
        "R6", "10k", 71.5, 50.5, "BUZZER_CTRL", "GND", span=7.62, vertical=False,
        desc="10kΩ 1/4W 直插电阻（GPIO14 下拉防误响）", lcsc="C61299"
    ))
    comps.append(CompDef(
        "Q1", "S9013_TO92", "Package_TO_SOT_THT:TO-92_Inline_Wide", 82.5, 45.5,
        [
            PadDef("1", 0.0, 0.0, "GND", 0.8, 1.5, "rect"),
            PadDef("2", 2.54, 0.0, "Q1_B", 0.8, 1.5, "circle"),
            PadDef("3", 5.08, 0.0, "BZ_NEG", 0.8, 1.5, "circle"),
        ],
        (-1.5, -2.0, 6.6, 2.0), "Q1 E B C", (2.54, -2.7), "S9013 TO-92 直插三极管 NPN (E-B-C，按规格采购)", ""
    ))
    # 3-pin MH-FMD buzzer module header (GND / I/O / 5V) driven by Q1 open-collector (BZ_NEG):
    #       GPIO14=HIGH -> Q1 ON -> I/O pulled LOW -> MH-FMD sounds (same firmware polarity as 2-pin BZ1, open collector)
    comps.append(make_header(
        "J_BUZZER", "Header_1x03_M", 83.5, 51.5, ["GND", "BZ_NEG", "+5V_BUCK"], vertical=False,
        silk_label="BZ G IO 5", label_offset=(2.54, -2.3),
        desc="1x3P 2.54mm 排针（直接兼容手头 MH-FMD 低电平触发三针蜂鸣器模块：1=GND 2=I/O 3=5V，由 Q1 驱动，与 BZ1 二选一）",
        lcsc="C49257"
    ))
    comps.append(CompDef(
        "BZ1", "BUZZER_5V_THT", "Buzzer_Beeper:Buzzer_12x9.5RM7.6", 70.5, 60.5,
        [
            PadDef("1", 0.0, 0.0, "+5V_BUCK", 0.9, 1.8, "rect"),
            PadDef("2", 7.62, 0.0, "BZ_NEG", 0.9, 1.8, "circle"),
        ],
        (-2.5, -5.8, 10.1, 5.8), "BZ1 5V", (3.8, -6.5), "12x9.5mm 5V 两脚直插有源蜂鸣器 (RM7.62mm，若用 MH-FMD 可不焊，按规格采购)", ""
    ))

    # Keep labels visible outside component bodies.
    labels = {"C6": (0, -2.15), "R1": (5.0, -2.3), "C5": (1.27,-2.5)}
    for part in comps:
        if part.ref in labels:
            part.label_offset = labels[part.ref]
        if part.ref in ("R1","R2"):
            part.silk_label = part.ref + " " + part.value.split("_")[0]
    # Inline holder leads at the battery edge. Keep the USB cable corridor clear.
    comps.append(make_header("F1", "Inline_fuse", 32.25, 74.6,
        ["VBAT_FUSED", "VBAT_RAW"], vertical=True, pitch=3.5, drill=1.4, size=2.5,
        silk_label="F1", label_offset=(-2.6, 1.7),
        desc="外置带线绝缘保险座，两根引线分别接 F1 两孔。保险丝按实测启动电流和最弱器件选，禁止短接。"))
    comps[-1].footprint = "BoatA3:F1"
    comps.append(make_ceramic_cap("C7", "100nF", 3, 32.5, "VBAT_PROT", "GND",
        pitch=2.54, desc="100nF 50V 直插独石电容，DRV8833 VM 去耦"))
    comps[-1].label_offset = (1.27, 2.4)
    comps.append(make_radial_cap("C8", "470uF/16V", 31, 45.5, "+5V_BUCK", "GND",
        desc="舵机局部储能，直插低阻电解 Ø8mm P3.5mm，高度不超过 13mm"))
    comps[-1].silk_label = "C8"
    comps[-1].label_offset = (1.75, 2.2)
    comps[-1].extra_silk = ('    (fp_text user "+" (at -1.6 -1.6) (layer "F.SilkS") (effects (font (size 0.8 0.8) (thickness 0.15))))',)
    # Bare, plated probe holes. Exclude them from procurement and placement.
    for ref, net, x, y, label in [
        ("TP1", "VBAT_PROT", 3.0, 54.0, "VM"),
        ("TP2", "+5V_BUCK", 90.5, 70.0, "5V"),
        ("TP3", "+3V3", 35.5, 5.5, "3V3"),
        ("TP4", "GND", 88.5, 77.0, "G"),
        ("TP5", "DRV_SLP", 4.0, 47.0, "SLP"),
        ("TP6", "VOLT_ADC", 36.5, 25.0, "ADC"),
    ]:
        comps.append(CompDef(
            ref, label, "Boat:Probe_1.8mm", x, y,
            [PadDef("1", 0, 0, net, 0.8, 1.8)], (-1.15, -1.15, 1.15, 1.15),
            label, (2.0, 0) if ref == "TP4" else (0, -1.95)
        ))

    return comps


# =============================================================================
# 2. 2-Layer Grid Autorouter (Strict Rectangular + Circular Pad Clearance)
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


def pad_copper_distance(mx: float, my: float, px: float, py: float, half_size: float, shape: str) -> float:
    """Exact Euclidean distance from point (mx,my) to pad copper boundary (rect vs circle)."""
    if shape == "rect":
        dx = max(0.0, abs(mx - px) - half_size)
        dy = max(0.0, abs(my - py) - half_size)
        return math.hypot(dx, dy)
    return max(0.0, math.hypot(mx - px, my - py) - half_size)


def route_board(comps: List[CompDef]) -> Tuple[List[TrackSeg], List[ViaDef], List[str]]:
    step = 0.5
    gw = int(BOARD_W / step) + 1
    gh = int(BOARD_H / step) + 1

    def to_g(x: float, y: float) -> Tuple[int, int]:
        return (int(round(x / step)), int(round(y / step)))

    def to_mm(gx: int, gy: int) -> Tuple[float, float]:
        return (round(gx * step, 3), round(gy * step, 3))

    net_pads: Dict[str, List[Tuple[float, float]]] = {}
    all_pads: List[Tuple[float, float, float, str, str]] = []
    for c in comps:
        for p in c.pads:
            px, py = round(c.x + p.rx, 3), round(c.y + p.ry, 3)
            all_pads.append((px, py, p.size / 2.0, p.net, p.shape))
            if p.net:
                net_pads.setdefault(p.net, []).append((px, py))

    mholes = [(5.0, 5.0), (95.0, 5.0), (5.0, 75.0), (95.0, 75.0)]
    occ: List[Dict[Tuple[int, int], str]] = [{}, {}]
    via_occ: Dict[Tuple[int, int], str] = {}

    # Separate pad-edge clearance maps for 0.30, 0.75 and 1.00 mm tracks and vias.
    pad_mid = {}
    pad_sig = {}
    pad_owner: Dict[Tuple[int, int], Set[str]] = {}
    pad_owner_wide: Dict[Tuple[int, int], Set[str]] = {}
    for px, py, hs, net, shape in all_pads:
        margin = hs + 1.0
        gx0, gy0 = to_g(px - margin, py - margin)
        gx1, gy1 = to_g(px + margin, py + margin)
        for gx in range(max(0, gx0), min(gw, gx1 + 1)):
            for gy in range(max(0, gy0), min(gh, gy1 + 1)):
                mx, my = to_mm(gx, gy)
                d = pad_copper_distance(mx, my, px, py, hs, shape)
                if d < 0.36:
                    pad_sig.setdefault((gx, gy), set()).add(net or "__NC__")
                if d < 0.61:
                    pad_mid.setdefault((gx, gy), set()).add(net or "__NC__")
                if d < 0.72:
                    pad_owner.setdefault((gx, gy), set()).add(net or "__NC__")
                if d < 0.73:
                    pad_owner_wide.setdefault((gx, gy), set()).add(net or "__NC__")

    hole_blocked: Set[Tuple[int, int]] = set()
    for hx, hy in mholes:
        for gx in range(max(0, int((hx - 3.6) / step)), min(gw, int((hx + 3.6) / step) + 1)):
            for gy in range(max(0, int((hy - 3.6) / step)), min(gh, int((hy + 3.6) / step) + 1)):
                mx, my = to_mm(gx, gy)
                if math.hypot(mx - hx, my - hy) <= 3.5:
                    hole_blocked.add((gx, gy))

    # Top Wi-Fi antenna keepout zone (X=41..62.5, Y=0..13.2). v2.2: checked per item with the real copper
    # extent (track half-width or via radius + 0.05mm), so no copper ever enters the keepout polygon.
    KO_X0, KO_X1, KO_Y1 = 41.0, 62.5, 13.2

    def in_keepout(gx: int, gy: int, half: float) -> bool:
        mx, my = to_mm(gx, gy)
        m = half + 0.05
        return (KO_X0 - m) < mx < (KO_X1 + m) and my < (KO_Y1 + m)

    power_nets = {"VBAT_RAW", "VBAT_FUSED", "VBAT", "VBAT_PROT", "+5V_BUCK", "+5V_ESP", "+3V3", "LCD_VDD", "MOT_A+", "MOT_A-"}
    heavy_nets = {"VBAT_RAW", "VBAT_FUSED", "VBAT", "VBAT_PROT", "MOT_A+", "MOT_A-"}  # motor current path -> 1.0mm
    route_order = [n for n in ["VBAT_RAW", "VBAT_FUSED", "VBAT", "VBAT_PROT", "MOT_A+", "MOT_A-", "+5V_BUCK", "LCD_VDD", "+5V_ESP", "+3V3"] if n in net_pads]
    signal_nets = [n for n in sorted(net_pads.keys()) if n not in power_nets and n != "GND"]

    def net_span(n: str) -> float:
        pts = net_pads[n]
        return (max(p[0] for p in pts) - min(p[0] for p in pts)) + (max(p[1] for p in pts) - min(p[1] for p in pts))

    signal_nets.sort(key=net_span)
    # Give encoder signals priority near the narrow channel above U_S3_L pin 1
    # (just below the antenna keepout).
    priority = [n for n in ("ENC_A", "ENC_B") if n in signal_nets]
    heavy_first = [n for n in route_order if n in heavy_nets]
    route_order = heavy_first + priority + [n for n in route_order if n not in heavy_nets]
    early = ["LCD_VOUT", "LCD_RST", "LCD_V0", "LCD_CS", "LCD_SID", "LCD_SCLK", "LCD_CS_3V", "LCD_SID_3V", "LCD_SCLK_3V", "LCD_RST_3V"]
    route_order.extend(early)
    route_order.extend(n for n in signal_nets if n not in priority and n not in early)
    # The two GND pours connect through the module and connector pads.

    tracks: List[TrackSeg] = []
    vias: List[ViaDef] = []
    failed_nets: List[str] = []

    def is_blocked(gx: int, gy: int, layer: int, net: str, width: float) -> bool:
        if gx < 3 or gx > gw - 4 or gy < 3 or gy > gh - 4:
            return True
        if (gx, gy) in hole_blocked:
            return True
        if in_keepout(gx, gy, width / 2.0):
            return True
        owners = (pad_owner_wide if width >= 0.95 else pad_sig if width < 0.4 else pad_mid).get((gx, gy))
        if owners and any(o != net for o in owners):
            return True
        halo = 2 if width >= 0.7 else 1
        for dx in range(-halo, halo + 1):
            for dy in range(-halo, halo + 1):
                o = occ[layer].get((gx + dx, gy + dy))
                if o is not None and o != net:
                    return True
        return False

    def via_fits(gx: int, gy: int, net: str) -> bool:
        # A 0.8 mm via needs 1.10 mm center spacing to a 1.0 mm power trace.
        for layer in occ:
            for dx, dy in ((2, 0), (-2, 0), (0, 2), (0, -2)):
                other = layer.get((gx + dx, gy + dy))
                if other in power_nets and other != net:
                    return False
        return True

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
        while pq and expansions < 120000:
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
                via_half = (1.0 if net in power_nets else 0.8) / 2.0
                if not is_blocked(cx, cy, nl, net, width) and not in_keepout(cx, cy, via_half) and via_fits(cx, cy, net):
                    via_ok = True
                    for vx in range(-2, 3):
                        for vy in range(-2, 3):
                            vo = via_occ.get((cx + vx, cy + vy))
                            # v2.2: also keep same-net vias >= 1.5mm apart (hole_near_hole), except
                            # re-using an existing same-net via at exactly this cell.
                            if vo is not None and (vo != net or (vx, vy) != (0, 0)):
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
        width = 1.0 if net in heavy_nets else (0.75 if net in power_nets else (0.5 if net == "GND" else 0.30))
        if net == "+5V_BUCK":
            pts = sorted(pts, key=lambda p: math.hypot(p[0]-34.32, p[1]-51.8))
        base_width = width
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
            width = 1.0 if net == "+5V_BUCK" and max(p1[0],p2[0]) < 37 else base_width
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
                        if (cur[0], cur[1]) not in via_occ:
                            vias.append(ViaDef(vx, vy, net, 1.0, 0.5) if net in power_nets else ViaDef(vx, vy, net))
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

    # Double the inter-layer joint on the high-current input path.
    feed = [v for v in vias if v.net == "VBAT_PROT"]
    if len(feed) == 1 and (feed[0].x, feed[0].y) == (32.5, 54.5):
        vias.append(ViaDef(31.0, 54.5, "VBAT_PROT", 1.0, 0.5))
        tracks.append(TrackSeg(31.0, 54.5, 32.5, 54.5, 1.0, "B.Cu", "VBAT_PROT"))
    # Local returns near driver, power input and ESP32. Recheck pours after any move.
    for x, y in [(18,61), (22,70), (29,48), (14,32), (16,45),
                 (53,39), (53,59), (54,25), (5.5,29), (28.5,32.5)]:
        vias.append(ViaDef(x, y, "GND"))
    return smooth_tracks(tracks, vias, all_pads), vias, failed_nets


def smooth_tracks(tracks, vias, pads):
    """Merge overlapping grid paths. Only trim clear bends away from branch points."""
    from collections import defaultdict
    from shapely import LineString, Point, STRtree, box, line_merge, union_all

    groups = defaultdict(list)
    fixed = {(v.x, v.y) for v in vias}
    obstacles = {"F.Cu": [], "B.Cu": []}
    for x, y, hw, net, shape in pads:
        hh = hw
        fixed.add((x, y))
        geom = box(x-hw, y-hh, x+hw, y+hh) if shape == "rect" else Point(x, y).buffer(hw)
        for layer in obstacles:
            obstacles[layer].append((net, geom))
    for layer in obstacles:
        obstacles[layer].append(("", box(41, 0, 62.5, 13.2)))
        for x in (5, 95):
            for y in (5, 75):
                obstacles[layer].append(("", Point(x, y).buffer(3.0)))
        for v in vias:
            obstacles[layer].append((v.net, Point(v.x, v.y).buffer(v.size/2)))
    for t in tracks:
        path = LineString([(t.x1, t.y1), (t.x2, t.y2)])
        groups[t.layer, t.net, t.width].append(path)
        obstacles[t.layer].append((t.net, path.buffer(t.width/2)))
    trees = {layer: STRtree([g for _, g in items]) for layer, items in obstacles.items()}
    result = []
    for (layer, net, width), paths in groups.items():
        merged = line_merge(union_all(paths))
        for path in getattr(merged, "geoms", [merged]):
            points = list(path.coords)
            if len(points) < 2:
                continue
            simplified = [points[0]]
            for a, b, c in zip(points, points[1:], points[2:]):
                if b in fixed:
                    simplified.append(b)
                    continue
                ux, uy = a[0]-b[0], a[1]-b[1]
                vx, vy = c[0]-b[0], c[1]-b[1]
                if ux*vy == uy*vx:
                    continue
                if ux*vx + uy*vy or ux*uy or vx*vy:
                    simplified.append(b)
                    continue
                for cut in (1.5, 1.0, 0.5, 0.25):
                    if cut*2 > min(abs(ux+uy), abs(vx+vy)):
                        continue
                    start = (b[0]+cut*math.copysign(1, ux) if ux else b[0],
                             b[1]+cut*math.copysign(1, uy) if uy else b[1])
                    end = (b[0]+cut*math.copysign(1, vx) if vx else b[0],
                           b[1]+cut*math.copysign(1, vy) if vy else b[1])
                    corridor = LineString([start, end]).buffer(width/2 + 0.22)
                    hits = trees[layer].query(corridor, predicate="intersects")
                    if all(obstacles[layer][i][0] == net for i in hits):
                        simplified.extend([start, end])
                        break
                else:
                    simplified.append(b)
            simplified.append(points[-1])
            # Fold consecutive collinear steps introduced by neighbouring chamfers.
            compact = []
            for pt in simplified:
                if compact and pt == compact[-1]:
                    continue
                if len(compact) >= 2 and compact[-1] not in fixed:
                    a, b = compact[-2:]
                    dx, dy = b[0]-a[0], b[1]-a[1]
                    ex, ey = pt[0]-b[0], pt[1]-b[1]
                    if abs(dx*ey - ex*dy) < 1e-9 and dx*ex + dy*ey > 0:
                        compact.pop()
                compact.append(pt)
            for a, b in zip(compact, compact[1:]):
                if a != b:
                    result.append(TrackSeg(*a, *b, width, layer, net))
    return result




# =============================================================================
# 3. KiCad project and through-hole BOM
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
                {"name": "Power", "clearance": 0.25, "track_width": 0.75, "via_diameter": 1.0, "via_drill": 0.5},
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
        '(kicad_pcb (version 20221018) (generator smart_boat_esp32s3_tht_gen)',
        '  (general (thickness 1.6))',
        '  (paper "A4")',
        '  (title_block',
        '    (title "Smart Boat System - ESP32-S3 Carrier PCB (Option A: THT)")',
        '    (date "2026-12-13")',
        '    (rev "v3.0-THT")',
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
        '    (pad_to_mask_clearance 0.025)',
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
            lines.append(f'  (net {nid} "/{n}")')

    lines.append(f'  (gr_rect (start 0 0) (end {BOARD_W} {BOARD_H}) (stroke (width 0.15) (type solid)) (fill none) (layer "Edge.Cuts") (tstamp {uid()}))')
    lines.append(f'  (gr_text "S3-N16R8 v3.0-THT" (at 18 3.0) (layer "F.SilkS") (effects (font (size 1.15 1.15) (thickness 0.20))) (tstamp {uid()}))')
    lines.append(f'  (gr_text "WIFI ANTENNA KEEPOUT" (at 51.7 6.8) (layer "F.SilkS") (effects (font (size 0.95 0.95) (thickness 0.17))) (tstamp {uid()}))')
    lines.append(f'  (gr_rect (start 41.0 0.8) (end 62.5 13.0) (stroke (width 0.15) (type dash)) (fill none) (layer "F.SilkS") (tstamp {uid()}))')
    lines.append(f'  (gr_text "ESP32-S3-N16R8 | Option A / All through hole | v3.0-THT" (at 63 78.8) (layer "B.SilkS") (effects (font (size 0.95 0.95) (thickness 0.18)) (justify mirror)) (tstamp {uid()}))')

    for idx, (hx, hy) in enumerate([(5.0, 5.0), (95.0, 5.0), (5.0, 75.0), (95.0, 75.0)], start=1):
        lines.extend([
            f'  (footprint "BoatA3:M3" (layer "F.Cu") (tstamp {uid()}) (at {hx} {hy})',
            '    (attr through_hole board_only exclude_from_pos_files exclude_from_bom)',
            f'    (fp_text reference "H{idx}" (at 0 -3.2) (layer "F.Fab") (effects (font (size 0.8 0.8) (thickness 0.12))))',
            f'    (fp_text value "M3" (at 0 3.2) (layer "F.Fab") (effects (font (size 0.8 0.8) (thickness 0.12))))',
            f'    (fp_circle (center 0 0) (end 2.8 0) (stroke (width 0.15) (type solid)) (fill none) (layer "F.SilkS"))',
            f'    (pad "" np_thru_hole circle (at 0 0) (size 3.2 3.2) (drill 3.2) (layers "*.Cu" "*.Mask"))',
            '  )',
        ])

    for c in comps:
        x0, y0, x1, y1 = c.courtyard
        lx, ly = c.label_offset
        attr_line = '    (attr through_hole)'
        lines.extend([
            f'  (footprint "BoatA3:{c.ref}" (layer "F.Cu") (tstamp {uid()}) (at {c.x} {c.y})',
            f'    (path "/{symbol_id(c.ref)}")',
            attr_line,
        ])
        label = c.silk_label or c.ref
        ref_layer = "F.SilkS" if label == c.ref else "F.Fab"
        lines.append(
            f'    (fp_text reference "{c.ref}" (at {lx} {ly}) (layer "{ref_layer}") (effects (font (size 0.85 0.85) (thickness 0.15))))'
        )
        if label not in (c.ref, "-"):
            lines.append(
                f'    (fp_text user "{label}" (at {lx} {ly}) (layer "F.SilkS") (effects (font (size 0.85 0.85) (thickness 0.15))))'
            )
        outline_layer = "F.Fab" if c.ref in {"D1", "SW_PWR", "C1", "U_S3_L", "TP4", "F1", "R1", "R2", "C3", "C5", "TP6"} else "F.SilkS"
        lines.extend([
            f'    (fp_text value "{c.value}" (at {(x0+x1)/2:.2f} {y1+1.5:.2f}) (layer "F.Fab") (effects (font (size 0.8 0.8) (thickness 0.12))))',
            f'    (fp_rect (start {x0:.2f} {y0:.2f}) (end {x1:.2f} {y1:.2f}) (stroke (width 0.12) (type solid)) (fill none) (layer "{outline_layer}"))',
        ])
        if c.ref == "C1":
            lines.append('    (fp_circle (center 1.75 0) (end 5.75 0) (stroke (width 0.12) (type solid)) (fill none) (layer "F.SilkS"))')
        if c.ref in ("D_ALM", "D_OK", "BZ1"):
            lines.append('    (fp_text user "+" (at 0 -1.72) (layer "F.SilkS") (effects (font (size 0.8 0.8) (thickness 0.15))))')
        for s_line in c.extra_silk:
            lines.append(s_line)
        for p in c.pads:
            nid = net_id.get(p.net, 0)
            net_clause = f' (net {nid} "/{p.net}")' if nid > 0 else ""
            if c.ref == "J_EC11" and p.net == "GND":
                net_clause += " (zone_connect 2)"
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

    gnd_id = net_id["GND"]
    for zlayer in ("B.Cu", "F.Cu"):
        lines.extend([
            f'  (zone (net {gnd_id}) (net_name "/GND") (layer "{zlayer}") (tstamp {uid()}) (hatch edge 0.5)',
            '    (connect_pads (clearance 0.3))',
            '    (min_thickness 0.25)',
            '    (filled_areas_thickness no)',
            '    (fill yes (thermal_gap 0.28) (thermal_bridge_width 0.4))',
            '    (polygon (pts (xy 0.5 0.5) (xy 99.5 0.5) (xy 99.5 79.5) (xy 0.5 79.5)))',
            '  )',
        ])
    lines.extend([
        f'  (zone (net 0) (net_name "") (layers "F.Cu" "B.Cu") (tstamp {uid()}) (hatch edge 0.5)',
        '    (keepout (tracks not_allowed) (vias not_allowed) (pads allowed) (copperpour not_allowed) (footprints allowed))',
        '    (polygon (pts (xy 41.0 0.2) (xy 62.5 0.2) (xy 62.5 13.2) (xy 41.0 13.2)))',
        '  )',
    ])

    lines.append(')')
    (OUT_DIR / "smart_boat_esp32.kicad_pcb").write_text("\n".join(lines) + "\n", encoding="utf-8")


def write_kicad_sch(comps: List[CompDef]) -> None:
    lines: List[str] = [
        '(kicad_sch (version 20230121) (generator smart_boat_esp32s3_tht_gen)',
        f'  (uuid {symbol_id("sheet")})',
        '  (paper "A3")',
        '  (title_block',
        '    (title "Smart Boat | ESP32-S3 | Option A")',
        '    (date "2026-12-13")',
        '    (rev "v3.0-THT")',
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

    sym_defs = "\n".join(lines[lines.index("  (lib_symbols")+1:]).replace('"BoatLib:', '"')
    (OUT_DIR / "BoatLib.kicad_sym").write_text(
        '(kicad_symbol_lib (version 20220914) (generator smart_boat)\n' + sym_defs + '\n)\n', encoding="utf-8"
    )
    for kind, name, suffix in [("sym", "BoatLib", "kicad_sym"), ("fp", "BoatA3", "pretty")]:
        table = f'({kind}_lib_table\n  (version 7)\n  (lib (name "{name}")(type "KiCad")(uri "${{KIPRJMOD}}/{name}.{suffix}")(options "")(descr "Boat v3"))\n)\n'
        (OUT_DIR / f"{kind}-lib-table").write_text(table, encoding="utf-8")
    lines.append('  )')

    placements: Dict[str, Tuple[float, float]] = {
        "F1": (30.48, 256.54),
        "C7": (86.36, 203.20),
        "C8": (127.00, 203.20),
        "TP1": (182.88, 125.73),
        "TP2": (233.68, 125.73),
        "TP3": (182.88, 144.78),
        "TP4": (233.68, 144.78),
        "TP5": (182.88, 163.83),
        "TP6": (233.68, 163.83),
        "J_BAT": (30.48, 35.56),
        "SW_PWR": (30.48, 53.34),
        "D1": (30.48, 71.12),
        "C1": (30.48, 88.90),
        "U_BUCK": (30.48, 109.22),
        "JP_5V": (30.48, 144.78),
        "C2": (30.48, 162.56),
        "C3": (30.48, 180.34),
        "C4": (30.48, 198.12),
        "J_MOTOR": (30.48, 218.44),
        "U_DRV_L": (86.36, 170.18),
        "U_DRV_R": (127.00, 170.18),
        "R9": (86.36, 223.52),
        "JP_SLP": (127.00, 223.52),
        "J_MENC": (86.36, 35.56),
        "J_EC11": (127.00, 35.56),
        "J_WATER": (86.36, 68.58),
        "J_TEMP": (86.36, 91.44),
        "R12": (127.00, 91.44),
        "R1": (86.36, 114.30),
        "R2": (86.36, 134.62),
        "C5": (127.00, 134.62),
        "J_MPU": (127.00, 60.96),
        "U_S3_L": (182.88, 40.64),
        "U_S3_R": (233.68, 40.64),
        "J_LCD": (292.10, 35.56),
        "U_LVL": (342.90, 35.56),
        "JP_LCD_PWR": (342.90, 81.28),
        "C6": (342.90, 99.06),
        "RV1": (292.10, 96.52),
        "R7": (292.10, 111.76),
        "J_FIN": (292.10, 129.54),
        "J_RUDDER": (342.90, 129.54),
        "R4": (292.10, 147.32),
        "D_OK": (342.90, 147.32),
        "R3": (292.10, 170.18),
        "D_ALM": (342.90, 170.18),
        "R5": (292.10, 193.04),
        "R6": (342.90, 193.04),
        "Q1": (292.10, 218.44),
        "BZ1": (342.90, 218.44),
        "J_BUZZER": (342.90, 236.22),
    }

    for title, tx, ty in [
        ("1. 2S POWER / XL63070", 20.32, 22.86),
        ("2. JGA25-370 / DS18B20 / MPU6050 (THT)", 83.82, 22.86),
        ("3. YD-ESP32-S3-N16R8 (44-PIN THT)", 177.8, 22.86),
        ("4. LCD12864 (DIP-14 74AHCT125) / SERVOS / ALARM (TO-92)", 287.02, 22.86),
    ]:
        lines.append(f'  (text "{title}" (at {tx} {ty} 0) (effects (font (size 1.65 1.65) bold) (justify left)) (uuid {uid()}))')

    for i, note in enumerate([
        "F1: INSULATED INLINE FUSE REQUIRED",
        "USB: REMOVE JP_5V AND JP_SLP",
        "LCD 5V: U_LVL FITTED / BRIDGES OPEN",
        "LCD 3V3: OMIT U_LVL / LINK 2-3, 5-6, 8-9, 11-12",
        "MOTOR: USE ONE OF J_MOTOR / J_MENC",
        "SERVOS: 1 GND / 2 +5V / 3 PWM",
    ]):
        lines.append(f'  (text "{note}" (at 178 {190+i*6} 0) (effects (font (size 1.25 1.25)) (justify left)) (uuid {uid()}))')
    for c in comps:
        sx, sy = placements[c.ref]
        n = len(c.pads)
        sym_name = f"BoatLib:BLK_{n}P"
        lines.extend([
            f'  (symbol (lib_id "{sym_name}") (at {sx:.2f} {sy:.2f} 0) (unit 1) (in_bom yes) (on_board yes) (uuid {symbol_id(c.ref)})',
            f'    (property "Reference" "{c.ref}" (at {sx:.2f} {sy - 5.08:.2f} 0) (effects (font (size 1.27 1.27))))',
            f'    (property "Value" "{c.value}" (at {sx:.2f} {sy + n * 2.54 + 2.54:.2f} 0) (effects (font (size 1.27 1.27))))',
            f'    (property "Footprint" "BoatA3:{c.ref}" (at {sx:.2f} {sy:.2f} 0) (effects (font (size 1.0 1.0)) hide))',
            '  )',
        ])
        for i, p in enumerate(c.pads):
            px = sx + 7.62
            py = sy + i * 2.54
            if p.net:
                lines.append(f'  (wire (pts (xy {px:.2f} {py:.2f}) (xy {px + 2.54:.2f} {py:.2f})) (stroke (width 0.1524) (type default)) (uuid {uid()}))')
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
    if failed:
        raise RuntimeError(f"Unrouted nets: {failed}")
    write_kicad_pro()
    write_kicad_sch(comps)
    write_kicad_pcb(comps, tracks, vias)
    write_bom([c for c in comps if not c.ref.startswith("TP")])
    print(f"Option A v3.0: {len(comps)-6} THT + 6 test points, {len(tracks)} segments, {len(vias)} vias.")


if __name__ == "__main__":
    main()
