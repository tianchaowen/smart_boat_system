# 智能小船载板 • 方案 B v3.0 贴片与直插混装（归档）

此目录仅用于复现 v3.0。新制板请查看 [方案 B v3.1](../../../esp32_carrier_pcb_v31_smt/README.md)，两版的工程、生产文件和清单须分别使用。

ESP32-S3-N16R8 双 Type-C 44 针开发板，双层 100 × 80 mm，板厚按 1.6 mm 验算。四个 Ø3.2 mm 非金属化孔，中心距 90 × 70 mm。保留原固件引脚和原模块排距。方案 A 单独保留。

先看 [1:1 安装及走线图](smart_boat_esp32_smt_pcb.pdf) 和 [原理图](smart_boat_esp32_smt_sch.pdf)。装船参见 [v3 船壳](../../../boat_hull_3d/README.md)。

## 交付及验证

| 文件 | 用法 |
|---|---|
| [Gerber 压缩包](smart_boat_esp32_smt_jlcpcb_gerber.zip) | 8 个图层和 PTH、NPTH 两份钻孔，共 10 个文件。制板只上传这个压缩包 |
| [贴片 BOM](JLCPCB_BOM.csv) 和 [坐标 CPL](JLCPCB_CPL.csv) | 默认 5 V 屏，顶面 10 组共 17 颗，含 U_LVL |
| [手焊清单](THT_HAND_SOLDER_BOM.csv) | 28 个位置，含选装件。另备模块、线束、开关、合适的带线保险座与保险丝 |
| [KiCad 工程](smart_boat_esp32_smt.kicad_pro) | 使用 KiCad 9，保留同目录 BoatV3.pretty、BoatLib.kicad_sym 和两个库表 |

KiCad 9.0.7 重灌双层地铜后，DRC、未连接、原理图与 PCB 一致性、ERC 均为 0 项。符号主要按连接器建模，ERC 无法确认模块内部电路。核对过 47 个钢网开口的中心、17 个贴片位号、218 个金属化孔（含过孔）和 4 个安装孔。没有做实物、带载、温升或工厂在线预览测试。

| 对比 v2.3-SMT | 原板 | v3.0 |
|---|---:|---:|
| U_BUCK → J_FIN | 132.28 mm | 20.28 mm |
| U_BUCK → J_RUDDER | 118.28 mm | 14.28 mm |
| C1 正端 → U_DRV_L 的 VM | 54.00 mm | 11.25 mm |
| 过孔 | 71 | 61 |

按板文件同网走线端点的平面中心线累计，未计孔壁长度。两路舵机在模块旁共用一段 1.0 mm 供电干线，电源仍共用同一块 XL63070。移近 C1，增加 VM 旁路 C7（100 nF）和舵机局部 C8（470 µF / 16 V）。在间距允许的普通转角做了 45° 倒角，保留焊盘入口、分叉及局部受限转角。新增 TP1 至 TP6。对比原有器件逐脚网络，仅 SW_PWR 第 1 脚因串入 F1 改接 VBAT_FUSED。

## 下单前检查

1. 用 A4 实际大小打印安装图，量 100 mm 标尺。实测 ESP32 双排 22 针跨距 25.40 mm，DRV8833 双排 8 针跨距 15.24 mm。逐针核对 VM、GND、输入和输出，尤其是模块的并桥方向、休眠脚及板载上拉。相同外形不能保证同脚序。J_MENC 用 2.54 mm 排针，锁扣转接放在线束端，2.50 mm XH 座需另核孔距和边界。
2. XL63070 按 30 × 16 mm、左右孔中心距 26.82 mm 布置，左侧 VIN、右侧 VOUT、下方两组 GND。模块离板安装，单独选 5 V 档并实测。C1、C2、C8 选直径不超过 8 mm、脚距 3.5 mm 的电解，长脚接左侧方焊盘。角落使用绝缘垫片。
3. 工厂贴片预览以元件面天线向上为准。[D1](https://jlcpcb.com/partdetail/C8678) 阴极条朝下，[Q1](https://jlcpcb.com/partdetail/7216-S9013_J3_RANGE_200_350/C6749) 单脚朝上，[U_LVL](https://jlcpcb.com/partdetail/TexasInstruments-SN74AHCT125DR/C155176) 1 脚在左下。确认平台正确识别带下划线的位号及负 Y 坐标，库存、旋转和报价以平台为准。
4. **屏幕供电互斥**。5 V ST7920 屏安装 SN74AHCT125DR，JP_LCD_PWR 短接 1–2，芯片腹部四对旁路全部断开。只有确认屏幕供电和逻辑均为 3.3 V 才可从 BOM 与 CPL 同时移除 U_LVL，短接 JP_LCD_PWR 的 2–3，再分别桥接 U_LVL 的 2–3、5–6、8–9、11–12。不要在装芯片时焊桥。暂不装屏可将屏幕跳帽留空。

## 电源与首次调试

- 仅按 2S 锂电设计，最高 8.4 V。J_BAT 正极 → F1 → SW_PWR → D1 → VM 和 U_BUCK 输入。F1 两孔间距 5.08 mm、孔径 1.4 mm，焊接外置绝缘保险座的两个引线端，用船内扎带耳固定。**F1 空置会断电，不要用导线跨接。** SW_PWR 和 F1 均经过总电流，开关和导线须有相应直流额定值。按实测起动电流、负载和最弱器件选择保险丝的额定电流及时间特性。F1 不能替代电池保护板。
- [TI DRV8833](https://www.ti.com/product/DRV8833) 的可用电流取决于封装、散热和模块布线。电机直接取 VM，6 V 版本需确认能否承受满电电压。2S 不适用的电机须重新选型或独立稳压。整板还受 SS34、开关、接插件和升降压模块限制。若商品页的 6 V、15 W 同属所购电机，按输入功率已约 2.5 A，确认负载和启动电流前不要接入整船满载。
- 先断开电池、USB、电机和舵机，拔下 JP_5V、JP_SLP。断电查极性、各电源对地短路和 F1 通断。未插主控时用限流电源模拟 2S，黑表笔接 TP4，量 TP1（保护后 VM）、TP2（5 V）、TP6（约 VM × 2.2 / 12.2）。断电后插模块。
- USB 独立调试时断开电池，JP_5V 和 JP_SLP 保持拔下。正常电池运行前断开 USB，断电插 JP_5V，再检查 TP3（3.3 V）、TP5（驱动休眠脚）。拔下 JP_SLP 后必须实测 TP5 为低，若模块自带强上拉，先断开电机排查。空载确认停机指令和启动状态后再断电插 JP_SLP，拆桨试转。逐个接舵机，观察 TP2 压降与复位情况。
- J_FIN 和 J_RUDDER 左至右均为 GND、5 V、PWM。MH-FMD 接 J_BUZZER 的 GND、I/O、5 V，Q1 做反相，使用模块时可不装 BZ1。两线电机接 J_MOTOR。六线接口 J_MENC 为 M+、3.3 V、A、B、GND、M−，须核实编码器供电及信号电平。两个电机口共用同一输出，只选一个。J_WATER 为模拟电位器。

## 复现

在工程副本执行 python generate_pcb_smt.py（依赖 Shapely 2），再用 KiCad 9 自带 Python 执行 fill_board.py 生成封装库并灌铜。生成器会覆盖工程、BOM 和 CPL。用 kicad-cli pcb drc --all-track-errors --schematic-parity 和 sch erc 检查后，重新导出制板层、钻孔与 PDF。脚本不自动更新压缩包或 PDF，改版后切勿混用旧文件。
