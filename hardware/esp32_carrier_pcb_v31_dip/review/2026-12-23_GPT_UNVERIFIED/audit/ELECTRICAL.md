# Boat V3.1 DIP · 供电、电流与固件复核

**暂不接动力负载，不可按下列示例定保险丝或整机额定电流。** [主报告](AUDIT.md) · [孔位和网络](NETS.md) · [物料证据](PARTS.md) · [回流分区](GEOMETRY.md)

![按网络绘制的供电路径](POWER.svg)

## 1　先核接线与电源互斥

- 电池为 2S，标称 7.4 V、满电 8.4 V。J_BAT.1 正极 → VBAT_RAW → F1.2 → F1.1 → VBAT_FUSED → SW_PWR.1 → 外置开关 → SW_PWR.2 → VBAT → D1.1 A → D1.2 K → VBAT_PROT。J_BAT.2 为 GND。电机“额定电压”绝不能用来替换载板供电电压。**不要把 12 V 接到本板 VM。**
- 保护后电源直接去 U_DRV_L.1、U_BUCK.1/.2、C1.1、C7.1、R1.1 和 TP1。开关和 D1 承担同一上游路径的总输入，并非仅逻辑电流。保险丝前段也要有线束/电池包短路保护。D1 仅按串联极性分析，不把它当稳压、浪涌吸收、电源隔离全保护或欠压切断。
- U_BUCK 左上 1/2 输入、左下 3/4 地、右上 5/6 为 +5V_BUCK、右下 7/8 地。实物只允许确认的一档 5 V。自备 XL63070 商品资料写最大 2 A，未提供 2S 全范围下的持续、散热和阶跃数据。[TI TPS63070](https://www.ti.com/lit/ds/symlink/tps63070.pdf)是芯片参考，不能证明板上一定用该芯片，也不能把开关电流当模块允许输出。
- JP1 从元件面**左至右为 3、2、1**。1–2 取 BUCK，2–3 取 J1 的独立 5 V UBEC。J1.1 正、J1.2 地，J1 只接外部稳压器低压输出，UBEC 输入与其保护在外部。JP1 一次仅允许一只短路帽，断电换档。开路时 SERVO_5V 无设计供电。C8 只在舵机侧。独立模式仍共地，不能消除地弹。
- JP_5V.1 为 BUCK、.2 为 ESP 5 V。JP_SLP.1 为 GPIO16、.2 为驱动使能，R9 在驱动侧下拉。JP_SLP 不是断电开关，模块自身上拉可能改变电平。复核断开时 TP5、主控复位、固件崩溃和断电的实际状态，不以软件急停代替物理断电。
- J_FIN 与 J_RUDDER 1/2/3 均为 GND、SERVO_5V、PWM。切勿把两路 5 V 输出并在一起。使用 USB 前断开外部电源和 JP_5V，核对开发板防倒灌电路。不要仅凭拔帽认为所有供电都隔离。未上电的 MCU 仍可能经 TP6、信号脚或外部模块被反供。参考[乐鑫开发板供电选择](https://docs.espressif.com/projects/esp-dev-kits/en/latest/esp32s3/esp-dev-kits-en-master-esp32s3.pdf#page=14)，本机双 Type-C 克隆板必须看实物电路。
- J_MOTOR 是两端 H 桥输出。J_MENC.1/.6 也是同一对动力线。一个电机只用一套动力连接，不把任一端接地、不把两个接口当成两路独立驱动。

## 2　哪些载流量还没有结论

### 直流铜阻估计

按 20 °C、均匀 35 µm 外层铜、ρ≈1.724×10⁻⁸ Ω·m 的计算假设，R ≈ 0.493 × 长度 / 线宽（mΩ），ΔV = I·R，热耗用 I_rms²R。几何长度来自 DSN，转角、焊盘、孔壁、跳帽、插座、开关、线束、GND、器件内阻另算。下表为正向铜箔局部估算。参考[TI 铜箔电阻说明](https://www.ti.com/lit/an/slua236/slua236.pdf)，最终以实际铜厚和温度修正。

| 区段 | 线宽与近似中心线长，mm | 约 mΩ | 解释 |
| --- | --- | ---: | --- |
| J_BAT.1 → F1.2 | 1.30 × 11.34 | 4.30 | 电池总电流 |
| F1.1 → SW_PWR.1 | 1.30 × 7.01 | 2.66 | 不含熔体和座 |
| SW_PWR.2 → D1.1 | 1.30 × 4.58 + 1.50 × 5.75 | 3.62 | 不含开关触点 |
| D1.2 → U_BUCK 输入附近 | 1.50 × 21.51 + 1.30 × 45.39 | 24.26 | BUCK 和 VM 共用，经过较长底层干线 |
| U_BUCK.2 附近 → U_DRV_L.1 | 1.30 × 31.53 | 11.95 | 经过 U_BUCK.2/.1 两个通孔和 C7.1 附近，复查孔壁及焊盘连接 |
| U_BUCK.5 → JP1.1 | 0.85 × 17.37 | 10.07 | 共用 BUCK 时是舵机上游，不能只看后级 1.30 |
| J1.1 → JP1.3 | 1.20 × 7.91 | 3.25 | 独立供电替代路径 |
| JP1.2 → 两舵机与 C8 | 1.30 × 13.66 | 全网合计 5.18 | 有分支，不能全部按总电流串联 |
| U_BUCK.6 → BZ1.1 → JP_5V.1 | 0.85 × 69.24 | 40.12 | 含分支抽头，之后还有 LCD 支路 |
| JP_5V.2 → U_S3_L.21 | 0.65 × 35.83 | 27.15 | 另加跳帽、针座和地回流 |
| 两条 MOT 输出 | 1.20 × 66.96 / 68.78 | 全网合计约 27.48 / 28.23 | 各有 J_MOTOR 与 J_MENC 分支和并桥段。不能把所有长度都当成同一路负载回路。 |

前四段铜阻合计约 34.84 mΩ。**只举算例**，若通过 2 A，铜压降约 69.7 mV、耗散约 0.139 W，未含 D1、回流和接插件。宽度若偏小 20%，同厚度同温度的铜阻约增 25%。这些数不能折算为允许电流。+5V_BUCK 上另有 0.24 mm 长支路、0.254 mm 局部线及换层孔，服务 LCD 逻辑、U_LVL、C6 等。LCD 背光由 R7 分支供给，要单独测 19 脚电流。

### 电源和保险丝决策

1. 采集同一时基的 I_M（驱动 VM 输入）、I_logic、I_S1、I_S2。共用模式 I_5 = I_logic + I_S1 + I_S2。按用户暂估双舵机同时 2 A，只要逻辑也取电就超出模块宣传的 2 A 上限。**在量到余量前不批准共用模式满载。** 如有已确认的外部 UBEC，可先作为分离验证方案，确认其 5 V、峰值、连接器和线束均满足负载。无该模块时先做不带舵机的逻辑测试。
2. 估算 I_电池 ≈ I_VM + 5·I_5/(η·V_PROT) + 其他输入支路。若 UBEC 也从同一电池供电，加上其输入电流，并按实际接入点判断是否流经 F1、SW_PWR、D1。不能把电机绕组电流与 BUCK 输出电流简单相加。低电压、冷启动、同时动作、制动回灌、堵转保护触发应分别记录。
3. [D1 C2476 第 1 页](https://datasheet.lcsc.com/datasheet/pdf/3715b18ce4342c749c06d9dce77fbf5a.pdf?productCode=C2476) 的 3 A 平均整流额定有 9.5 mm 引线长、引线温度 95 °C 等条件。厂商还注明电容性负载电流降额 20%。本板是含储能电容的混合负载，不能简单把 2.4 A 当成可用额定。3 A、0.525 V 对应约 1.58 W 量级示例。实际按平均 v(t)·i(t) 和热稳态核对。不能据此将全链定为 3 A。关注串联二极管阻断回送时的 VM 上冲。[DRV8833 第 9.1 节](https://www.ti.com/lit/ds/symlink/drv8833.pdf#page=14)要求按本地储能、线阻与负载确认。测 VM 请用驱动旁的地，目标覆盖实际工作范围，正常运行不得以绝对最大额定作为余量。
4. SW_PWR 使用 2P 排针，另核母端、导线截面/长度、焊点、接触电阻、插拔、开关直流感性负载分断能力。J_BAT、J_MOTOR、J_MENC 不能互借额定值。实测每一对触点的压降并计算 I²R 或 I·ΔV，检查稳定温度以及壳体、线材、焊点和手可触及表面。
5. F1 目前 P3.50、孔 1.40、垫 2.60，只是接线点。外置座固定与拉力释放要落实。熔体按直流额定电压、最大可分断直流电流、环境温度、导线与端子最弱环节、正常最大持续负载、启动脉冲 ∫i²dt、重复冲击疲劳及时间电流曲线配合。验证正常冲击不误断、故障能在导线或连接器损伤前切断。仅靠 BMS 或驱动过流保护不能代替此判断。参照 [Littelfuse Fuseology](https://www.littelfuse.com/assetdocs/fuseology-selection-guide?assetguid=d812dff2-1c47-4dc3-bce7-07a4001ddc32)。暂无足够数据指定安培数，禁止短接和人为短路锂电池。
6. 优先用厂家给出的同 SKU 堵转数据或有保护的限流台架记录启动与受控负载波形。禁止用电池硬堵电机。停止条件包括异常电流、VM/5 V/3V3 超出器件工作范围、发热快速上升、掉压复位、异常动作、异味或保护反复触发。故障排除前不加大保险丝。

## 3　电阻及蜂鸣器

计算以 BUCK 5.00 V、GPIO 3.30 V、TP1≤8.40 V 为示例上界，不覆盖过压、注入、制动尖峰或错接。各电阻按 ±1% 假设。1/8 W 暂用 50% 即 62.5 mW 作为设计筛选，若实际厂商降额更低，采用更严的限制。直流电压驱动最坏 P=V²/Rmin，脉冲用 V_rms，短脉冲另查过载曲线。临界电压为 √(0.0625·Rmin)。

| 位号 | 板上连接与假设 | 功耗上界或估计 | 50% 时电阻两端临界电压 |
| --- | --- | --- | --- |
| R1 10 kΩ / R2 2.2 kΩ | TP1 → R1 → TP6 → R2 → GND，忽略 ADC 漏电。分别用 V²·Ri/(R1+R2)² 对公差取极值 | 8.4 V 时分别约 4.79 / 1.07 mW。若单只跨全 8.4 V，约 7.13 / 32.40 mW，分压故障仍可损伤 ADC | 24.87 / 11.67 V |
| R3、R4 470 Ω | GPIO2/1 → 470 → LED → 地，V_R=max(0,V_GPIO−Vf)。保守取 Vf=0 | 各 ≤23.41 mW。红绿灯分别查亮度，绿灯低电流需看实物 | 5.39 V |
| R5 1 kΩ | GPIO14 → R5 → Q1 基极，按基极钳到地计算上界 | ≤11.00 mW | 7.87 V |
| R6 10 kΩ | BUZZER_CTRL 对地，位于 R5 的 MCU 端 | ≤1.10 mW | 24.87 V |
| R9 10 kΩ | DRV_SLP 对地。示例假定没有模块额外强拉高 | ≤1.10 mW。若外部上拉改变电压，按 TP5 实测重算，并先核 3.3 V GPIO 安全 | 24.87 V |
| R12 4.7 kΩ | 3V3 → DQ，低电平按持续 0 V | ≤2.35 mW | 17.05 V |

**R7 先保留 47 Ω / 0.25 W。** +5V_BUCK → R7 → J_LCD.19 BLA，20 为 GND。先断电测实物电阻或确认容差。断开屏与控制器，在背光 19/20、R10 两端及 A/K 之间双向测低阻连接和二极管方向，排除并联支路。照片标记 240 通常表示 24 Ω，不足以证明串联。未追清时不计入限流。

- 限流供电，测 R7 两端压差。直流 I=V_R/R，P=V_R²/R。PWM 时用真有效值或对 v²/R 求时间平均，不能平方平均电压。电流表只能串联，不能跨电源。亮度以固定环境、视角、曝光或照度计比较并记录可读性。
- 以 0.125 W 初筛，47 Ω 标称约 2.42 V / 51.6 mA。若只知 ±1%，按电压判定上限约 2.41 V（Rmin），按电流判定约 51.3 mA（Rmax）。70 °C 以上按[双羽第 7 页](https://datasheet.lcsc.com/datasheet/pdf/6afde8a9a6190c506125897b071dafcc.pdf?productCode=C274462#page=7)继续降额。背光短路且 R7 承受整 5 V 时标称约 0.532 W，最小阻值约 0.537 W，超额，应停止，禁止用短路实测。
- Q1 的 1/2/3 为 E/B/C。若 V_GPIO=3.3、V_BE≈0.8，则 R5 给约 2.5 mA 基流，R6 另取约 0.33 mA。以 [HYT-1205 IC](https://datasheet.lcsc.com/datasheet/pdf/718ebbdabbe87ec6d7d7ad79d3ea5685.pdf?productCode=C7544833) 平均最大 30 mA 估，强迫 β 约 12，仍需测 V_CE、集电极峰值、关断尖峰与供电纹波，尤其是磁式负载。J_BUZZER 不装，不推定可扩展未知负载。

## 4　固件不随板名自动匹配

- 本机未验证固件草稿（仅作交叉检查，未上传源码）第 58–60、885–899、1170–1171 行仍按 10 kΩ / 1.8 kΩ 和旧水位 ADC 路径运行。本工作版 10 kΩ / 2.2 kΩ 应为 5.54545 倍。旧 6.55556 倍将 TP1 读数放大约 18.21%，真实 TP1=7.40 V 可显示约 8.75 V。草稿还保留无电池模拟读数，不能据此判断保护有效。没有证据证明实际主控已烧录此文件。
- 独立硬件分支从 main 建立，比较基准是另一个提交 [v31.h 第 4–23 行](https://github.com/tianchaowen/smart_boat_system/blob/6ff1f2d65c72dda7e35befec59357b5d436b0e35/firmware/ship_mcu_controller_v31_dip/v31.h#L4-L23) 和 [V3.1 DIP 主程序](https://github.com/tianchaowen/smart_boat_system/blob/6ff1f2d65c72dda7e35befec59357b5d436b0e35/firmware/ship_mcu_controller_v31_dip/ship_mcu_controller_v31_dip.ino#L73-L93)。分压常数与本板标称值相符，但 V31_SPLIT_EC11 默认 0。本板 EC11 独立接 GPIO10/11，电机编码器为 GPIO42/41。**编译时置 V31_SPLIT_EC11=1**，核日志 water_source=ec11，J_WATER 不装时不得把悬空 ADC4 当水位。保留 A6 不动，本次未改、未编译、未烧录固件。
- [代码第 375–381 行](https://github.com/tianchaowen/smart_boat_system/blob/6ff1f2d65c72dda7e35befec59357b5d436b0e35/firmware/ship_mcu_controller_v31_dip/ship_mcu_controller_v31_dip.ino#L375-L381)仅累计脉冲，[中断配置](https://github.com/tianchaowen/smart_boat_system/blob/6ff1f2d65c72dda7e35befec59357b5d436b0e35/firmware/ship_mcu_controller_v31_dip/ship_mcu_controller_v31_dip.ino#L1176-L1186)仅对电机 A 上升沿计数。GPIO41 虽接入，当前逻辑不能提供方向反馈。按实际 MG310 编码器形式和减速比测每输出轴一圈的 A 上升沿数，330 只是占位。若需有符号转速，须另行核相序、方向和解码倍率。
- V31 代码保护区间是 6.8 ≤ TP1 < 8.6 V，见[使能条件](https://github.com/tianchaowen/smart_boat_system/blob/6ff1f2d65c72dda7e35befec59357b5d436b0e35/firmware/ship_mcu_controller_v31_dip/ship_mcu_controller_v31_dip.ino#L750-L764)。测的是 D1 后电压。电池 7.4 V 时若开关、线、D1 等损失合计 0.6 V，已到下界，须动态检查误停与迟滞，不能放宽阈值掩盖掉压。nSLEEP 拉高后代码紧接输出 PWM，按 [TI 第 7 页 tWAKE](https://www.ti.com/lit/ds/symlink/drv8833.pdf#page=7) 上限 1 ms 验首脉冲，必要时只在睡眠转运行时增加等待。
- TP6 理想值为 TP1 × 2.2/12.2。TP1=8.4 V 理想约 1.515 V，电阻各 ±1% 时约 1.490–1.540 V。实测 TP1/TP6 与 ADC 校准输出，并在两舵机动作、驱动起停时同时看 R2.2 与 MCU 地的差分电压。参考[ESP32 ADC 接口](https://docs.espressif.com/projects/arduino-esp32/en/latest/api/adc.html)，测量值需按实板校准。不能仅靠此阈值取代 2S 电池保护。

### 实验时避免两个误判

- **显示值不能证明没有瞬态。** R1 ∥ R2 ≈ 1.803 kΩ，C5 为 100 nF。忽略 ADC 内部采样负载和源阻抗时，模拟滤波时间常数约 180 µs，截止频率约 883 Hz。[主循环](https://github.com/tianchaowen/smart_boat_system/blob/6ff1f2d65c72dda7e35befec59357b5d436b0e35/firmware/ship_mcu_controller_v31_dip/ship_mcu_controller_v31_dip.ino#L1237-L1246)按[名义 50 ms 周期](https://github.com/tianchaowen/smart_boat_system/blob/6ff1f2d65c72dda7e35befec59357b5d436b0e35/firmware/ship_mcu_controller_v31_dip/ship_mcu_controller_v31_dip.ino#L117)读取传感器，[分压采样](https://github.com/tianchaowen/smart_boat_system/blob/6ff1f2d65c72dda7e35befec59357b5d436b0e35/firmware/ship_mcu_controller_v31_dip/ship_mcu_controller_v31_dip.ino#L872-L884)取 8 次平均。短时间的 VM 上冲、5 V 掉压或参考地漂移可能完全不出现在报告值里。同步捕获 J_BAT、TP1、驱动 VM、舵机端 5 V 和主控 3V3 相对各自近端地的波形，测量仪器的参考端不能破坏原回路。
- **急停时舵机仍可能动作。** [初始化](https://github.com/tianchaowen/smart_boat_system/blob/6ff1f2d65c72dda7e35befec59357b5d436b0e35/firmware/ship_mcu_controller_v31_dip/ship_mcu_controller_v31_dip.ino#L1140-L1149)和[急停分支及输出](https://github.com/tianchaowen/smart_boat_system/blob/6ff1f2d65c72dda7e35befec59357b5d436b0e35/firmware/ship_mcu_controller_v31_dip/ship_mcu_controller_v31_dip.ino#L1244-L1277)均会给两路舵机下发回中或角度指令，驱动休眠不切断 SERVO_5V。把上电、两舵机同时回中和急停也列入 5 V 冲击工况。先在安全条件下脱开连杆确定中位和行程，再测受控负载。实测 A/B 相位与水位方向，确认不串信号。
