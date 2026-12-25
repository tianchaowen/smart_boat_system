# Boat V3.1 DIP · 装配、插座与功能针序

**未实插。不得按本表直接插电试方向。** [主报告](AUDIT.md) · [全孔位](NETS.md) · [物料图纸](PARTS.md) · [电源与固件](ELECTRICAL.md)

依据 [IPC-356A](https://github.com/tianchaowen/smart_boat_system/blob/244bff264dac3ff1870c2277b04d35b5f98bebc8/hardware/esp32_carrier_pcb_v31_dip/review/2026-12-23_GPT_UNVERIFIED/IPC_PCB1_BoatV31_DIP_GPT_Working_UNVERIFIED_2026-12-23.356a)、[PCB 网表](https://github.com/tianchaowen/smart_boat_system/blob/244bff264dac3ff1870c2277b04d35b5f98bebc8/hardware/esp32_carrier_pcb_v31_dip/review/2026-12-23_GPT_UNVERIFIED/BoatGPT_PCB_UNVERIFIED.net)、[附件装配图](https://github.com/tianchaowen/smart_boat_system/blob/244bff264dac3ff1870c2277b04d35b5f98bebc8/hardware/esp32_carrier_pcb_v31_dip/review/2026-12-23_GPT_UNVERIFIED/BoatV31_TopAssembly_SCALE_UNVERIFIED.pdf)、[同版重导图](https://github.com/tianchaowen/smart_boat_system/blob/244bff264dac3ff1870c2277b04d35b5f98bebc8/hardware/esp32_carrier_pcb_v31_dip/review/2026-12-23_GPT_UNVERIFIED/PCB_PCB1_2026-12-23.pdf) 和用户提供的实物照、商品尺寸图。照片未随公开报告上传。**视角为载板元件面，左上 (0,0)，X 向右，Y 向下，单位 mm。** 计算均为平面投影预检。以下候选位置未写入工程，不能把商品图或投影间距当作实测配合。

## 1　ESP32-S3 双 Type-C 开发板

载板左 x=39.00、右 x=64.40，排距 25.40，每排 22 孔，步距 2.54，首末 53.34。照片和供货引脚图采用天线向上、USB 向下的正面视角。数字为 GPIO，N/C 只表示载板未连。排母 1 脚在上方。对照时先找左上两枚 3V3、右上 GND、左下倒数第二枚 5V，再校验其余脚。

| 序号 | Y | 左标记 | U_S3_L 网络 | 右标记 | U_S3_R 网络 |
| --- | --- | --- | --- | --- | --- |
| 1 | 15 | 3V3 | +3V3 | GND | GND |
| 2 | 17.54 | 3V3 | +3V3 | 43 / TX | N/C |
| 3 | 20.08 | RST | N/C | 44 / RX | N/C |
| 4 | 22.62 | 4 | WATER_ADC | 1 | LED_OK |
| 5 | 25.16 | 5 | VOLT_ADC | 2 | LED_ALARM |
| 6 | 27.7 | 6 | DRV_IN1 | 42 | ENC_A |
| 7 | 30.24 | 7 | DRV_IN2 | 41 | ENC_B |
| 8 | 32.78 | 15 | TEMP_DQ | 40 | LCD_CS_3V |
| 9 | 35.32 | 16 | DRV_SLP_MCU | 39 | LCD_SID_3V |
| 10 | 37.86 | 17 | SERVO_PWM | 38 | LCD_SCLK_3V |
| 11 | 40.4 | 18 | FIN_PWM | 37 | N/C |
| 12 | 42.94 | 8 | I2C_SDA | 36 | N/C |
| 13 | 45.48 | 3 | N/C | 35 | N/C |
| 14 | 48.02 | 46 | N/C | 0 | N/C |
| 15 | 50.56 | 9 | I2C_SCL | 45 | N/C |
| 16 | 53.1 | 10 | EC11_A | 48 | N/C |
| 17 | 55.64 | 11 | EC11_B | 47 | N/C |
| 18 | 58.18 | 12 | N/C | 21 | LCD_RST_3V |
| 19 | 60.72 | 13 | N/C | 20 | N/C |
| 20 | 63.26 | 14 | BUZZER_CTRL | 19 | N/C |
| 21 | 65.8 | 5V | +5V_ESP | GND | GND |
| 22 | 68.34 | GND | GND | GND | GND |

- 与 [V3.1 DIP 参考固件](https://github.com/tianchaowen/smart_boat_system/blob/6ff1f2d65c72dda7e35befec59357b5d436b0e35/firmware/ship_mcu_controller_v31_dip/ship_mcu_controller_v31_dip.ino#L73-L93) 声明作静态对位，主用 GPIO 分配相符。N16R8 的 35–37、USB 19/20、板载灯 48、启动相关 0/3/45/46 没有接载板外设。固件仍有水位输入选择和分压版本差异，详见[电气复核第 4 节](ELECTRICAL.md)。未验证实机固件、板载跳接状态或 USB 供电路径。
- 断电量同排首末针、左右针中心距、针长、针歪斜及两排平行度。量天线相对首针的投影，另量双 USB 外壳及插头相对末针的 Y 和离载板顶面的 Z。插两条实际线再检查 D1、上盖、手指可达性，不以能插排针代替能插线。
- 在 x=51.7 处双层地铜边界相差约 4.32。叠加本体后检查天线下方两面铜、线、过孔及周围结构。见[地铜分析](GEOMETRY.md)和[乐鑫射频布局指南](https://docs.espressif.com/projects/esp-hardware-design-guidelines/zh_CN/latest/esp32s3/pcb-layout-design.html)。本板是开发板载板，模组指南不能直接证明开发板净空是否足够。

## 2　DRV8833 并桥与稳压模块

**第一项应先核对模块镜像。** 用户给出的红板商图显示排针背面，左上 NC，右上 VM。仅当它确为背面且围绕竖轴翻转到元件面时，载板才应得到下表。图中文字同时写了 VCC、PWMA/PWMB，与图示 NC 不一致。“STBY”也只是商图标注。若拿到 TB6612 或引脚变体，立即停止，不能按同形状替换。

下面数字为 [TI DRV8833 Rev.E 第 3–4 页](https://www.ti.com/lit/ds/symlink/drv8833.pdf#page=3) **PW / PWP 16 脚顶视图的芯片脚号**，不适用于 RTY 或其他芯片。模块座孔号单列。先把驱动板从载板拔下，断开电源及电机，识别芯片一脚和封装，再核对照片、导通和阻值。经过串阻、上下拉或其他器件的路径需要结合模块原理图判断，不能只听蜂鸣档。

| 排内号 | 左列网络 | 左列应接模块脚 | 右列网络 | 右列应接模块脚 |
| --- | --- | --- | --- | --- |
| 1 | VBAT_PROT | VM → 12 | N/C | NC |
| 2 | N/C | NC | DRV_IN2 | AIN2 → 15 |
| 3 | GND | GND → 11 | DRV_IN1 | AIN1 → 16 |
| 4 | MOT_A+ | AO1 → 2 | DRV_SLP | STBY → nSLEEP 1 |
| 5 | MOT_A- | AO2 → 4 | DRV_IN1 | BIN1 → 9 |
| 6 | MOT_A- | BO2 → 5 | DRV_IN2 | BIN2 → 10 |
| 7 | MOT_A+ | BO1 → 7 | N/C | NC |
| 8 | GND | GND → 11 | GND | GND → 11 |

- 载板左列 x=10.001、右列 25.240，针 1 的 y≈30.50，针 8 的 y≈48.28。两排中心 15.239，商图写 14.6 且注明手测误差 0.5–1.0。差约 0.64 需要量实物，不能靠扳弯两排针吸收。测两端和中间三个排距、同侧首末 17.78，并核实模块尺寸和针列是否居中。
- 已查到载板 L4/L7 同 MOT_A+，L5/L6 同 MOT_A−，R3/R5 同 IN1，R2/R6 同 IN2。正确模块上对应 [TI 第 12 页图 7](https://www.ti.com/lit/ds/symlink/drv8833.pdf#page=12) 的并桥方式。任何一桥极性反配都可能引起输出对打。确认 NC、地、VM、nSLEEP、两桥输入与输出，确认芯片 3 和 6 的电流采样接法、旁路电容及故障脚 8 去向。未确认前不通电。
- [TI 规格](https://www.ti.com/lit/ds/symlink/drv8833.pdf#page=1)给出 VM 工作 2.7–10.8 V。并桥电流随芯片封装不同，PW 为 1 A RMS，PWP/RTY 为 3 A RMS，峰值另有条件，不能作为实际模块持续额定。核 PWM、限流、温升和布铜。若接口直通芯片，[nSLEEP 低≤0.5 V、高≥2.5 V，唤醒最多 1 ms](https://www.ti.com/lit/ds/symlink/drv8833.pdf#page=6)。检查 JP_SLP 断开和复位时的 TP5，确认驱动确实休眠。不得试接 5 V 到 ESP32 的 GPIO16。
- U_BUCK 为自备 XL63070 5 V 模块。左排 x=7.50，右排 34.32，各列 y=51.80、54.34、61.96、64.50。左上两孔 VIN、左下两孔地、右上两孔 VOUT、右下两孔地。载板排距 26.82，组内 2.54，组间 7.62。商图约 30×16、26.82、2.54、7.63。标称几何接近，实物的焊盘位置、引脚根部、底部金属避让和输出档仍待检查。用限流源在板外确认单选 5 V 档的极性和输出。
- 假设驱动板 18.1×21.1 且相对针阵列居中，其投影 x≈8.57–26.67、y≈28.84–49.94。稳压模块同样居中时 x≈5.91–35.91、y≈50.15–66.15。**边距仅约 0.21**。驱动下方有 R9（y=37.501），稳压模块上缘近换层垫，底部近 SW_PWR。量板边偏心、两模块底部焊点与 R9 的高度，先做最大包络和侧视图。若互碰，移动其中一组完整孔阵列，保持电气顺序，复查 C1、C7、J1、两舵机和下端端子，禁止单独挪一排孔。

## 3　屏幕和电平转换

J_LCD 为 x=95、y=16.50 到 64.76 的 20P 直排母，从上到下 1→20。用户 12864B-V2.3 背面照可见 1、20 标记，第一脚侧从 GND 开始。**对接排线要逐芯导通核方向。** 从另一面看焊脚时不能照图直接左右复制。

| 脚 | 屏背标识 | 板上去向与复查 |
| --- | --- | --- |
| 1、2 | GND、VCC | 地、固定 +5V_BUCK。此快照无 JP_LCD_PWR，不要套用旧 3.3 V 档。 |
| 3、18 | VO、VOUT | LCD_V0 仅到 RV1.2，VOUT 到 RV1.1，RV1.3 接地。不装 RV1 时外部不提供偏置。先取得该批屏幕说明，确认有无板载偏置并量 VO、VOUT。不可把 VOUT 当普通 5 V，禁止盲短。 |
| 4、5、6 | RS、R/W、E | 作为串行 CS、SID、SCLK，由 U_LVL 转换。要以实际控制器与 S/P 跳接为准。 |
| 7–14、16 | DB0–7、NC | 载板均未接。仅在确认串行配置后接受。 |
| 15、17 | PSB、RST | PSB 接地，RST 为 GPIO21 经 U_LVL。查屏模块有无相反的硬接高电平，核上电复位脉宽。 |
| 19、20 | BLA、BLK | 经 R7 接 +5V_BUCK、回地。实物 R10 标 240，照片无法确认串联。先追线，再按[功耗步骤](ELECTRICAL.md)测。背光亮不代表对比度和通信正常。 |

[SN74AHCT125N](https://www.ti.com/lit/ds/symlink/sn74ahct125.pdf) 缺口朝左，左下 1 脚，14 接 +5V_BUCK、7 接地，低有效使能 1/4/10/13 全接地。四路分别为 2→3（GPIO40）、5→6（39）、9→8（38）、12→11（21）。VCC 工作 4.5–5.5 V，逻辑阈值高不低于 2.0 V、低不高于 0.8 V。正常 3.3 V 驱动有逻辑余量。复位、掉电和 USB 单独供电时输入可能高阻或反供，未在载板看到四个独立输入的偏置。按 [TI 悬空输入说明](https://www.ti.com/lit/pdf/scba004)用示波器检查上电、复位、掉电，必要时先评估使能控制或偏置方案，不在本次擅改。

## 4　其余接口与线束

| 位号 | 1 脚起顺序 | 必查项 |
| --- | --- | --- |
| J_EC11 | 3V3、GND、A(GPIO10)、B(GPIO11) | 蓝色实物为 VCC/GND 与 A/C/B 分开的插排。先断电确认 C 与 GND 的关系及上拉去向，不把 C 当作已确认的按键。不直插四连线。按 3.3 V 验两相，模拟水位需启用固件开关。 |
| J_MENC | MOT_A+、3V3、A(42)、B(41)、GND、MOT_A− | 以实际更换后的轮趣 MG310 为准。确认减速比、编码器形式、供电和输出电平、插头线序和方向。未确认 3.3 V 兼容不能接入。J_MOTOR 与此处共用一对输出。 |
| J_MPU | 3V3、GND、SCL(9)、SDA(8)、NC、NC、GND、NC | 若 7 为 AD0，对应固件地址 0x68。量稳压器后电压、总线上拉及工作电平，确认安装姿态和算法轴向，检查与 U_LVL、LED 和屏幕排线的装配高度。 |
| J_TEMP | 3V3、DQ(15)、GND | R12=4.7 kΩ 上拉至 3V3。按[DS18B20](https://www.analog.com/media/en/technical-documentation/data-sheets/ds18b20.pdf)核探头接线，实际线色不保证固定，长线测上升沿。 |
| J_FIN、J_RUDDER | GND、SERVO_5V、信号(18、17) | 先量 1 脚地和 2 脚电源。两个 3P 插头与温度接口顺序不同。检查连杆、限位和中位后才接负载。 |
| BZ1、J_BUZZER | BZ1 正端接 5 V、负端接 Q1.C。J_BUZZER 为地、开关负端、5 V | 使用板载有源蜂鸣器，J_BUZZER 不装。Q1 直线三孔从左到右 E、B、C。详见[封装和脚形](PARTS.md)。 |

## 5　建议先试的局部调整

![D1 与底边装配图](crop_d1.png)

![舵机插头与电容区](crop_sv.png)

1. **C1 优先。** 两脚 (2.750,26.499) 正、(6.251,26.499) 负。用 [C2960233](https://datasheet.lcsc.com/datasheet/pdf/b0137114afeb4eaca8811d9cac5da8cd.pdf?productCode=C2960233) 的 Ø8.5、高 13.5 最大包络，中心 (4.5005,26.499) 距左边的实体余量约 **0.2505**。若按外形偏差 0.20 举例，还剩约 0.05，未计偏心和倾斜。建议先在副本试中心 **(5.00,25.50)**，正 (3.25,25.50)、负 (6.75,25.50)，保留 P3.50。理论左余量 0.75，至 R1.1 焊盘铜边约 0.499，至假定驱动外形左上角约 0.64。若直接改到 (5.50,25.50)，与 R1.1 铜边只剩约 0.001。故先叠加实物并核拨动空间、孔旁线、R1 弯脚和模块，不能把候选值直接用于生产。
2. **C2、C8。** 两只均按实际候选最大 Ø8.5、高 13.5 做筛查。C2 中心 (80.25,73.499)，到底边约 2.25。C8 中心 (32.75,45.498)，向右至主控左排座约 0.675（假设座半宽 1.325），向上至 J_RUDDER 排针塑壳约 0.499（假设半宽 1.25）。另核舵机母端护套、开发板底部和装配倾斜。
3. **D1。** 1 脚 (41.551,74.201) 为 VBAT，2 脚 (56.792,74.201) 为 VBAT_PROT。按正向供电和条纹标记，左 A、右 K。须将原理图符号 A/K、焊盘编号、条纹丝印与实物二极管档四项对照，不能只靠被动脚号。按 [C2476](https://datasheet.lcsc.com/datasheet/pdf/3715b18ce4342c749c06d9dce77fbf5a.pdf?productCode=C2476) 长 9.5、直径 5.6 上限，弯脚单侧总预算约 2.87，实体 y≈71.40–77.00，距主控末排中心仅约 3.06。用实际双 Type-C 插头同时试插，核插头外壳底面高度。弯脚预算未扣脚根直段和弯曲半径。
4. **J_BAT。** [C8465](https://datasheet.lcsc.com/datasheet/pdf/5a3d038c44f6e3872ef57456c5bdf975.pdf?productCode=C8465) 按厂家 PCB LAYOUT 的左边 2.54、右边 3.14（含拼接凸部）、脚距 5.08 估算，右缘约 x=30.82，F1.1 垫左缘约 30.95，水平间隙仅约 0.13。若较深一侧向下伸 5.5，距板边约 0.50。J_MOTOR 右缘至 J_BAT 左缘按相同朝向估算约 0.64。需以接线口方向和该批图纸确认实际前后偏心，检查 F1 绝缘线、SW_PWR、烙铁和改锥的操作空间。F1.2 到下边的铜距约 0.60，调整时不能将其继续推向下边。

## 6　装配图比例

[附件图](https://github.com/tianchaowen/smart_boat_system/blob/244bff264dac3ff1870c2277b04d35b5f98bebc8/hardware/esp32_carrier_pcb_v31_dip/review/2026-12-23_GPT_UNVERIFIED/BoatV31_TopAssembly_SCALE_UNVERIFIED.pdf)与[复导图](https://github.com/tianchaowen/smart_boat_system/blob/244bff264dac3ff1870c2277b04d35b5f98bebc8/hardware/esp32_carrier_pcb_v31_dip/review/2026-12-23_GPT_UNVERIFIED/PCB_PCB1_2026-12-23.pdf)按 254 dpi 渲染，图像内容校验值相同。数字页面约 104.60×83.89，板框约 1000×800 像素，安装孔中心距约 900×700 像素，和 10 像素/mm 相符。使用原装配 PDF 按实际大小、100% 居中打印，关闭适应纸张、缩放和无边距扩展。先量 X=90、Y=70 的孔距及主控首末针 53.34。纸张、打印机或设置导致偏差就停止试配。本报告及局部图均非 1∶1 模板。
