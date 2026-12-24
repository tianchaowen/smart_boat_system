# Boat V3.1 DIP 载板｜下单前复核

**结论　未验证，暂不制板、采购或通电带载。** 导出网表之间未发现错接或漏接。仍有装配尺寸、供电能力、固件选项和制造层问题会影响首板。请先核红色驱动模块，再决定是否移动两排母座。未修改 EDA 工程、固件或 BOM，未生成正式生产资料，未询价、验券、下单或付款。

2026-12-24 复核 · 2026-12-23 快照 · 嘉立创 EDA 专业版 4.1.128 · Board1 / PCB1 · [14 份原始文件及校验表](https://github.com/tianchaowen/smart_boat_system/tree/244bff264dac3ff1870c2277b04d35b5f98bebc8/hardware/esp32_carrier_pcb_v31_dip/review/2026-12-23_GPT_UNVERIFIED) · [图文摘要 PDF](BoatV31_Audit_UNVERIFIED.pdf)

| 需要查什么 | 复核记录 |
| --- | --- |
| 哪根线连到哪里，孔位和孔径是多少 | [45 网、206 脚、8 个独立垫、9 个过孔与四个安装孔](NETS.md) |
| 模块是否插得进，是否镜像，C1 应该怎样试移 | [逐针映射、模块方向、实物间距与打印比例](FIT.md) |
| 具体型号、供应商、封装与不装项 | [32 行 BOM 逐行核对、24 个立创料号及图纸](PARTS.md) |
| 怎样供电，如何核对分压、舵机、保险丝和温升 | [电流路径、功耗、固件与测量](ELECTRICAL.md) · [电源图](POWER.svg) |
| DRC 到底覆盖了什么，哪里需要改线和丝印 | [规则、间距、阻焊、地铜与 46 个地脚](GEOMETRY.md) · [地铜图](GROUND.svg) |
| 下次在 EDA、实物和台架上逐项复检 | [可打印的核验记录](CHECKS.md) |

## 一、此次真正核过的内容

| 项目 | 证据及结果 | 结论范围 |
| --- | --- | --- |
| 工作版 | [已保存 .eprj2](https://github.com/tianchaowen/smart_boat_system/blob/244bff264dac3ff1870c2277b04d35b5f98bebc8/hardware/esp32_carrier_pcb_v31_dip/review/2026-12-23_GPT_UNVERIFIED/BoatV31_DIP_GPT_Working_UNVERIFIED.eprj2)、[便携 .epro2](https://github.com/tianchaowen/smart_boat_system/blob/244bff264dac3ff1870c2277b04d35b5f98bebc8/hardware/esp32_carrier_pcb_v31_dip/review/2026-12-23_GPT_UNVERIFIED/BoatV31_DIP_GPT_Working_UNVERIFIED_2026-12-23-23-45.epro2)、[原理图 BOM](https://github.com/tianchaowen/smart_boat_system/blob/244bff264dac3ff1870c2277b04d35b5f98bebc8/hardware/esp32_carrier_pcb_v31_dip/review/2026-12-23_GPT_UNVERIFIED/BoatV31_GPT_Working_BOM_UNVERIFIED.xlsx) 和 [顶面图](https://github.com/tianchaowen/smart_boat_system/blob/244bff264dac3ff1870c2277b04d35b5f98bebc8/hardware/esp32_carrier_pcb_v31_dip/review/2026-12-23_GPT_UNVERIFIED/BoatV31_TopAssembly_SCALE_UNVERIFIED.pdf) 等 14 份文件均已从独立分支核对。见[源文件 SHA-256](https://github.com/tianchaowen/smart_boat_system/blob/244bff264dac3ff1870c2277b04d35b5f98bebc8/hardware/esp32_carrier_pcb_v31_dip/review/2026-12-23_GPT_UNVERIFIED/SHA256SUMS.txt)。 | 只对这次快照负责。未对两种工程格式做跨机恢复试验，未用旧版 Gerber 代替当前版本。 |
| 网络 | [原理图](https://github.com/tianchaowen/smart_boat_system/blob/244bff264dac3ff1870c2277b04d35b5f98bebc8/hardware/esp32_carrier_pcb_v31_dip/review/2026-12-23_GPT_UNVERIFIED/Netlist_Schematic1_2026-12-23.net) 与 [PCB](https://github.com/tianchaowen/smart_boat_system/blob/244bff264dac3ff1870c2277b04d35b5f98bebc8/hardware/esp32_carrier_pcb_v31_dip/review/2026-12-23_GPT_UNVERIFIED/BoatGPT_PCB_UNVERIFIED.net) 按 52 个位号、唯一 ID、45 个命名网、175 个有网脚核对相符。[IPC](https://github.com/tianchaowen/smart_boat_system/blob/244bff264dac3ff1870c2277b04d35b5f98bebc8/hardware/esp32_carrier_pcb_v31_dip/review/2026-12-23_GPT_UNVERIFIED/IPC_PCB1_BoatV31_DIP_GPT_Working_UNVERIFIED_2026-12-23.356a) 另见 31 个无网脚。有网的 8 个独立垫两面有线。 | 44 个非地网在显式铜模型中均连通。地网依赖覆铜和通孔，见专项记录。无网脚要按用途复核，不能批删。 |
| 板框及布线 | [板信息](https://github.com/tianchaowen/smart_boat_system/blob/244bff264dac3ff1870c2277b04d35b5f98bebc8/hardware/esp32_carrier_pcb_v31_dip/review/2026-12-23_GPT_UNVERIFIED/Info_PCB_PCB1_2026-12-23.txt)、[DXF](https://github.com/tianchaowen/smart_boat_system/blob/244bff264dac3ff1870c2277b04d35b5f98bebc8/hardware/esp32_carrier_pcb_v31_dip/review/2026-12-23_GPT_UNVERIFIED/DXF_PCB1_2026-12-23_AutoCAD2007.dxf) 与 [DSN](https://github.com/tianchaowen/smart_boat_system/blob/244bff264dac3ff1870c2277b04d35b5f98bebc8/hardware/esp32_carrier_pcb_v31_dip/review/2026-12-23_GPT_UNVERIFIED/Autorouter_PCB1_2026-12-23.dsn) 指向 100×80 mm、双层、四个 Ø3.2 NPTH，孔心 90×70 mm。218 个焊盘含 214 个镀孔垫和四个机械孔，另有 9 个过孔。未布线 0，0 个贴片垫。 | 维持外形、孔和直插方案。未检查实际板厚、铜厚、钻孔公差、螺钉或成板。 |
| 原理图 | [23:31:42 日志](https://github.com/tianchaowen/smart_boat_system/blob/244bff264dac3ff1870c2277b04d35b5f98bebc8/hardware/esp32_carrier_pcb_v31_dip/review/2026-12-23_GPT_UNVERIFIED/Board1_Schematic_DRC_UNVERIFIED.txt)列 0 致命、0 错误、2 组供应商警告和 21 条位号建议。两组共 50 个位号，其中 44 个在 BOM，6 个 TP。 | 不等于只有两个料号异常，也不等于 50 个物料都错。需标准化预览后逐项保留或修正。 |
| PCB DRC | 23:34:59 本机 GUI 主动重检显示 126 项、0 问题。[检查配置](https://github.com/tianchaowen/smart_boat_system/blob/244bff264dac3ff1870c2277b04d35b5f98bebc8/hardware/esp32_carrier_pcb_v31_dip/review/2026-12-23_GPT_UNVERIFIED/Config_DRC_Custom_PCB_2026-12-23.json) 126 项均启用。[设计规则](https://github.com/tianchaowen/smart_boat_system/blob/244bff264dac3ff1870c2277b04d35b5f98bebc8/hardware/esp32_carrier_pcb_v31_dip/review/2026-12-23_GPT_UNVERIFIED/Config_DesignRule_PCB1_2026-12-23.json) 仍有元件间距、插件到贴片间距和最大高度为 0 的字段。 | 现场未单独导出 PCB 结果日志。未复现旧 128 项，无法从当前配置推断差别。云端静态核对未重跑 EDA。 |
| BOM | 32 行、46 个唯一位号，数量和两份网表的七个常用物料字段相符。J_BAT、Q1、D1、R7 的现有料号或孔位改动已在快照中找到，U_LVL 外框抽核已让开。 | R7、C1、C2、C8 的 3D 模型名称不一致。七行料号相关字段不全，另两行没有立创料号。未核采购批次及供货。 |

## 二、按风险顺序处理

| 优先顺序 | 发现和依据 | 建议动作与结束条件 |
| --- | --- | --- |
| 1　驱动与模块 | 驱动两排孔 15.239 mm，商图 14.6 mm 且声明为手测。左右镜像决定 VM 与 NC。按图居中摆放，U_DRV 与 U_BUCK 边距仅约 0.21 mm。 | 先按[模块针序表](FIT.md)量排距、偏心及高度。断电查两桥输入输出和 nSLEEP。锁定实物后整体调整，确保 R9、模块底部和边缘无干涉，不能硬掰针。 |
| 2　5 V 与动力链 | 两舵机合计 2 A 仅为估计，若同时达到此值，已占满 XL63070 商品所称上限，另有主控、屏幕和蜂鸣器。F1 只是两线焊位，SW_PWR 是排针。 | 实测负载与启动波形，分别核共用和外置稳压方案。JP1 断电二选一。按 [F1 和供电核验步骤](ELECTRICAL.md)复核整条线束、D1、触点和保护。不得短接 F1 或直接给 VM 接 12 V。 |
| 3　电压与水位 | R1/R2 为 10 kΩ / 2.2 kΩ，测 D1 后 TP1。本机草稿按 1.8 kΩ 将读数放大约 18.2%。[参考固件](https://github.com/tianchaowen/smart_boat_system/blob/6ff1f2d65c72dda7e35befec59357b5d436b0e35/firmware/ship_mcu_controller_v31_dip/v31.h#L4-L23)分压匹配，但 EC11 独立选项默认关闭。 | 确认烧录提交和编译参数。在此独立布线版启用 V31_SPLIT_EC11=1。核 GPIO10/11、42/41 同时读数，校准 TP1/TP6 和真实减速比。参考代码只累计电机 A 上升沿。 |
| 4　实体与脚形 | C1 按最大直径到左边约 0.25 mm。D1 与 USB、J_BAT 与 F1、C8 与舵机、开发板天线均待核。C124375 方针最大对角约 0.933 mm，个别配孔公差下限约 0.92 mm。 | 依[实体预检](FIT.md)先试 C1 中心 (5.00,25.50) mm，用真实包络复核。依[孔径表](PARTS.md)重点查 J1、JP_5V、JP_SLP。位置只是建议，未改孔、未移件。 |
| 5　丝印与阻焊 | Q1 轮廓压开窗，C7 框线碰两个换层垫。C7.2 与 FP_7 的导出开窗间约 0.090 mm。三处 EC11 相关线距约 0.102 mm。 | 先确认独立垫有无试焊用途，再改线或用同网正式过孔试替。修框线和字高，按[制造记录](GEOMETRY.md)复算双面开窗和邻线。不要调整全局规则掩盖问题。 |
| 6　回流与屏幕 | 底层舵机、ADC 局部共用地片段，没有专用 GND 过孔。C6.2 借一段线回地。LCD 已固定 5 V，R10 是否串在背光仍不明。 | 复核供电与地的完整回路、天线净空、C6 去耦。保持 R7 为 47 Ω，用实测压差和功耗判断。若 RV1 不装，确认 VO 有有效偏置且屏幕确实显示。 |
| 7　物料与制造输出 | 供应商警告未消除，R5、R12 关联资料厂牌待澄清。DXF 双面 Paste 各见 218 个轮廓，尚无本版实际制板层验证。 | 按实际型号和装配意向复查，保留 BZ1、J_BUZZER 不装，U_BUCK 自备。全直插不订钢网。复检时查看同版光绘预览和独立钻孔，禁止用旧文件下单。 |

## 三、下一轮需要的最小资料

1. **首先提供驱动板和主控板。** 正背面同方向清晰照片，标出首针、芯片标记和天线方向。量 2×8、2×22 两端排距和首末针距，驱动外缘到首末针、稳压板孔位到边缘及安装高度。补双 Type-C 两根线插好后的侧视尺寸。
2. **再提供电机与供电。** 更换后的 MG310 具体 SKU、额定电压、减速比、线序及编码器输出电平。给出工作、启动峰值与持续时间、厂商堵转值或有保护的台架数据。双 SG90 同动及逻辑电流、5 V 瞬态、F1 座和直流熔体资料、外置开关、线径、长度、母端、保护板及实际铜厚。不要用锂电池短路或硬堵来补数据。
3. **最后确认显示及版本。** 12864B-V2.3 实际控制器和偏置说明，R10 通断、R7 压差、空装 RV1 的显示结果，主控实际固件版本和构建选项。若要解释旧 128 项，请附那次的配置和结果。没有旧配置时按新版本逐项建立审核基准。

## 四、修后复检

保留原件和四孔，复制新版本后分批处理。先物料和机械，再处理供电、回流、信号线和丝印。每批应用前查 ECO，禁止误删或重置局部孔位。每批完成再重铺上下层 GND，集中运行设计检查。重新导出原理图、PCB 网表、规则与结果、IPC、DXF、BOM 和装配视图，逐项对比变更。后续若获授权生成预览，只使用独立标记的未验证副本核查铜层、阻焊、丝印、锡膏、板框和双类钻孔。

**当前交付仅为只读复核。** 参考图纸和数值不替代实物试配、负载验证及制造复核。GitHub 保存了资料与报告，不会自动运行本机工程。
