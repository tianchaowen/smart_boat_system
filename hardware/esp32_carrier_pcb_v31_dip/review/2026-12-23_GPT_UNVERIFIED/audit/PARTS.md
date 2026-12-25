# Boat V3.1 DIP · 32 行 BOM 和封装复核

**UNVERIFIED · 这是核查记录，不是采购清单。** [主报告](AUDIT.md) · [逐针及孔位](NETS.md) · [制造检查](GEOMETRY.md) · [原始 XLSX](https://github.com/tianchaowen/smart_boat_system/blob/244bff264dac3ff1870c2277b04d35b5f98bebc8/hardware/esp32_carrier_pcb_v31_dip/review/2026-12-23_GPT_UNVERIFIED/BoatV31_GPT_Working_BOM_UNVERIFIED.xlsx)

### 数量、警告与版本

- 源工作表第 2–33 行为器件，末尾空行不参与。总数 46，展开后 46 个不同位号，行内数量相符。按每个位号将 Comment、Footprint、Value、Manufacturer Part、Manufacturer、Supplier Part、Supplier 与两份网表的对应字段逐项比对，差异 0。空白与空白一致只说明快照同步。52 个设计位号中，TP1–TP6 为不进 BOM 的测试孔，设计中的参考料号 C20381529 不应自动变成 6 个待购物料。
- [原理图检查日志](https://github.com/tianchaowen/smart_boat_system/blob/244bff264dac3ff1870c2277b04d35b5f98bebc8/hardware/esp32_carrier_pcb_v31_dip/review/2026-12-23_GPT_UNVERIFIED/Board1_Schematic_DRC_UNVERIFIED.txt) 的两条供应商警告分别列 30 与 20 个位号，共 50 个不同对象，其中 44 个入表、6 个不入表。F1 与 U_BUCK 没列在这两组内，两项也都未锁定采购件。另有 21 条位号命名建议，无需为此重编号。
- 32 行中 30 行含立创料号，去重得 24 个。23 行同时有料号、制造商和型号。第 10、11、12、14、15、17、28 行合计 11 个位置有料号、缺制造商/完整型号及供应商字段。表内这些行的候选名称来自商品资料，未回写。第 9、29 行无料号。
- 这里引用的供应商图纸有些为系列规格，需要按精确订货码核选项。网页更新时以厂商修订号、交付标签与实物样件三者复核。未锁库存、未确认供应商警告具体触发字段。

**警告组 1**　U_S3_L、U_S3_R、J_LCD、U_LVL、U_DRV_L、U_DRV_R、J_MPU、J_MENC、J_EC11、RV1、J_WATER、J_TEMP、J_FIN、J_RUDDER、Q1、J_BUZZER、JP1、C6、R7、R12、R1、R2、C5、R9、JP_SLP、J_MOTOR、J_BAT、SW_PWR、C1、JP_5V。

**警告组 2**　C2、C3、C4、R4、D_OK、R3、D_ALM、R5、R6、BZ1、C7、C8、J1、TP1、TP2、TP3、TP4、TP5、TP6、D1。

### 处理顺序

1. 在隔离副本打开器件属性与“器件标准化”预览。先查上述七行缺字段，再查 R5、R12 文档冲突。单独核对每个商品的封装类型、引脚视角与本地封装版本。切勿一次性替换自定义封装。
2. 只接受经图纸匹配的物料字段。保留原 Unique ID，先看 ECO。若出现移位、整件删除重建、孔径恢复、焊盘编号互换或无关网络变更即取消。无法消除的自定义封装提示须记录原因为何、保留何种差异及复核证据，不强改型号、不禁用规则。
3. 对即将装配、预留不装、自备及额外线束分别登记，重导 BOM、原理图和 PCB 网表及 IPC，按位号再比一次。板上有孔不代表已购买模块或应焊满所有器件。

### 每行对应的商品和验收条件

“行”是 Excel 工作表行号。孔径与外径按 IPC 导出设计值，单位 mm，外径指焊盘铜外径。量产前再确认厂方成品孔公差。

| 行 | 位号 | 原数 | 快照型号或缺项 | 商品及资料 | 孔 / 垫 | 复核结论与动作 |
| --- | --- | --- | --- | --- | --- | --- |
| 2 | BZ1 | 1 | HYDZ(华宇) HYT-1205 IC | [C7544833](https://www.lcsc.com/product-detail/C7544833.html) · [图纸](https://datasheet.lcsc.com/datasheet/pdf/718ebbdabbe87ec6d7d7ad79d3ea5685.pdf?productCode=C7544833) | 0.899 / 1.549 | 5 V 有源磁式，平均电流最大 30 mA。外径 12、高 9.5、脚距 7.6±0.3，脚约 0.6。1 接 +5V_BUCK，2 接 Q1 集电极。实件按正极标识对位，量启动电流和关断尖峰。见第 2、4 页。 |
| 3 | C1 | 1 | HRK(鸿瑞凯电子) CD2884771EM0812VFL | [C2960233](https://www.lcsc.com/product-detail/C2960233.html) · [图纸](https://datasheet.lcsc.com/datasheet/pdf/b0137114afeb4eaca8811d9cac5da8cd.pdf?productCode=C2960233) | 0.899 / 1.549 | 470 µF 25 V，±20%，D8±0.5，H12 上偏差 1.5，P3.5±0.5，脚 0.50±0.05。第 3 页纹波 905 mA 为 105 °C、100 kHz 条件。C1 左缘优先处理。 |
| 4 | C2, C8 | 2 | Chengx(承兴) GR477M016F12RR0VH4FP0 | [C47861](https://www.lcsc.com/product-detail/C47861.html) · [图纸](https://datasheet.lcsc.com/datasheet/pdf/1a9ed401e4742f9abeff97b8b376376c.pdf?productCode=C47861) | 0.899 / 1.549 | 470 µF 16 V。第 5–6 页，D8、H12 计入上偏差按 8.5 × 13.5 包络，P3.5。标称纹波 640 mA 的频率及温度条件不能直接替代舵机脉冲。C2 在 BUCK，C8 在 SERVO_5V。核实 1 为正。 |
| 5 | C3, C4, C5, C6, C7 | 5 | VISHAY(威世) K104K10X7RF5UL2 | [C1620058](https://www.lcsc.com/product-detail/C1620058.html) · [图纸](https://datasheet.lcsc.com/datasheet/pdf/fdb130119cf06ccd530afbf762500cb7.pdf?productCode=C1620058) | 0.800 / 1.450 | 100 nF ±10%，50 V，X7R。第 2 页脚距 2.50±0.80、脚约 0.50，体宽厚按上界 3.6 × 2.3 预留。板上 P2.54。C3/C6 接 5 V，C4 接 3V3，C5 为 ADC，C7 为 VM 支路。 |
| 6 | D1 | 1 | MDD(辰达半导体) 1N5822 | [C2476](https://www.lcsc.com/product-detail/C2476.html) · [图纸](https://datasheet.lcsc.com/datasheet/pdf/3715b18ce4342c749c06d9dce77fbf5a.pdf?productCode=C2476) | 1.500 / 2.600 | DO-201AD。第 1 页 40 V，主体长 7.2–9.5、直径 5.0–5.6，脚 1.2–1.3。板上 P15.24，左 A、右 K 条纹。须核弯脚、双 USB 插头和载流散热。 |
| 7 | D_ALM | 1 | MEIHUA(美华) MHL5013URDRT | [C417347](https://www.lcsc.com/product-detail/C417347.html) · [图纸](https://datasheet.lcsc.com/datasheet/pdf/e63cfdc3acd275124496d046c97de879.pdf?productCode=C417347) | 0.899 / 1.549 | 红色 5 mm LED。第 2、4 页核正向压降与封装，P2.54。1 经 R3 接 GPIO2，2 接地。以实物阴极记号核极性。 |
| 8 | D_OK | 1 | MEIHUA(美华) MHL5013UGTC | [C7470870](https://www.lcsc.com/product-detail/C7470870.html) · [图纸](https://datasheet.lcsc.com/datasheet/pdf/885ac74d33406375c31dacfbd1e3479f.pdf?productCode=C7470870) | 0.899 / 1.549 | 绿色 5 mm LED。第 2、4 页，典型工作点资料给出 20 mA 时 Vf 2.8–3.4 V。GPIO1 串 470 Ω 仅作低电流指示，亮度要实测。两 LED 中心距 6.50。 |
| 9 | F1 | 1 | 未定型 | — | 1.400 / 2.600 | FUSE_SPEC_TBD 仅为板上两线焊位。另列外置座、引线/固定与直流熔体。旧 C268206 不是本表锁定的熔体。禁止短接。 |
| 10 | J1 | 1 | 缺字段。候选 Ckmtw B-2100S02P-A110 | [C124375](https://www.lcsc.com/product-detail/C124375.html) · [图纸](https://datasheet.lcsc.com/datasheet/pdf/c97166a9fa81fc94cb289f4b496e4403.pdf?productCode=C124375) | 1.000 / 1.650 | 板外 5 V UBEC 输出入口，1 正 2 地。不接电池。原行缺品牌、完整型号及供应商字段。方脚最坏间隙见下。 |
| 11 | JP1 | 1 | 缺字段。候选 XFCN PZ254V-11-03P | [C2937625](https://www.lcsc.com/product-detail/C2937625.html) · [图纸](https://datasheet.lcsc.com/datasheet/pdf/3b85a1cdf6ed945f2e278f00c1e42442.pdf?productCode=C2937625) | 1.001 / 1.651 | 选择排针本体，不含跳帽。脚 1 在右、脚 2 居中、脚 3 在左。图纸 P2.54、方脚 0.64、推荐孔 1.02。须核跳帽接触电阻及电流。 |
| 12 | JP_5V, JP_SLP | 2 | 缺字段。候选 Ckmtw B-2100S02P-A110 | [C124375](https://www.lcsc.com/product-detail/C124375.html) · [图纸](https://datasheet.lcsc.com/datasheet/pdf/c97166a9fa81fc94cb289f4b496e4403.pdf?productCode=C124375) | 1.001 / 1.651 | 两处 2P 排针均不含短路帽。JP_5V 为主控供电断点，JP_SLP 为逻辑使能。方脚与孔公差待核。 |
| 13 | J_BAT | 1 | KANGNEX(康奈克斯电气) WJ500V-5.08-2P | [C8465](https://www.lcsc.com/product-detail/C8465.html) · [图纸](https://datasheet.lcsc.com/datasheet/pdf/5a3d038c44f6e3872ef57456c5bdf975.pdf?productCode=C8465) | 1.500 / 2.600 | WJ500V-5.08-2P。图 1 推荐孔 1.50，P5.08。1 为电池正，2 地。核紧线方向、F1 邻距及插接工具空间。 |
| 14 | J_BUZZER, J_FIN, J_RUDDER, J_TEMP | 4 | 缺字段。候选 XFCN PZ254V-11-03P | [C2937625](https://www.lcsc.com/product-detail/C2937625.html) · [图纸](https://datasheet.lcsc.com/datasheet/pdf/3b85a1cdf6ed945f2e278f00c1e42442.pdf?productCode=C2937625) | 1.001 / 1.651 | 四处共用排针型号。按现有意向 J_BUZZER 不装，另三处仍要装。3P 图纸推荐孔 1.02。舵机是 G/V/S，温度为 V/D/G，不能同向照抄。 |
| 15 | J_EC11 | 1 | 缺字段。候选 XFCN PZ254V-11-04P | [C492403](https://www.lcsc.com/product-detail/C492403.html) · [图纸](https://datasheet.lcsc.com/datasheet/pdf/3b85a1cdf6ed945f2e278f00c1e42442.pdf?productCode=C492403) | 1.001 / 1.651 | 4P 直排针。V/G/A/B 对接模块实际两排分线，不能按四针直插。图纸推荐孔 1.02。中心 C 端对地须先确认。 |
| 16 | J_LCD | 1 | XUNDA(讯答) XDM254-1-20-Z-8.5-G0 | [C19268713](https://www.lcsc.com/product-detail/C19268713.html) · [图纸](https://datasheet.lcsc.com/datasheet/pdf/3512000f3d9646c071038740b1489a32.pdf?productCode=C19268713) | 1.000 / 1.650 | 20P 直排母，高 8.5，名义脚 0.64 × 0.40，推荐 1.02。只包括排母，核 12864B 的 1 脚、排线镜像和线缆出口。 |
| 17 | J_MENC | 1 | 缺字段。候选 2.54-1x6P（品牌需补） | [C37208](https://www.lcsc.com/product-detail/C37208.html) · [图纸](https://datasheet.lcsc.com/datasheet/pdf/cb0770a379b121177c8c7d26dfb00406.pdf?productCode=C37208) | 1.001 / 1.651 | 6P 排针。图纸标称方脚 0.64、推荐孔 1.00。含电机动力触点，其线序、线材和两端对插件必须按实际 MG310 线束复核。 |
| 18 | J_MOTOR | 1 | KANGNEX(康奈克斯电气) WJ500V-5.08-2P | [C8465](https://www.lcsc.com/product-detail/C8465.html) · [图纸](https://datasheet.lcsc.com/datasheet/pdf/5a3d038c44f6e3872ef57456c5bdf975.pdf?productCode=C8465) | 1.501 / 2.601 | 与 J_BAT 同料，标称 P5.08。封装名含 P5.00，实测导出是 P5.08。1、2 为两桥输出，均不得接地。 |
| 19 | J_MPU | 1 | XFCN(兴飞) PM254V-11-08-H85 | [C46595973](https://www.lcsc.com/product-detail/C46595973.html) · [图纸](https://datasheet.lcsc.com/datasheet/pdf/7e6d29b4101f997572659322462ef718.pdf?productCode=C46595973) | 1.000 / 1.651 | 单排 8P 母座，高 8.50、脚 (0.64 × 0.40)±0.05、推荐 1.02。确认 GY-521 类模块真实方向、底部高度、电源及 I²C 拉高电压。 |
| 20 | J_WATER, RV1 | 2 | BOCHEN(博晨) 3362P-1-103 | [C118956](https://www.lcsc.com/product-detail/C118956.html) · [图纸](https://datasheet.lcsc.com/datasheet/pdf/e8c18fdb134841959db7142c14f620c3.pdf?productCode=C118956) | 0.762 / 1.524 | 3362P-1-103 三角排脚，额定 10 kΩ。第 3 页核底视图、脚约 0.30，板上 2.54 网格。J_WATER、RV1 分别是水位和对比度，不能互相取代。 |
| 21 | Q1 | 1 | CJ(江苏长电/长晶) S9013-TA(RANGE:190-300) | [C33097](https://www.lcsc.com/product-detail/C33097.html) · [图纸](https://datasheet.lcsc.com/datasheet/pdf/d6196bf25f8c42b1a528c1901d839bd6.pdf?productCode=C33097) | 1.000 / 1.700 | C33097 对应 S9013-TA。核 CJ 第 1、4、5 页。字面朝人脚朝下 E/B/C，直脚 1.27，带装成形 2.5+2.5。交付形态与贴板高度待试。 |
| 22 | R1, R6, R9 | 3 | CCO(千志电子) MF1/8W-10KΩ±1% T | [C119202](https://www.lcsc.com/product-detail/C119202.html) · [图纸](https://datasheet.lcsc.com/datasheet/pdf/442097c559f2eb401b6de319ad027dae.pdf?productCode=C119202) | 0.899 / 1.549 | 10 kΩ ±1% 1/8 W。第 9–10 页核小体积轴向本体与引脚。分别用于 R1 分压、R6 控制线下拉、R9 使能下拉。确认 R9 在驱动模块下的高度。 |
| 23 | R2 | 1 | CCO(千志电子) MF1/8W-2.2KΩ±1% T | [C119186](https://www.lcsc.com/product-detail/C119186.html) · [图纸](https://datasheet.lcsc.com/datasheet/pdf/442097c559f2eb401b6de319ad027dae.pdf?productCode=C119186) | 0.899 / 1.549 | 2.2 kΩ ±1% 1/8 W，P7.62。1 接 VOLT_ADC，2 接地。第 9–10 页核 MF 尺寸。固件分压下臂只能按实际装值。 |
| 24 | R3, R4 | 2 | Tyohm(幸亚电阻) RN 1/8W 470R F T/B | [C5200431](https://www.lcsc.com/product-detail/C5200431.html) · [图纸](https://datasheet.lcsc.com/datasheet/pdf/984eecd1a18e1af4fe370c39624ddea8.pdf?productCode=C5200431) | 0.899 / 1.549 | 470 Ω ±1% 1/8 W，RN 小体积。第 3 页主体按最长约 3.7、脚 0.45±0.10 核。R3、R4 分别给报警和正常灯限流。旧 10 kΩ 冲突在当前快照已消除。 |
| 25 | R5 | 1 | Tyohm(幸亚电阻) RN 1/8W 1K F T/B A1 | [C433503](https://www.lcsc.com/product-detail/C433503.html) · [图纸](https://datasheet.lcsc.com/datasheet/pdf/6eb6ad7bc0b73e06f7a1c7052a55b442.pdf?productCode=C433503) | 0.899 / 1.549 | 1 kΩ ±1% 1/8 W。商品型号指向 Tyohm，关联 PDF 的封面与厂牌需澄清。不得把该 PDF 当作这一批的生产商尺寸保证。 |
| 26 | R7 | 1 | 双羽 RNS14F47R0A520NH | [C274462](https://www.lcsc.com/product-detail/C274462.html) · [图纸](https://datasheet.lcsc.com/datasheet/pdf/6afde8a9a6190c506125897b071dafcc.pdf?productCode=C274462) | 0.899 / 1.549 | 47 Ω ±1% 1/4 W。第 6 页小体积 RNS14，L3.5±0.5，L1 最大 5，D1.7±0.3，脚 0.45±0.05。第 7 页降额。保留阻值，等背光实测。 |
| 27 | R12 | 1 | Tyohm(幸亚电阻) RN 1/8W 4K7 F T/B A1 | [C433477](https://www.lcsc.com/product-detail/C433477.html) · [图纸](https://datasheet.lcsc.com/datasheet/pdf/6eb6ad7bc0b73e06f7a1c7052a55b442.pdf?productCode=C433477) | 0.899 / 1.549 | 4.7 kΩ ±1% 1/8 W。DS18B20 数据上拉。同 R5，需相符的厂商、系列图纸及批次。按最低电阻与最高 3V3 计算。 |
| 28 | SW_PWR | 1 | 缺字段。候选 Ckmtw B-2100S02P-A110 | [C124375](https://www.lcsc.com/product-detail/C124375.html) · [图纸](https://datasheet.lcsc.com/datasheet/pdf/c97166a9fa81fc94cb289f4b496e4403.pdf?productCode=C124375) | 1.100 / 1.750 | 该行只覆盖 2P 公排针。标称 3 A 不能覆盖外置开关、母端、线材、压接、整机峰值或温升。板上孔 1.10，垫 1.75。 |
| 29 | U_BUCK | 1 | 用户自备 | — | 1.000 / 1.651 | 自备 XL63070 5 V 模块，未锁定商品号。八孔 1–2 输入、3–4 地、5–6 输出、7–8 地。确认跳焊电压、插针、支撑和实际负载曲线。 |
| 30 | U_DRV_L | 1 | XFCN(兴飞) PM254V-11-08-H85 | [C46595973](https://www.lcsc.com/product-detail/C46595973.html) · [图纸](https://datasheet.lcsc.com/datasheet/pdf/7e6d29b4101f997572659322462ef718.pdf?productCode=C46595973) | 1.000 / 1.651 | 左列插座，1 为 VM，2 无网，3 与 8 地，4/7 并正，5/6 并负。仅覆盖母座，未包含驱动模块。推荐孔 1.02。 |
| 31 | U_DRV_R | 1 | XFCN(兴飞) PM254V-11-08-H85 | [C46595973](https://www.lcsc.com/product-detail/C46595973.html) · [图纸](https://datasheet.lcsc.com/datasheet/pdf/7e6d29b4101f997572659322462ef718.pdf?productCode=C46595973) | 1.000 / 1.650 | 同一款右列母座，封装名和左列不同。1/7 无网，2/6 输入 2，3/5 输入 1，4 使能，8 地。推荐孔 1.02，核两排同时入座。 |
| 32 | U_LVL | 1 | TI(德州仪器) SN74AHCT125N | [C354152](https://www.lcsc.com/product-detail/C354152.html) · [图纸](https://datasheet.lcsc.com/datasheet/pdf/60b78a4b15d12c7924e84f8e57cb4dbd.pdf?productCode=C354152) | 0.850 / 1.500 | SN74AHCT125N，关联 TI Rev.O 第 24 页 N 机械图右表按 14 脚栏。外形 ≤19.69 × 6.60，高 ≤5.08，脚宽 0.38–0.53，厚 0.25 标称，外张需整形。左缺口，P2.54，排距 7.62。 |
| 33 | U_S3_L, U_S3_R | 2 | Bossie(博锡) BX-PM2.54-1-22PY | [C18078140](https://www.lcsc.com/product-detail/C18078140.html) · [图纸](https://datasheet.lcsc.com/datasheet/pdf/bacb8211a50b7647708199816836d056.pdf?productCode=C18078140) | 1.000 / 1.651 | 两条 22P 母座，单条高 8.5，名义尾脚 0.64 × 0.40，推荐孔 1.02。两排 25.4，针 1 至 22 跨 53.34。排母商品不能证明主控板能装入。 |

### 必须单列的型号、脚形与公差

- **Q1。** [长晶 S9013 Rev.2.1](https://www.jscj-elec.com/pdf/1cba65ef5694b319cd26a776de3cd733.pdf) 第 1 页把 S9013-TA 列作带装，第 4 页直脚间距 1.27，第 5 页 F1、F2 为 2.5。按标记面向人、引线向下为 E/B/C。宽厚上限 0.55 × 0.51 的包络对角约 0.750，小于 1.00 − 0.08 = 0.92。此处还没计入成形偏斜、残锡和孔位公差。要求样件对准 2.54 + 2.54，E 接地、B 接 R5、C 接 BZ1 负端。若来货直脚，不要硬插。核实塑封面、脚根弯曲和安装高度。Q1 脚线到 J_BUZZER 脚线约 5.70，当前计划后者不装。日后若加排针，需用实际插头含护套做三维试装。
- **R7。** 小体积 RNS14 的 L1 项按最长 5 算，单边轴向预算 (7.62 − 5) / 2 = 1.31。此预算要同时容纳肩部、直段与弯曲半径，不能等同于有效直段。最大脚径 0.50，相对最小孔约 0.819 有直径余量。用脚根支撑成形、无拉力干插、再测功耗。双羽系列图纸第 7 页给出 70 °C 后降额，155 °C 降至零。
- **R5、R12。** 物料字段为 Tyohm RN 系列，C433503、C433477 的商品关联 PDF 指向同一份大亚秋田系列文档。即便阻值和额定功率吻合，也须向供应商取得对应生产商和实际包装的尺寸、精度、降额图，或在用户认可后选证据齐全的等值直插件。禁止凭系列图批准实物。
- **C124375。** 方脚 0.64 ±0.02，最大对角约 0.933。按[嘉立创成品孔公差](https://www.jlc.com/mkt/pcb-factory)负偏差 0.08，J1 候选孔最小 0.920，JP_5V 与 JP_SLP 最小约 0.921，存在最坏组合干涉。SW_PWR 的 1.10 最小约 1.02，仍需测配对件。若仍用该料，可把上述三个位置的 1.10 孔 / 1.75 垫作为试配方案，名义环宽 0.325，先重查邻线、孔位公差和跳帽，再锁定。其他方针逐料查，不套用这一组公差。
- **长排母。** C46595973、C18078140、C19268713 图示推荐孔约 1.02，本板约 1.00。C46595973 脚 0.64 × 0.40 按各加 0.05 对角约 0.824。另两款需核实通用公差。整排长距、脚位漂移、插拔力与反复受力比单孔差 0.02 更值得检查。优先按厂图统一孔径，再带实物 2×22、2×8 和 1×20 同时试插。孔放大时重算环宽，避免通过统一扩孔损失铜间距。
- **U_LVL。** [TI 当前型号资料](https://www.ti.com/lit/ds/symlink/sn74ahct125.pdf)确认 N 为 14 脚 PDIP。关联旧版机械页按 14 脚列取值。脚宽上限与标称厚度组合对角约 0.586，相对 0.85 − 0.08 = 0.77 有名义余量，厚度未采用极值。装正面时缺口向左、1 脚在左下。引线自然外张和脚根肩宽需按样品检查，不套用其他 14 脚封装。
- **J_BAT、J_MOTOR。** 厂图名义 0.90 × 0.80 尾脚对角约 1.204，推荐孔 1.50。本板两处与推荐孔名义相符。结合零件公差、切角与镀层实插，不能把典型尺寸当上限。图纸的不同认证额定值均不能替代整机限流。

### 四处模型字段差异

| 位号 | 原理图 3D Model Title | PCB 3D Model Title |
| --- | --- | --- |
| R7 | RES-TH_BD2.4-L6.3-P10.30-D0.6 | RES-TH_BD1.7-L3.5-P7.50-D0.5 |
| C1 | CAP-TH_BD8.0-P3.50-D0.6-FD_1 | CAP-TH_BD8.0-P3.50-D0.6-FD-H12.0 |
| C2 | CAP-TH_D8.0-H8.0-P3.50 | CAP-TH_BD8.0-P3.50-D0.6-FD-H12.0 |
| C8 | CAP-TH_D8.0-H8.0-P3.50 | CAP-TH_BD8.0-P3.50-D0.6-FD-H12.0 |

原理图与 PCB 的 FOOTPRINT 名称相符，3D 名称另行校正。R7 必须以板上 P7.62 和小体积件为准，C1、C2、C8 用最大包络复查。F1 与 U_BUCK 的占位排针模型不能代表保险座线束或整个稳压模块。任何封装更新后以 IPC 孔位及 DXF 对应实物重新验收。

### 装配意向的差额

- 第 14 行若只不装 J_BUZZER，4 个变为 3 个。保留板载 BZ1。第 20 行按 EC11 且暂不装屏幕电位器处理，2 个均先标预留。若 5 V 屏需要外部偏置，先解决 RV1，不能保证空装有字。J1 按 UBEC 使用需求另选。上述是装配意向，不生成替代采购量。
- 分离列出外置保险座、直流熔体、导线及应力释放，外置直流开关与母端线束、JP1/JP_5V/JP_SLP 的配套短路帽、已自备模块与插针、双舵机和编码器线束、屏幕排线及固定件。只核原有设计所需项，不追加任何电路元件。

