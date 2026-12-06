# ESP32-S3 智能小船载板 PCB — 方案 B（嘉立创经济型 SMT + 手焊直插版，v2.3-SMT）

> **这是方案 A（全直插 DIY 版 [`hardware/esp32_carrier_pcb/`](../esp32_carrier_pcb/README.md)）的另选贴片版本。**  
> **外形尺寸（`100 × 80 mm`）、4 颗 M3 安装孔（`90 × 70 mm`）、电路原理、GPIO 引脚与 3D 打印船壳 v2.4 完全一致，可直接互换！**

---

## 1. 方案 A vs 方案 B 对比

| 对比项 | 方案 A（全直插 DIY，[`esp32_carrier_pcb/`](../esp32_carrier_pcb/README.md)） | **方案 B（嘉立创 SMT + 手焊直插，本目录）** |
|---|---|---|
| **适合人群** | 已有全套直插阻容、喜欢全部自己烙铁手焊 | **想省掉 16 颗阻容/二极管/三极管/电平芯片手焊，到手只焊大件接插件** |
| **嘉立创代贴元件** | 0 颗（仅打空 PCB 板） | **16 颗 Top 面贴片**（9 颗 0805 电阻 + 4 颗 0805 电容 + `Q1` SOT-23 + `D1` SMA + `U_LVL` SOIC-14） |
| **到手手焊元件** | 42 颗（全部直插） | **26 颗大件接插件/排母/排针/端子/电解电容/电位器/LED** |
| **立创基础库 / 扩展库** | — | **15 颗基础库（免换料费）** + 仅 `U_LVL`（`SN74AHCT125DR`）1 颗扩展库 |
| **3D 船壳兼容性** | 100% 兼容 `boat_hull_3d` v2.4 | 100% 兼容 `boat_hull_3d` v2.4（完全相同板框与定位孔） |
| **KiCad 7 DRC 验证** | 0 Error / 0 Unconnected | **0 Error / 0 Unconnected**（含 `F.Paste` 钢网层） |

---

## 2. 本目录文件清单（可直接上传嘉立创下单）

| 文件名 | 用途 |
|---|---|
| **`smart_boat_esp32_smt_jlcpcb_gerber.zip`** | 嘉立创 SMT 完整制板文件（含 `F_Cu`, `B_Cu`, `F_Mask`, `B_Mask`, **`F_Paste.gtp` 钢网层**, `F_Silkscreen`, `B_Silkscreen`, `Edge_Cuts`, `.drl` 钻孔文件） |
| **`JLCPCB_BOM.csv`** | 嘉立创经济型 SMT 专用 BOM（**仅含 16 颗贴片器件**，100% 实查立创编号，标准列 `Comment,Designator,Footprint,LCSC Part #`） |
| **`JLCPCB_CPL.csv`** | 嘉立创经济型 SMT 专用坐标文件（与 KiCad Gerber 原点微米级对齐，标准列 `Designator,Mid X,Mid Y,Layer,Rotation`） |
| **`THT_HAND_SOLDER_BOM.csv`** | 到手后需自备/手焊的 26 颗直插排母、排针、端子、电位器、电解电容清单 |
| `smart_boat_esp32_smt.kicad_pro` / `.kicad_sch` / `.kicad_pcb` | KiCad 7.0.11 完整工程文件（已灌铜并完成 DRC 校验） |
| `smart_boat_esp32_smt_pcb.pdf` / `smart_boat_esp32_smt_sch.pdf` | 顶底层走线 PDF 与原理图 PDF |
| `generate_pcb_smt.py` | 一键可复现生成脚本（生成工程、走线、BOM 与 CPL） |

---

## 3. 嘉立创 SMT 贴片清单一览（16 颗，100% 立创实查编号）

| 位号 | 规格 / 值 | 封装 | 数量 | 立创编号 (LCSC) | 器件库类型 | 说明 |
|---|---|---|---|---|---|---|
| `R1, R6, R9` | `10kΩ ±1% 125mW` | `0805` | 3 | **`C17414`** | 基础库 | UNI-ROYAL `0805W8F1002T5E`（电池分压上臂 / 蜂鸣器下拉 / DRV8833 STBY 下拉） |
| `R2` | `2.2kΩ ±1% 125mW` | `0805` | 1 | **`C17520`** | 基础库 | UNI-ROYAL `0805W8F2201T5E`（电池分压下臂，倍率 5.545） |
| `R3, R4` | `470Ω ±1% 125mW` | `0805` | 2 | **`C17710`** | 基础库 | UNI-ROYAL `0805W8F4700T5E`（红/绿 5mm LED 限流，3.3V 下 ~2.8mA） |
| `R5` | `1kΩ ±1% 125mW` | `0805` | 1 | **`C17513`** | 基础库 | UNI-ROYAL `0805W8F1001T5E`（`Q1` 基极限流） |
| `R7` | `47Ω ±1% 125mW` | `0805` | 1 | **`C17714`** | 基础库 | UNI-ROYAL `0805W8F470JT5E`（12864 背光限流，5V 下 ~40mA / 0.076W 安全） |
| `R12` | `4.7kΩ ±1% 125mW` | `0805` | 1 | **`C17673`** | 基础库 | UNI-ROYAL `0805W8F4701T5E`（DS18B20 单总线上拉） |
| `C3, C4, C5, C6` | `100nF 50V X7R` | `0805` | 4 | **`C49678`** | 基础库 | YAGEO `CC0805KRX7R9BB104`（5V / 3.3V / ADC / `U_LVL` 高频退耦） |
| `Q1` | `S9013 (J3) NPN` | `SOT-23` | 1 | **`C6749`** | 基础库 | JSCJ `S9013 J3`（Pin1=B, Pin2=E, Pin3=C，驱动 `BZ1` 与 `J_BUZZER` MH-FMD） |
| `D1` | `SS34 3A 40V` | `SMA (DO-214AC)` | 1 | **`C8678`** | 基础库 | MDD `SS34`（2S 锂电池输入防反接肖特基二极管） |
| `U_LVL` | `SN74AHCT125DR` | `SOIC-14` | 1 | **`C155176`** | 扩展库 | TI 四路 3.3V→5V 电平转换（用于 5V 12864 屏；**若暂不装 12864 或仅用 3.3V 屏，可在嘉立创下单页取消勾选此项以省去 1 项扩展库换料费**） |

---

## 4. 嘉立创经济型 SMT 下单流程（4 步）

1. **上传 Gerber**：打开嘉立创下单助手 / 官网 → PCB 下单 → 上传本目录的 **`smart_boat_esp32_smt_jlcpcb_gerber.zip`**（双面板、1.6 mm 板厚、默认 1 oz 铜厚即可）。
2. **勾选 SMT 贴片**：打开 **「需要 SMT 贴片」**，工艺选 **「经济型（单面 Top 贴片）」**，贴片数量选 **2 片**（省钱）或 5 片。
3. **上传 BOM 与坐标**：
   - BOM 文件上传 **`JLCPCB_BOM.csv`**
   - 坐标文件上传 **`JLCPCB_CPL.csv`**
   - 确认 10 行（共 16 颗元件）全部自动匹配立创料号；若暂不使用 5V 12864 液晶屏，可取消勾选 `U_LVL`（`C155176`），其余 15 颗均为**基础库零换料费**。
4. **付款前务必核对 3D 贴片预览（关键！）**：
   - **`D1` (`SS34` SMA)**：白色/银色**阴极横杠（K）朝下**（靠近丝印 `K` 与底部板边），阳极（A）朝上接 `SW_PWR`。
   - **`Q1` (`S9013` SOT-23)**：单脚（Pin 3 集电极 C）朝上，双脚（Pin 1 基极 B 在左下、Pin 2 发射极 E 在右下）朝下，与丝印圆点对齐。
   - **`U_LVL` (`SN74AHCT125DR` SOIC-14)**：芯片 **1 脚圆点 / 缺口在左下角**，与丝印圆点和左端缺口对齐。
   - 如个别器件在预览中旋转偏差 90°/180°，直接在嘉立创网页预览界面点击该器件旋转对齐后提交即可。

---

## 5. 到手后手焊直插件清单（26 颗）

收到嘉立创寄回的半成品板后，只需按 [`THT_HAND_SOLDER_BOM.csv`](THT_HAND_SOLDER_BOM.csv) 焊上直插接插件与大件即可上电调试：

- **排母与排针**：`U_S3_L / U_S3_R`（1×22P 排母×2）、`U_DRV_L / U_DRV_R`（1×8P 排母×2）、`J_MPU`（1×8P 排母）、`J_LCD`（1×20P 排母）、`J_MENC`（1×6P）、`J_EC11`（1×4P）、`J_TEMP / J_FIN / J_RUDDER / J_BUZZER / JP_LCD_PWR`（1×3P×5）、`SW_PWR / JP_SLP / JP_5V`（1×2P×3）
- **大件与电源**：`J_BAT / J_MOTOR`（5.08 mm 2P 螺钉端子×2，**仅限 2S 7.4V 锂电池！**）、`U_BUCK`（XL63070 模块，装板前仅短接 5V 焊盘）、`C1`（470µF/25V）、`C2`（470µF/16V）
- **电位器与声光**：`J_WATER / RV1`（10kΩ 3362P 电位器×2）、`D_OK / D_ALM`（5mm 绿/红 LED）、`BZ1`（5V 有源蜂鸣器，若使用三针 MH-FMD 模块接 `J_BUZZER` 可不焊 `BZ1`）

> 装船与 USB 台架调试步骤请直接参考在线 3D 装船动画：**[assembly_demo.html](https://tianchaowen.github.io/smart_boat_system/hardware/boat_hull_3d/assembly_demo.html)** 与方案 A 文档 [`hardware/esp32_carrier_pcb/README.md`](../esp32_carrier_pcb/README.md)。
