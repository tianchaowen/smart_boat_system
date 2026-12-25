# Smart Boat A6 专用宽体船壳与无孔载板固定结构说明

专为 **[Smart Boat A6 最终装配版载板](../esp32_carrier_pcb_a6/先读我.md)**（`100 × 100 × 1.6 mm`、**0 颗安装孔**、`J5` GY-521 向左舷悬伸约 `13.5 mm`）设计的参数化 3D 打印宽体船壳与免打孔压板结构（源码：[smart_boat_hull_a6.scad](smart_boat_hull_a6.scad)）。

## 核心设计特点

1. **100% 复用 v3.1 转向与 v3.2 船艏减摇鳍附件**
   - 船长保持 `240 mm`，轴系倾角 `8°`、外挂舵架（`X = -32`）、转向舵机座（`X = 22, Y = +26`）、前鳍舵机座（`X = 178..191`）与前鳍穿舱轴（`X = 172, Z = 22`）坐标与 v3.2 完全一致。
   - 中段船壳（`X = 0..144`）加宽至 **`160 mm`**（`half_deck = 80 mm`），在 `X = 144..153` 平滑收腰至 `half_chine = 45 mm`，既容纳 `100 × 100 mm` A6 载板及 `J5` GY-521 向左舷 `+Y` 悬伸至 `Y = +63.5 mm`，又为船艏减摇鳍片（`|Y| = 57..79 mm`）留出充足零干涉净空。
   - 直接复用 [rudder_and_fins.stl](rudder_and_fins.stl)、[rudder_tiller.stl](rudder_tiller.stl)、[boot_seat.stl](boot_seat.stl) 与 [fin_crank.stl](fin_crank.stl)。

2. **无孔载板 4 组避让承托台 + 板外 M3 压板（全板 81 器件 / 421 焊盘零干涉）**
   - A6 载板四角无安装孔，船壳内集成 **4 组机内承托台**（顶面严格齐平 `Z = 40.0 mm`，下方避开全部直插焊脚）与 **L 型平面定位挡墙**（单边间隙 `0.35 mm`，防转防位移）。
   - 在 PCB 轮廓（`X = 55..155, Y = -50..+50`）**外侧**设置 4 颗 M3 压板螺柱（顶面 `Z = 41.5 mm`，提供 `0.1 mm` 预紧压合力，Ø2.8 底孔配 M3×8 自攻/机丝螺钉）：

| 压板件号 | 位置 | 板外 M3 螺柱坐标 `(X, Y)` mm | PCB 压紧区 `(u, v)` mm | 实测最近器件/焊盘净距 | 底部承托台距直插引脚净距 |
|---|---|---|---|---|---|
| **C1** | 艉左舷 | `(49.5, +43.0)` | `u=[0.0, 8.0], v=[3.0, 11.0]` | **15.17 mm** (`TP3`) | **16.70 mm** (`RV2`) |
| **C2** | 艉右舷 | `(49.5, -44.5)` | `u=[0.0, 6.5], v=[90.5, 98.5]` | **3.68 mm** (`Q2` 本体) | **10.57 mm** (`U4`) |
| **C3** | 艏左舷 | `(160.5, +27.5)` | `u=[93.0, 100.0], v=[18.5, 26.5]` | **4.00 mm** (`J3` 排母本体) | **3.71 mm** (`R12`) |
| **C4** | 艏右舷 | `(160.5, -42.5)` | `u=[96.0, 100.0], v=[90.0, 94.8]` | **1.21 mm** (`TP4` 平面焊盘) | **6.43 mm** (`D3`) |

   - `pcb_a6_clamp.stl` 4 件压板底面均完全平齐，**平放免支撑直打**，打印耗时约 10 分钟（`1.64 cm³`）。
   - 左舷 `X = 122..144, Y = +50..+64` 保持 100% 敞口，允许 A6 载板带 `J5` GY-521 整体垂直直落舱内。

## A6 专用打印件清单

| 文件 | 尺寸 (mm) | 体积 (cm³) | 实体数 | 用途 |
|---|---|---|---|---|
| [pcb_fit_jig_a6.stl](pcb_fit_jig_a6.stl) | `124.2 × 114.0 × 12.2` | 19.31 | 1 | **优先试打**：低耗材无孔载板试装框，也可兼作桌面 USB 台架底座 |
| [pcb_a6_clamp.stl](pcb_a6_clamp.stl) | `40.5 × 20.0 × 3.6` | 1.64 | 4 | 无孔载板 4 件套平打压板（配 4 颗 M3×8 螺丝） |
| [hull_main_a6.stl](hull_main_a6.stl) | `240.0 × 160.0 × 65.0` | 300.40 | 1 | A6 专用宽体主船壳（平底龙骨朝下打印） |
| [deck_lid_blank_a6.stl](deck_lid_blank_a6.stl) | `187.9 × 141.9 × 7.25` | 67.71 | 1 | A6 宽体无开窗试水检漏盖（外平面朝下打印） |
| [deck_lid_12864_a6.stl](deck_lid_12864_a6.stl) | `187.9 × 141.9 × 60.72` | 93.99 | 1 | A6 宽体 25° 倾斜 12864 仪表盖（与无窗盖二选一） |

> 转向与减摇附件直接打印 [rudder_and_fins.stl](rudder_and_fins.stl)、[rudder_tiller.stl](rudder_tiller.stl)、[boot_seat.stl](boot_seat.stl)、[fin_crank.stl](fin_crank.stl)。

## 导出与全量几何复核命令

```bash
cd hardware/boat_hull_3d
openscad -o hull_main_a6.stl      -D 'PART="hull_a6"'  smart_boat_hull_a6.scad
openscad -o pcb_a6_clamp.stl      -D 'PART="clamp_a6"' smart_boat_hull_a6.scad
openscad -o pcb_fit_jig_a6.stl    -D 'PART="jig_a6"'   smart_boat_hull_a6.scad
openscad -o deck_lid_12864_a6.stl -D 'PART="lid_a6"'   smart_boat_hull_a6.scad
openscad -o deck_lid_blank_a6.stl -D 'PART="blank_a6"' smart_boat_hull_a6.scad

# 全量几何 + A6 421 焊盘避让 + 转向 69 位 (-34..+34°) + 减摇鳍 61 位 (-30..+30°) 零干涉校验
python3 check_fit_a6.py

# 将最新 A6 STL 与 81 器件同步到 3D 交互装配手册
python3 sync_a6_demo.py
```
