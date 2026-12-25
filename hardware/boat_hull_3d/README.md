# 智能小船 • 3D 打印船壳（A6 宽体版 & v3.2 标准版）

> **Smart Boat A6 最终装配版（`100 × 100 mm` 无孔载板）请优先查阅：[A6 专用宽体船壳与无孔压板说明 (A6_HULL.md)](A6_HULL.md)**（含 [hull_main_a6.stl](hull_main_a6.stl)、[pcb_a6_clamp.stl](pcb_a6_clamp.stl)、[pcb_fit_jig_a6.stl](pcb_fit_jig_a6.stl)、[deck_lid_12864_a6.stl](deck_lid_12864_a6.stl)、[deck_lid_blank_a6.stl](deck_lid_blank_a6.stl) 及校验脚本 [check_fit_a6.py](check_fit_a6.py)）。下方保留 v3.2 历史 `100 × 80 mm` 船壳文档，且船艉转向/船艏减摇鳍附件两版 100% 通用。

[**打开 A6 / v3.2 交互装配手册**](https://tianchaowen.github.io/smart_boat_system/hardware/boat_hull_3d/assembly_demo.html) · [播放 52 秒安装视频](https://tianchaowen.github.io/smart_boat_system/hardware/boat_hull_3d/assembly_demo.mp4?v=3.2) · [查看安装剖面图](assembly_v3.pdf)

[![智能小船 v3.2 减摇、转向及六步装配预览](assembly_demo.gif)](https://tianchaowen.github.io/smart_boat_system/hardware/boat_hull_3d/assembly_demo.html)

**[前鳍差动机构、装配尺寸与 PID 控制](FINS.md)** · 首屏展示两侧减摇鳍，拖动滑块或选择“自动 PID”。视频前 12 秒介绍前鳍，随后展示船艉转向和整船装配。v3.1 旧船壳的前舵机座不能直接沿用。旧版 PDF 不包含新版前舱。

**[船艉转向安装说明与五金清单](STEERING.md)** · 进入“转向联动”可拖动滑块（±34° 机械限位）、观察角度并回中。v3.0 已打印的旧壳需改孔或重打。剖面 PDF 沿用 v3.0，仅供核对舱内布局。

选择“分步装配”播放六步动画，或在“整船拆解”中拖动滑块控制间距。支持旋转、缩放、侧剖、透视和四步 USB 台架演示。默认载入 **A6 最终版（100×100 无孔 + 4 件压板 + 宽体船壳）**，并可切换 [B 混装](../archive/v3.0/esp32_carrier_pcb_v30_smt/README.md) 与 [A 全直插](../archive/v3.0/esp32_carrier_pcb_v30_dip/README.md) 载板及对应舱盖。

[下载交互网页](assembly_demo.html) 后可在支持 WebGL 2 的浏览器中离线打开。网页内嵌 Three.js r160（MIT）、A6 & v3.2 船壳和附件网格。PDF、MP4 需保留原目录结构。外购件、线束和运动路径为示意。旧版 ASSEMBLY_WALKTHROUGH.md 仅供回看，电气连接请以对应载板说明为准。

## 打印顺序

先打印 [前舱试件](test_fin_fit.stl) 和两只 [半轴摇臂](fin_crank.stl)。另需两根独立半轴、两根短连杆和四个球头。

船艉沿用 [舵轴臂](rudder_tiller.stl) 和 [柔性密封套座](boot_seat.stl)，请与船艉试件一起打印。

| 文件 | 尺寸 mm | 用途 |
|---|---|---|
| [pcb_fit_jig.stl](pcb_fit_jig.stl) | 100 × 80 × 8 | 低耗材试装框，先核对板外形、90 × 70 孔距和 Ø2.8 底孔，试拧螺钉 |
| [test_stern_fit.stl](test_stern_fit.stl) | 68 × 127.76 × 65 | 船艉局部，先试装轴套、联轴器、电机托槽和转向舵机。机身尾端可以越出截面 |
| [hull_main.stl](hull_main.stl) | 240 × 130 × 65 | 一体主船壳。打印平台需留裙边余量 |
| [deck_lid_blank.stl](deck_lid_blank.stl) | 187.9 × 115.9 × 7.25 | 无开窗盖，首次检漏或无屏时使用。外平面朝下打印 |
| [deck_lid_12864.stl](deck_lid_12864.stl) | 187.9 × 115.9 × 60.72 | 装屏盖，25° 斜面，72 × 40 窗口，88 × 65 孔距，Ø2.8 通孔。与无开窗盖二选一 |
| [rudder_and_fins.stl](rudder_and_fins.stl) | 151.4 × 40 × 46 | 共 4 个独立实体，可在切片器拆为零件。船艉舵架、舵片及两片减摇鳍 |

推荐从 PETG、0.20 mm 层高、4 道外壁、5 层顶底、15–20% 填充起步。主壳龙骨朝下，检查甲板内沿、轴管座、舵机桥位及斜罩悬垂。只在能取出的位置加支撑，避开细通道。裙边单侧名义间隙 0.35 mm，前段已避让上扬甲板。打印件需做尺寸和防渗验证。

## 装配顺序与尺寸边界

1. 船艉为 X=0，向船艏为 +X，船底为 Z=0。推进轴沿 Y=0，倾角 8°，Ø8.2 孔配 Ø8 轴套。先试穿扎带，再装电机，两个横向通道中心在 X=50 和 62。验算的 Ø25 × 50 圆柱从 X=30 沿轴线起算，联轴器按 Ø11 × 15。商品名 JGA25-370 无法确定实际减速箱、尾盖、编码器和引线长度，须量实物与轴伸。电机接线从侧面引出。
2. 船艉舵架中心 Y=0，舵轴在 X=−32，舵架固定孔距 28。船艉舵机位于 Y=+26，前鳍舵机横放在 X=178–191 的新托座上，输出轴朝船艉。先试装连杆再装载板。检查穿舱轴套、舵机拉杆和鳍轴密封。
3. 电池平台中心 X=122，高 8.2。按 75 × 38 × 22 的 2S 电池包预留，先在 X=98、146 的通道穿入 4–5 mm 宽的软绑带。扣头放在侧面，避免压伤电池。电池顶至 PCB 底为 9.8 mm，需扣除焊脚、绑带及绝缘垫。保险座线束固定耳位于 X=73、91，Y=−43.5。先穿线再装板。
4. PCB 元件面向上，LCD 插座朝船艏，电源端子及 USB 朝固定耳一侧。四根支柱在 X=60、150 和 Y=±35 交点。支柱顶由旧版 Z=28 升至 40，底孔 Ø2.8 深 10，先用试装框测试 M3 塑料用螺钉，避免硬拧开裂。装板前剪短焊脚。元件面上方按 21 mm 整体高度验算。插头、线弯及散热另留余量，直头 USB 建议在装船前使用。
5. 装屏从盖内侧对准开窗。按 93 × 70 × 15.8 屏幕外包络测试，核对实际孔距和排针方向。装屏盖需另配透明窗和密封件。取消了未对位的直通灯孔和传声槽，合盖后实测报警声和指示灯是否满足需要。
6. 舱盖为搭接裙边，另需固定、防溅密封。先用无开窗盖、等重配重和舱内干纸检查静态吃水、横倾和漏水，电子件和电池留在岸上。重新核对重心，确认没有渗漏再分阶段测试。模型未验证真实浮力、稳性或密封等级。

## 复查与改尺寸

[OpenSCAD 源码](smart_boat_hull.scad) 中 PART 可选 jig、test_stern、hull、blank、lid、appendages、tiller、boot、steering、fin_fit、fin_crank、fin_motion、assembly。assembly 只用于预览，BAT_SIZE 和 MOTOR_LEN 是验算包络，改变实物尺寸需同时调整托架和止挡。STL 使用 OpenSCAD 2021.01 导出。分别运行 python check_fit.py、python check_steering.py 和 python check_fins.py（依赖 trimesh、numpy、manifold3d）复核默认尺寸。所有 STL 通过封闭网格检查，名义包络相交测试通过。修改设计后需同步修改验算参数。
