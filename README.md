# 船舶多系统数字孪生控制与故障监测报警平台

## v3.1-dip 集成入口

- [选定打样版 Closeout](hardware/esp32_carrier_pcb_v31_dip/Closeout_UNVERIFIED/) 为 100×80 mm 双层 DIP 载板。父目录旧工程与 [12 月 23 日复核快照](hardware/esp32_carrier_pcb_v31_dip/review/) 仅供历史追溯，禁止混用或据此制板。选定版仍未完成实物、功能、载流、温升和订单光绘比对。
- [独立固件与配置](firmware/ship_mcu_controller_v31_dip/) 使用 ESP32-S3 N16R8、Arduino-ESP32 3.2.1 和 ArduinoJson 7.4.2。默认串口 115200、GPIO4 模拟水位。Closeout 可选 GPIO10/11 旋钮，与 GPIO42/41 电机反馈独立。按文档准备本地 include/boat_wifi.h 后用 PowerShell 运行 `./firmware/build-v31.ps1` 编译水位和 Wi-Fi 四组合。根目录 PlatformIO 仍构建 [A6 原固件](firmware/ship_mcu_controller/)。
- [后端](backend/) 和 [网页](frontend/) 沿用主线。运行 `python -m pip install -r requirements.txt` 和 `python -m unittest discover -s tests -v` 进行离线检查。[硬件目录](hardware/) 还保留其他板型和船壳，以下 A6 装配、接线与供电说明仅适用于相应版本。

## 原平台与 A6 资料

面向《自动控制原理 / 自动控制系统设计实践》开发的**微型智能船体三路 PID 控制、多系统故障监测与网页 3D 数字孪生平台**，配套 **Smart Boat A6 最终装配版载板**（`100 × 100 mm` 双路独立 5V 供电）与历史 **ESP32-S3 Carrier PCB A v3.0、B v3.1 / 240 mm 一体 3D 打印船壳 v3.2**。

[**打开 v3.2 交互装配手册**](https://tianchaowen.github.io/smart_boat_system/hardware/boat_hull_3d/assembly_demo.html?v=3.2) · [播放 52 秒安装视频](https://tianchaowen.github.io/smart_boat_system/hardware/boat_hull_3d/assembly_demo.mp4?v=3.2) · [查看安装剖面图](hardware/boat_hull_3d/assembly_v3.pdf)

[![智能小船 v3.2 减摇、转向及六步装配预览](hardware/boat_hull_3d/assembly_demo.gif)](https://tianchaowen.github.io/smart_boat_system/hardware/boat_hull_3d/assembly_demo.html?v=3.2)

[Smart Boat A6 最终装配版载板](hardware/A6_%E6%9C%80%E7%BB%88%E7%89%88/%E5%85%88%E8%AF%BB%E6%88%91.md) · [A6 专用宽体船壳与无孔压板](hardware/boat_hull_3d/A6_HULL.md) · [v3.2 前鳍联动与横滚 PID 控制](hardware/boat_hull_3d/FINS.md) · [v3.1 船艉转向联动与安装清单](hardware/boat_hull_3d/STEERING.md)。

> **快速交接与全流程部署**：如需在其他环境或交由其他智能体引导软硬件部署，请直接查阅完整交接文档 **[docs/DEPLOYMENT_HANDOFF.md](docs/DEPLOYMENT_HANDOFF.md)**。

---

## 核心特性

1. **三路抗饱和 PID 闭环控制（20 Hz）与安全联锁**
   - **航向控制**：`Yaw → 转向舵机 (±34° 机械硬限位，10:16 四连杆实际舵片 +20.2°~-20.7°)`
   - **主动减摇鳍横摇控制**：`Roll → 船艏差动减摇鳍舵机 (±30°)`（支持在线一键启停对比）
   - **推进转速控制**：`RPM → 直流电机 PWM (0~100%)`（**上电默认锁定电机**，须手动解锁；支持**3.0 s 通信看门狗断联急停**、一键远程急停锁存与解除、以及 ≥10.5 V 过压硬断电）
   - **舵机独立调试、机械校准与掉电保存**：进入独立调试自动锁定推进电机，支持双舵中位脉宽（µs）、零点微调、软限位与反向配置，并同步持久化至 **ESP32 NVS (`Preferences`)** 与上位机本地 JSON。
   - **MPU6050 故障保护**：固件实时监测 I2C 掉线/超时、`WHO_AM_I`、全 0/全 0xFF、加速度模长越界、六轴数值卡死与 NaN，故障时自动执行 9 脉冲 I2C 总线恢复、**立即将舵机与减摇鳍回中 0° 并锁定推进电机**。
2. **双层故障诊断与随机演练引擎**
   - **单通道层**：7 路物理量实时检测 **断线、越限、数值卡死、零点漂移、毛刺突变** 五类故障；自动识别 A6 载板 `2S` 锂电自适应电压门限（`6.6 / 7.0 / 8.6 / 9.6 V`）及安全联锁报警（`ESTOP_ACTIVE / LINK_LOST / MPU_FAULT`）。
   - **多系统状态机层**：覆盖主机冷却不足、舱底进水与排水泵 4 步状态机、海浪超限 vs 减摇鳍卡滞、主电源失电与备用发电 4 步切换状态机、推进离合器意外脱开、舵机液压驱动不足等 7 大场景；支持 **🎲 随机突发事件、🙈 答辩盲测揭晓、▶ 自动演练**。
3. **A6 硬件同步 3D 数字孪生与交互装配手册**
   - 网页实时 3D 数字孪生（[`frontend/boat3d.js`](frontend/boat3d.js)）与交互装配手册（[`hardware/boat_hull_3d/assembly_demo.html`](hardware/boat_hull_3d/assembly_demo.html)）均已同步 **A6 宽体船壳（240×160 mm）、100×100 无孔 81 器件载板、4 件无孔压板、船艏差动减摇鳍与船艉 10:16 转向舵片运动学** 及安全联锁状态 HUD。
4. **双下位机固件支持**
   - **ESP32-S3-N16R8（Wi-Fi UDP + 串口双模，适配 Smart Boat A6 最终装配版）**：[`firmware/ship_mcu_controller/ship_mcu_controller.ino`](firmware/ship_mcu_controller/ship_mcu_controller.ino)（配套指南 [`docs/HARDWARE_GUIDE.md`](docs/HARDWARE_GUIDE.md)，已适配 `10k/1.8k` 隔离开关电池分压、`22k+W103` 水位 ADC 校准、50Hz 硬件 LEDC 舵机 PWM、NVS 参数持久化、3s 断联急停、MPU6050 I2C 恢复与保护及 DS18B20 CRC-8 校验）
   - **STM32F103C8T6（Keil5 单文件版，主推桌面联调）**：[`firmware/stm32f103_keil/main.c`](firmware/stm32f103_keil/main.c)（配套指南 [`docs/STM32_KEIL_GUIDE.md`](docs/STM32_KEIL_GUIDE.md)，已同步 `±34°` 转向限位）
5. **完整开源硬件（A6 载板 + A6 专用宽体船壳与无孔压板 + 历史载板 A v3.0、B v3.1 与船模 v3.2）**
   - **最新主推 · Smart Boat A6 最终装配版**：[`hardware/A6_最终版/`](hardware/A6_%E6%9C%80%E7%BB%88%E7%89%88/%E5%85%88%E8%AF%BB%E6%88%91.md)（`100 × 100 mm` 无安装孔，含 Gerber/SMT BOM/81 器件清单/引脚网络；**仅限 2S 7.4V 锂电池**）。
   - **A6 专用宽体船壳与无孔载板固定结构**：[`hardware/boat_hull_3d/A6_HULL.md`](hardware/boat_hull_3d/A6_HULL.md)（`240 × 160 × 65 mm` 宽体船壳 + 4 组避让 421 焊盘的机内承托台与平打无孔压板 `pcb_a6_clamp.stl` + `pcb_fit_jig_a6.stl` 试装框 + `check_fit_a6.py` 全行程零干涉校验，100% 复用 v3.1 船艉转向与 v3.2 船艏减摇鳍附件）。
   - **历史四孔载板（100 × 80 mm）**：[方案 A v3.0 全直插](hardware/esp32_carrier_pcb/README.md) · [方案 B v3.1 混装，支持外接 UBEC](hardware/esp32_carrier_pcb_smt/README.md) · [方案 B v3.0 归档](hardware/esp32_carrier_pcb_smt/archive-v3.0/README.md) · [3D 船模 v3.2](hardware/boat_hull_3d/README.md)。

---

## 快速启动（上位机与仿真平台）

```bash
# 1. 安装依赖
pip install -r requirements.txt

# 2. 运行单元与集成测试
python3 -m unittest discover -s tests -v

# 3. 启动监控平台（默认监听 http://127.0.0.1:5050）
python3 -m backend.app
```

浏览器访问 `http://127.0.0.1:5050/` 即可体验内置物理仿真模式，或通过右上角连接 `STM32 / ESP32` 真实硬件。

默认仅允许本机访问。若需局域网控制，可在可信隔离网络中显式指定上位机的网卡地址，例如 `BOAT_HOST=192.168.1.20 python3 -m backend.app`。控制接口无需登录，能访问服务的设备可发送控制指令。请勿暴露到公网，详见[部署说明](docs/DEPLOYMENT_HANDOFF.md)。
