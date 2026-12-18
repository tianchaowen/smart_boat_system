# 船舶多系统数字孪生控制与故障监测报警平台

面向《自动控制原理 / 自动控制系统设计实践》开发的**微型智能船体三路 PID 控制、多系统故障监测与网页 3D 数字孪生平台**，配套最新 **Smart Boat A6 最终装配版载板**（`100 × 100 mm` 双路独立 5V 供电）与历史 **ESP32-S3 Carrier PCB v3.0 / 240 mm 一体 3D 打印船壳 v3.2**。

[**打开 v3.2 交互装配手册**](https://tianchaowen.github.io/smart_boat_system/hardware/boat_hull_3d/assembly_demo.html?v=3.2) · [播放 52 秒安装视频](https://tianchaowen.github.io/smart_boat_system/hardware/boat_hull_3d/assembly_demo.mp4?v=3.2) · [查看安装剖面图](hardware/boat_hull_3d/assembly_v3.pdf)

[![智能小船 v3.2 减摇、转向及六步装配预览](hardware/boat_hull_3d/assembly_demo.gif)](https://tianchaowen.github.io/smart_boat_system/hardware/boat_hull_3d/assembly_demo.html?v=3.2)

[Smart Boat A6 最终装配版载板](hardware/A6_%E6%9C%80%E7%BB%88%E7%89%88/%E5%85%88%E8%AF%BB%E6%88%91.md) · [v3.2 前鳍联动与横滚 PID 控制](hardware/boat_hull_3d/FINS.md) · [v3.1 船艉转向联动与安装清单](hardware/boat_hull_3d/STEERING.md)。

> **快速交接与全流程部署**：如需在其他环境或交由其他智能体引导软硬件部署，请直接查阅完整交接文档 **[docs/DEPLOYMENT_HANDOFF.md](docs/DEPLOYMENT_HANDOFF.md)**。

---

## 核心特性

1. **三路抗饱和 PID 闭环控制（20 Hz）**
   - **航向控制**：`Yaw → 转向舵机 (±35°)`
   - **主动减摇鳍横摇控制**：`Roll → 减摇鳍舵机 (±30°)`（支持在线一键启停对比）
   - **推进转速控制**：`RPM → 直流电机 PWM (0~100%)`
2. **双层故障诊断与随机演练引擎**
   - **单通道层**：7 路物理量实时检测 **断线、越限、数值卡死、零点漂移、毛刺突变** 五类故障；自动识别 A6 载板 `2S` 锂电自适应电压门限（`6.6 / 7.0 / 8.6 / 9.6 V`）。
   - **多系统状态机层**：覆盖主机冷却不足、舱底进水与排水泵 4 步状态机、海浪超限 vs 减摇鳍卡滞、主电源失电与备用发电 4 步切换状态机、推进离合器意外脱开、舵机液压驱动不足等 7 大场景；支持 **🎲 随机突发事件、🙈 答辩盲测揭晓、▶ 自动演练**。
3. **高清原生 Canvas 3D 数字孪生**
   - 7 站位参数化深 V 无人艇三维建模与实时光照、5 组水上/水下相机视角预设、4 套海上场景（近海航道 / 港口水域 / 远洋风暴 / 夜间雷达）及 4 种航行操纵任务（定航保持 / S型巡航 / Z形操纵 / 回转盘旋）。
4. **双下位机固件支持**
   - **ESP32-S3-N16R8（Wi-Fi UDP + 串口双模，适配 Smart Boat A6 最终装配版）**：[`firmware/ship_mcu_controller/ship_mcu_controller.ino`](firmware/ship_mcu_controller/ship_mcu_controller.ino)（配套指南 [`docs/HARDWARE_GUIDE.md`](docs/HARDWARE_GUIDE.md)，已适配 `10k/1.8k` 隔离开关电池分压、`22k+W103` 水位 ADC 校准、50Hz 硬件 LEDC 舵机 PWM、MPU6050 互补滤波与 DS18B20 CRC-8 校验）
   - **STM32F103C8T6（Keil5 单文件版，主推桌面联调）**：[`firmware/stm32f103_keil/main.c`](firmware/stm32f103_keil/main.c)（配套指南 [`docs/STM32_KEIL_GUIDE.md`](docs/STM32_KEIL_GUIDE.md)）
5. **完整开源硬件（最新 A6 载板 + 历史 v3.0 载板 + 3D 打印船模 v3.2）**
   - **最新主推 · Smart Boat A6 最终装配版（嘉立创 EDA 专业版 + SMT 代焊 + 手焊直插）**：[`hardware/A6_最终版/`](hardware/A6_%E6%9C%80%E7%BB%88%E7%89%88/%E5%85%88%E8%AF%BB%E6%88%91.md)（`100 × 100 mm` 双层板、无四角安装孔，含 `A6_Gerber.zip`、40 件 SMT 代焊 BOM/坐标、全板 81 器件清单及 273 焊盘引脚网络；双路独立 5V：`XL63070` 逻辑电源 + `TPS56339DDCR` 舵机独立降压、`AO4407A` P-MOS 防反接、`AO3401A/AO3400A` 隔离 `10k/1.8k` 电压检测、`R34=22k`+`W103` 水位分压、固定 5V `SN74AHCT125DR` 屏显，**仅限 2S 7.4V 锂电池，无板载总开关**）。
   - **历史归档 · 载板 PCB v3.0 方案 A / 方案 B（KiCad 9，`100 × 80 mm`）**：[`hardware/esp32_carrier_pcb/`](hardware/esp32_carrier_pcb/README.md)（全直插）与 [`hardware/esp32_carrier_pcb_smt/`](hardware/esp32_carrier_pcb_smt/README.md)（经济型 SMT）。
   - **3D 打印船模 v3.2**：[`hardware/boat_hull_3d/`](hardware/boat_hull_3d/README.md)（注：当前 v3.2 船壳支柱按历史 `100 × 80 mm` / `90 × 70 mm` 孔距设计，装入 `100 × 100 mm` A6 载板前需另行改壳或做桌面台架联调）。

---

## 快速启动（上位机与仿真平台）

```bash
# 1. 安装依赖
pip install -r requirements.txt

# 2. 运行单元与集成测试
python3 -m unittest discover -s tests -v

# 3. 启动监控平台（默认监听 http://0.0.0.0:5050）
python3 -m backend.app
```

浏览器访问 `http://127.0.0.1:5050/` 即可体验内置物理仿真模式，或通过右上角连接 `STM32 / ESP32` 真实硬件。
