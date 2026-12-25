# 船舶多系统数字孪生控制与故障监测报警平台 — 完整部署与交接说明文档

> **给接收本文件的智能体（AI Agent Handoff Prompt）**：
> 你好！用户正在部署《自动控制原理 / 自动控制系统设计实践》（哈尔滨工程大学 智能科学与工程学院）课程项目 **smart_boat_system**。本项目代码已全部开发并通过单元测试验证完毕。请你基于本文档提供的完整架构、目录清单、软硬件参数、逐针脚接线表与排障指南，**一步一步引导用户完成上位机运行、Keil5 固件编译烧录、硬件安全接线及答辩联调演示**。引导时请保持步骤清晰，每完成一步让用户确认现象后再进入下一步。

---

## 一、 项目概况与当前硬件配置

### 1.1 系统总体架构
平台采用 **“单片机下位机硬闭环 + Python Flask 上位机故障诊断 + 网页原生 Canvas 3D 数字孪生”** 三层架构，支持 **内置物理仿真 / USB 串口（115200 bps） / Wi-Fi UDP（8888/8889）** 三模无缝切换：
1. **三路抗饱和 PID 闭环控制（20 Hz / 50 ms）**：
   - **航向环**：`heading (Yaw) → 转向舵角 rudder_angle (±35°)`
   - **横摇减摇鳍环**：`roll → 主动减摇鳍角 fin_angle (±30°)`（支持在线启停对比）
   - **主机转速环**：`rpm → 推进电机占空比 motor_pwm (0~100%)`
2. **双层故障监测与报警体系**：
   - **单通道传感器层（7 路通道 × 5 类故障）**：实时监测 `heading`、`roll`、`pitch`、`rpm`、`temp`、`water_level`、`voltage` 的 **断线（`DISCONNECT`）、越限（预警/严重）、数值卡死（`STUCK`）、零点漂移（`DRIFT`）、毛刺突变（`SPIKE`）**。
   - **船舶多系统联合状态机层（7 大场景 + 2 套分步状态机）**：主机冷却流量不足 vs 异常高温、舱底进水与排水泵 4 步状态机（含供电失压与排水不足分支）、海浪超限 vs 减摇鳍卡滞独立并发、主电源失电与备用发电 4 步切换状态机、推进离合器意外脱开 vs 主动空挡、舵机高负载液压旁通跟踪滞后；支持 **一键随机突发事件、答辩盲测揭晓、12 秒自动演练**。
3. **网页端 3D 数字孪生**：7 站位流线型深 V 无人艇模型（水上/水下 5 视角预设）、4 套海上环境场景（近海航道 / 港口水域 / 远洋风暴 / 夜间雷达）、4 种航行操纵任务（定航保持 / S型巡航 / Z形操纵 / 回转盘旋）、7 列面积渐变趋势卡片与交互式多通道示波器。

### 1.2 用户手头实际硬件清单（主推部署方案）
用户当前实际拥有的桌面联调硬件如下（已为其定制专属单文件固件 `firmware/stm32f103_keil/main.c`）：
- **主控与工具**：蓝色 `STM32F103C8T6` 最小系统板 + `ST-Link` 下载器 + `USB 转 TTL 模块`（如 CH340）+ **Keil5 (MDK-ARM)** 开发环境
- **姿态传感器**：`MPU6050` 模块 × 1
- **舵机**：`SG90` 微型舵机 × 1（默认配置为**主动减摇鳍舵机**，随横摇角实时反向偏转纠偏）
- **推进动力**：**不带编码器的直流马达** × 1 + `TB6612FNG` 电机驱动模块 × 1
- **声光与阻容辅材**：红/绿 LED、蜂鸣器、杜邦线、电阻电容若干（电池 `7.4V` 或 `12V` 暂定，固件已做无电池/7.4V/12V 自适应）

*(注：仓库主推 PCB 载板方案已升级为 **Smart Boat A6 最终装配版** `hardware/esp32_carrier_pcb_a6/`，对应 ESP32-S3 固件 `firmware/ship_mcu_controller/ship_mcu_controller.ino` 已完整适配 A6 的双路 5V 电源、`10k/1.8k` 隔离开关电池分压、`22k+W103` 水位分压与 50Hz 硬件 LEDC 舵机 PWM，详参 `docs/HARDWARE_GUIDE.md` 与 `hardware/esp32_carrier_pcb_a6/先读我.md`。)*

---

## 二、 项目目录结构与核心文件索引

项目根目录：`smart_boat_system/`

```text
smart_boat_system/
├── requirements.txt                         # Python 依赖：flask>=2.3.0, pyserial>=3.5
├── README.md                                # 项目总览说明
├── backend/                                 # Python Flask 上位机后端
│   ├── __init__.py
│   ├── app.py                               # Flask HTTP 路由与 /api/stream SSE 10Hz 推流入口（默认端口 5050）
│   ├── serial_manager.py                    # 仿真 / USB 串口 / Wi-Fi UDP 三模调度与线程安全管理
│   ├── simulator.py                         # 船体二阶横摇/航向动力学、7 大多系统故障仿真、18 类随机事件池、4 种航行任务
│   ├── fault_detector.py                    # 5 类传感器故障检测 + 7 大多系统联合诊断与排水/备电分步状态机（含 A6 2S 自适应阈值）
│   └── protocol.py                          # 7 路通道量程/报警阈值、A6 载板电气参数及单行 JSON 协议编解码
├── frontend/                                # 纯原生前端（零外部 CDN 依赖，离线可用）
│   ├── index.html                           # 驾控台页面骨架、SVG 罗盘与 2D 深 V 横摇剖面船模
│   ├── styles.css                           # 深海玻璃拟态面板、7 列单行传感器卡片、战术按钮与状态机步进条样式
│   ├── app.js                               # SSE 实时渲染、面积渐变 Sparkline、十字准星示波器、A6/2S 状态显示与控制交互
│   └── boat3d.js                            # 原生 Canvas 高清 3D 渲染引擎（深 V 船体、法线光照、4 海洋场景、浮标尾流）
├── firmware/                                # 单片机下位机固件
│   ├── stm32f103_keil/
│   │   └── main.c                           # 【桌面台架】STM32F103C8T6 Keil5 单文件固件（仅依赖 stm32f10x.h）
│   └── ship_mcu_controller/
│       └── ship_mcu_controller.ino          # 【A6 载板主用】ESP32-S3-N16R8 Wi-Fi UDP + 串口双模固件（适配 Smart Boat A6）
├── hardware/
│   ├── esp32_carrier_pcb_a6/                           # 【最新】Smart Boat A6 100×100mm 嘉立创 EDA 工程、Gerber、SMT BOM/坐标与引脚网表
│   ├── archive/v3.0/                        # 历史归档：A 全直插、B 混装，各自独立的 KiCad 工程
│   ├── esp32_carrier_pcb_v31_smt/               # 方案 B v3.1 混装载板，支持外接 UBEC
│   └── boat_hull_3d/                        # 3D 打印船壳 v3.2 (按历史 100×80mm 载板设计)
├── docs/                                    # 配套工程文档
│   ├── DEPLOYMENT_HANDOFF.md                # 本文档（跨智能体完整部署交接指南）
│   ├── STM32_KEIL_GUIDE.md                  # STM32F103C8T6 + Keil5 接线与建工程专篇
│   ├── ASSEMBLY_GUIDE.md                    # Smart Boat A6 焊接顺序、三层上电与联调指南
│   ├── BOM_CHECKLIST.md                     # Smart Boat A6 SMT 代焊 + 转自焊 + 自备件清单
│   ├── HARDWARE_GUIDE.md                    # Smart Boat A6 双路 5V 电源架构、引脚表、ADC 标定与 TP1~TP9 核查
│   ├── COURSE_REPORT.md                     # 课程设计实践报告 Markdown 版
│   └── 自动控制系统设计实践报告.docx        # 课程设计实践报告 Word 排版版
└── tests/
    └── test_platform.py                     # 单元、集成与 A6 PCB/固件一致性自动化测试套件
```

---

## 三、 第一步：上位机与网页端部署流程（PC 端）

无论在 Linux、Windows 还是 macOS 上，均按以下步骤部署上位机：

### 3.1 环境准备与依赖安装
要求 **Python 3.9+**（推荐 3.10~3.12）：

```bash
cd smart_boat_system

# 可选：创建虚拟环境
python3 -m venv .venv
# Linux/macOS 激活：source .venv/bin/activate
# Windows PowerShell 激活：.\.venv\Scripts\Activate.ps1

# 安装依赖（仅需 flask 与 pyserial）
pip install -r requirements.txt
```

### 3.2 运行自动化自检（必做验证）
启动前先运行测试套件确认环境完好：

```bash
python3 -m unittest discover -s tests -v
# Windows 若无 python3 命令则用：python -m unittest discover -s tests -v
```
- **预期输出**：`Ran 9 tests in ~0.09s` 且末尾显示 **`OK`**。

### 3.3 启动监控服务并访问网页
```bash
python3 -m backend.app
```
- 默认监听 `http://127.0.0.1:5050`（若 5050 端口被占用，Linux/macOS 可用 `PORT=5060 python3 -m backend.app`，Windows PowerShell 可用 `$env:PORT=5060; python -m backend.app`）。
- 旧部署若依赖局域网访问，需显式设置 `BOAT_HOST`。例如上位机网卡地址为 `192.168.1.20` 时，Linux/macOS 使用 `BOAT_HOST=192.168.1.20 python3 -m backend.app`，PowerShell 使用 `$env:BOAT_HOST="192.168.1.20"; python -m backend.app`。浏览器访问 `http://192.168.1.20:5050/`。
- **安全提示**：`BOAT_HOST=0.0.0.0` 会监听所有 IPv4 接口。控制接口未经身份验证，任何可达设备都能发出控制指令。仅在可信隔离网络使用，并用防火墙限制来源，禁止公网暴露。
- 未设置 `BOAT_HOST` 时仅监听本机，空值或无效 IPv4 格式会中止启动。PowerShell 在停止服务后用 `Remove-Item Env:BOAT_HOST` 清除设置，再重新启动即可恢复默认。
- 本机浏览器打开 **`http://127.0.0.1:5050/`**：
  - 无需接任何硬件，页面默认处于 `内置仿真模式`（右上角显示绿色 `● 数据流正常`，刷新率约 `10.0 Hz`）。
  - 同一局域网其他电脑/平板可通过 `http://<本机局域网IP>:5050/` 访问（需防火墙放行 5050 端口且网络未开启 AP 隔离）。

### 3.4 操作系统串口权限准备（连接 STM32 前检查）
- **Windows**：插入 USB 转 TTL（如 CH340）后，打开“设备管理器 → 端口 (COM 和 LPT)”，确认识别出 `COM3` / `COM4` 等端口（若显示黄色感叹号需安装 CH340 驱动）。**切记关闭 Keil 自带串口窗口或串口调试助手，否则串口被占用会导致网页连接失败！**
- **Linux**：插入 USB 转 TTL 后通常为 `/dev/ttyUSB0` 或 `/dev/ttyACM0`。若提示 `Permission denied`，执行：
  ```bash
  sudo usermod -aG dialout $USER
  # 临时立即生效可执行：sudo chmod 666 /dev/ttyUSB0
  ```

---

## 四、 第二步：STM32F103C8T6 下位机编译与烧录（Keil5）

固件源码位于 `firmware/stm32f103_keil/main.c`。该文件**仅依赖 CMSIS 核心头文件 `stm32f10x.h` 与标准 C 库**（直接操作寄存器，不依赖任何外部 SPL/HAL `.c` 驱动文件），消除了缺头文件的常见报错。

### 4.1 Keil5 建工程方法（二选一）

#### 方法 A：复用现有标准库工程模板（如江协科技 / 正点原子 STM32F103C8T6 模板）
1. 复制一份平时能正常编译的 `STM32F103C8T6` 工程模板。
2. 将 `firmware/stm32f103_keil/main.c` 的全部内容覆盖到工程的 `User/main.c` 中。
3. 点击工具栏 **Options for Target（魔术棒图标）**：
   - 在 **Target** 选项卡勾选 **`Use MicroLIB`**（**必勾**！否则 `snprintf` 会触发半主机模式导致单片机上电卡死不跑）。
   - 在 **Debug** 选项卡选择 **`ST-Link Debugger`** → 点击右侧 **Settings** → **Flash Download** 勾选 **`Reset and Run`**（烧录完自动运行，无需按复位键）。
4. 按 **F7 (Build)** 编译（应为 `0 Error(s)`），接上 ST-Link 按 **F8 (Download)** 烧录。

#### 方法 B：使用 Keil5 Pack Installer 从零新建（耗时 1 分钟）
1. `Project -> New uVision Project`，保存路径选英文目录，芯片型号搜索选择 **`STM32F103C8`**。
2. 弹出 *Manage Run-Time Environment* 窗口时，**仅勾选两项**：
   - `CMSIS -> CORE`
   - `Device -> Startup`
3. 在左侧目录树右键 `Source Group 1` → `Add Existing Files...`，添加 `firmware/stm32f103_keil/main.c`（或新建 `main.c` 粘贴内容）。
4. 按方法 A 第 3 步勾选 **`Use MicroLIB`** 与 **`Reset and Run`**，编译并烧录。

### 4.2 烧录成功初步判据
烧录后无需接任何外设，观察蓝板自带的 **`PC13` 指示灯**：
- 若以约 **0.5s~0.1s 周期闪烁**（未接 MPU6050 时处于本地报警快闪态），说明主循环与 `SysTick` 已正常运行！
- 若常亮或完全不闪，99% 是忘记勾选魔术棒里的 **`Use MicroLIB`**，勾上重编重烧即可。

---

## 五、 第三步：硬件安全接线指南（STM32F103C8T6 蓝板）

> **安全红线**：
> 1. 所有接线在**断电**状态下完成，接完先检查 `5V-GND`、`3.3V-GND`、`VM-GND` 无短路再上电。
> 2. **`TB6612FNG` 的 `VM` 接动力电池（`7.4V` 或满电 `≤12.6V` 的 3S 锂电），而 `VCC` 和 `STBY` 必须接 `3.3V`！严禁把电池高压误触 `VCC/STBY` 或单片机引脚！**
> 3. 所有模块的 **`GND` 必须全部连通共地**（蓝板 `GND`、USB-TTL `GND`、SG90 棕线、`TB6612FNG` `GND`、电池负极）。

### 5.1 完整引脚映射表

| 模块名称 | 模块引脚 | 接 STM32F103C8T6 / 电源 | 关键说明 |
| :--- | :--- | :--- | :--- |
| **ST-Link** | `SWDIO` / `SWCLK` / `GND` / `3.3V` | 蓝板尾排针对应脚 | 若已通过 USB-TTL 供 `5V`，ST-Link 的 `3.3V` 线可不接以防电源倒灌 |
| **USB 转 TTL** | **`RXD`** | **`PA9`** (USART1_TX) | **务必交叉接**：TTL 的 RX 接单片机 TX |
| | **`TXD`** | **`PA10`** (USART1_RX) | **务必交叉接**：TTL 的 TX 接单片机 RX |
| | `GND` / `5V` | 蓝板 `GND` / 面包板 `5V` 轨 | 波特率 `115200 8N1`；`5V` 可供蓝板 `5V` 脚及空载 SG90 |
| **MPU6050** | `VCC` / `GND` | `3.3V` / `GND` | 接 `3.3V` |
| | `SCL` / `SDA` | **`PB6`** / **`PB7`** | 软件开漏 I2C；上电最初 0.5 秒保持板子静止以完成陀螺仪零偏校准 |
| **SG90 舵机** | 信号线（橙/黄） | **`PA8`** (TIM1_CH1) | 硬件 50Hz PWM，默认执行减摇鳍横摇 `Roll PID` |
| | 正极（红）/ 负极（棕） | **`5V`** / **`GND`** | 勿接 `3.3V`（电压不足会拉跨单片机） |
| **TB6612FNG** | `PWMA` | **`PA0`** (TIM2_CH1) | 1kHz 硬件 PWM 调速 |
| | `AIN1` / `AIN2` | **`PB0`** / **`PB1`** | 方向控制 |
| | `VCC` / **`STBY`** | **`3.3V`** / **`3.3V`** | **`STBY` 漏接则电机完全不转！** |
| | `VM` / `GND` | 电池正极 / `GND` | 推荐在 `VM` 与 `GND` 间并联一颗耐压 `≥25V` 的 `10uF/22uF` 电解电容 |
| | `AO1` / `AO2` | 无编码器直流马达两线 | |
| **声光报警** | 红灯(+) / 绿灯(+) | **`PB12`** / **`PB13`** | 各串联 `200Ω~330Ω` 限流电阻后接 LED 长脚，短脚接 `GND` |
| | 蜂鸣器控制 | **`PB14`** | 3.3V 有源蜂鸣器直连；5V 蜂鸣器用 `PB14 → 1kΩ → NPN三极管(B)` 驱动 |
| **ADC 模拟量** | 电池分压检测 | **`PA1`** | 电池正极 → `10kΩ` → `PA1` → `2.2kΩ` → `GND`；**未接电池时必须将 `PA1` 接 `GND`** |
| | 舱底水位模拟 | **`PA2`** | **未接传感器时接 `GND`**（显示 0%）；接电位器或跳 `3.3V` 模拟进水越限 |
| | 机舱温度模拟 | **`PA3`** | **未接传感器时接 `GND`**（默认常温 ~32°C）；跳 `3.3V` 模拟高温报警 |

### 5.2 关于电池选型（无电池 / 7.4V / 12V）的参数说明
- **阶段一（无动力电池，纯 USB 调姿态与 SG90）**：将 `PA1`、`PA2`、`PA3` 均用杜邦线接 `GND`。`main.c` 中默认 `BATTERY_CELLS_MODE = 0`，检测到 `PA1 < 2.0V` 会自动上报 `12.0V` 基准电压，不会触发欠压误报。
- **阶段二（接入 `12V` 3S 锂电，满电 `12.6V`）**：接好 `10kΩ + 2.2kΩ` 分压至 `PA1`，上下位机默认阈值即为 12V 标准，无需改任何代码。
- **阶段二（若接入 `7.4V` 2S 锂电，满电 `8.4V`）**：
  1. 下位机 `main.c` 已自动将 `2.0V ~ 9.5V` 识别为 2S 锂电并采用 `6.8V` 本地欠压线，无需重烧固件；
  2. 上位机需同步放宽网页电压欠压线：修改 `backend/protocol.py` 中 `voltage` 通道的 `warn_low=7.0, crit_low=6.6, warn_high=8.5, crit_high=8.8` 后重启 `python3 -m backend.app`（或调用 `POST /api/thresholds` 动态更新）。

---

## 六、 上下位机通信协议与后端 API 速查

### 6.1 串口 / UDP JSON 行协议（115200 8N1，UTF-8，`\n` 结尾）
- **下位机 → 上位机（10 Hz 遥测帧）**：
  ```json
  {"type":"telemetry","ts":12500,"sensors":{"heading":90.12,"roll":-2.35,"pitch":0.80,"rpm":1395.0,"temp":34.10,"water_level":0.0,"voltage":12.01},"actuators":{"rudder_angle":0.00,"fin_angle":4.70,"fin_enabled":true,"motor_pwm":46.5},"targets":{"heading":90.0,"rpm":1400.0,"roll":0.0},"alarm_active":false}
  ```
  *(注：当某传感器硬件离线如 MPU6050 被拔线时，对应字段上报 `null`，如 `"roll":null`，上位机 `FaultDetector` 立即触发 `DISCONNECT` 严重报警。)*
- **上位机 → 下位机（控制指令帧）**：
  - 设定目标与减摇鳍开关：`{"cmd":"set_targets","heading":120.0,"rpm":1600.0,"roll":0.0,"fin_enabled":true}\n`
  - 在线更新 PID 参数：`{"cmd":"set_pid","loop":"roll","kp":2.0,"ki":0.6,"kd":0.35}\n`（`loop` 支持 `"heading"` / `"roll"` / `"rpm"`）
  - 同步上位机报警至本地声光：`{"cmd":"set_alarm","active":true}\n`

### 6.2 上位机主要 HTTP / SSE 接口（`backend/app.py`）
| 路径 | 方法 | 说明 |
| :--- | :---: | :--- |
| `/api/stream` | `GET` | SSE 10Hz 实时遥测与诊断数据流 |
| `/api/ports` | `GET` | 列出本机可用串口、本机局域网 IP 与当前连接模式 |
| `/api/serial/connect` | `POST` | 连接串口 `{"port": "/dev/ttyUSB0", "baudrate": 115200}`（Windows 传 `"COM3"`） |
| `/api/serial/disconnect` | `POST` | 断开串口切回内置仿真模式 |
| `/api/wifi/start` / `/api/wifi/stop` | `POST` | 开启/关闭 UDP 8888 无线接收（供 ESP32 版本使用） |
| `/api/targets` | `POST` | 下发 `heading` / `rpm` / `roll` / `fin_enabled` |
| `/api/pid` | `POST` | 下发 `loop` (`heading`/`roll`/`rpm`) 的 `kp`/`ki`/`kd` |
| `/api/scenario/inject` | `POST` | 注入 16 种多系统故障/对照场景（`normal`, `fin_jam`, `clutch_slip` 等） |
| `/api/scenario/random` | `POST` | 从 18 类航行事故池随机触发一个不重复事件并记录注入时间戳 |
| `/api/voyage/mode` | `POST` | 切换航行操纵模式（`manual` / `patrol` / `zigzag` / `circle`） |

---

## 七、 联调验收流程与高频排障手册

### 7.1 四步联调与答辩演示流程
1. **纯软件数字孪生自检**：打开 `http://127.0.0.1:5050/`，测试 3D 船体 5 个视角（含水上全景与水下观鳍）、4 套海上场景（近海航道/远洋风暴/夜间雷达/港口水域）、`🎲 随机突发事件` + `盲测` 揭晓功能。
2. **接入 STM32 串口**：将 USB 转 TTL 插入电脑，点击网页右上角 `⟳` 刷新，选中对应串口点击 **连接串口**，顶部徽章变为绿色 `串口模式`，`PC13` 呈慢闪正常心跳，绿灯亮。
3. **实物减摇鳍闭环与马达验证**：
   - 手持面包板/MPU6050 左右倾斜：网页 3D 船体与 2D 剖面仪实时同步横摇，桌上 **SG90 舵机臂立即反向摆动纠偏**；点击网页 `🛡️ 减摇鳍: 关闭`，SG90 立即回中停摆。
   - 在网页将目标转速从 `1400` 改为 `2500` 或 `0`，直流马达随之加速或停转。
4. **实物故障注入演示**：
   - **断线报警**：拔掉 MPU6050 的 `PB7 (SDA)` 杜邦线 → 本地红灯亮、蜂鸣器响，网页弹出 `横摇角/纵摇角 传感器断线`；插回 `PB7` 自动恢复正常。
   - **越限报警**：将 `PA2`（水位）杜邦线从 `GND` 拔出触碰 `3.3V` → 网页舱底水位升至 100%，触发 `严重超上限` 报警。

### 7.2 常见问题速查表（Troubleshooting）
| 现象 | 原因定位 | 解决办法 |
| :--- | :--- | :--- |
| **烧录后蓝板 `PC13` 不闪、串口无任何输出** | Keil5 未开启 `MicroLIB`，`snprintf` 陷入半主机断点 | 魔术棒 → `Target` 勾选 **`Use MicroLIB`**，重新编译烧录 |
| **网页点击“连接串口”后无数据或几秒后报全部断线** | `PA9/PA10` 与 TTL 未交叉接，或波特率/端口选错 | 确认 **`PA9` 接 TTL 的 `RXD`**、**`PA10` 接 TTL 的 `TXD`**，且共地 |
| **Windows 提示串口打开失败 (`Access is denied`)** | 其他串口助手或旧终端占用了该 `COM` 口 | 关闭所有串口调试助手后再点网页“连接串口” |
| **SG90 舵机一动单片机就复位或串口断连** | USB 口供电偏弱或供电线接触不良 | 将 SG90 红/棕线接在 USB-TTL 的 `5V/GND` 上并并联一颗 `22uF` 电容，或使用独立 5V 供电共地 |
| **马达完全不转（但网页显示 `motor_pwm > 0`）** | `TB6612FNG` 的 `STBY` 脚悬空，或 `VM` 未供电 | 确认 **`STBY` 和 `VCC` 均已接 `3.3V`**，`VM` 已接电池且电池与蓝板共地 |
| **未操作传感器但温度/水位/电压乱跳误报警** | `PA1 / PA2 / PA3` 模拟输入引脚悬空感应杂波 | 将所有暂未接传感器的 ADC 引脚（`PA1/PA2/PA3`）用杜邦线接到 `GND` |
