# Smart Boat V3.1 DIP 固件

本草图源自 A6，针对 [Closeout 选定载板](../../hardware/esp32_carrier_pcb_v31_dip/Closeout_UNVERIFIED/)。两份网表已与代码比对，实物未验证。不要沿用 A6 的校准值或电压分压参数。

## 编译与私有配置

在仓库根目录用 Arduino CLI 安装依赖（需已配置 Espressif ESP32 开发板索引）。默认构建使用串口 115200、模拟水位和独立 NVS 命名空间 smartboat_v31。

```sh
arduino-cli core install esp32:esp32@3.2.1
arduino-cli lib install ArduinoJson@7.4.2
arduino-cli compile --fqbn esp32:esp32:esp32s3:FlashSize=16M,PSRAM=opi firmware/ship_mcu_controller_v31_dip
```

四组合编译需先创建已被 Git 忽略的 include/boat_wifi.h。以下为编译占位值。

```cpp
#define BOAT_SSID "example"
#define BOAT_PASSWORD "test-only"
#define BOAT_HOST "192.0.2.10"
```

在 PowerShell 运行 `./firmware/build-v31.ps1`，可用 -Cli 指定可执行文件、-Config 指定私有头目录、-Library 指定 ArduinoJson 库目录。只编译，不烧录。USE_WIFI=1 时 BOAT_HOST 填上位机 IPv4，遥测发往 8888，板端 8889 只接收来自该地址的指令。地址过滤不提供身份认证，仅在可信隔离网使用。断线自动重连。串口每行或 UDP 每包一条 backend/protocol.py 格式的 JSON，正文最多 384 字节。只有通过校验的 heartbeat、motor_arm、estop、servo_test 和 set_targets 刷新 3 秒看门狗。支持 set_buzzer 静音和 buzzer_muted、wifi_ip（无线构建）、udp_heartbeats、board_rev、water_source 遥测。

## 水位与电机反馈

- Closeout 的 J_EC11 1–4 脚为 3.3 V、GND、A、B，已接 GPIO10/11（U_S3_L 16/17），与 J_MENC 3/4 的 GPIO42/41 独立。断电确认针序和通断后使用，无需飞线。V31_SPLIT_EC11=1 选择旋钮模拟水位，每四次有效相变为 1%，启动归零，范围 0–100%，旋向和步数待测。
- 默认 V31_SPLIT_EC11=0 从 J_WATER 2 脚 GPIO4 读取 3.3 V 域模拟信号，满量程暂设 3100 mV，悬空无效。
- 仅父目录旧 Pinout.csv 中 J_EC11 与 J_MENC 共线。旧板不可同时插入两个编码器，GPIO10/11 为 NC，不能直接启用分线配置。
- 电机 A/B 为 GPIO42/41，当前只计 A 上升沿，不能据此判断方向。每输出轴转 330 脉冲为初值，按减速比和实测校准。

## 首次台架检查

先断开动力负载并卸下舵臂。核对 GPIO6/7/16 驱动输入与休眠、17/18 双舵机、8/9 I²C、15 温度、14 蜂鸣器、1/2 指示灯。ST7920 串行 CS/SID/SCLK/RST 使用 40/39/38/21，核实 PSB 接地及 5 V 屏和 AHCT125 供电。

GPIO5 按 R1 10 kΩ、R2 2.2 kΩ 换算 D1 后 VBAT_PROT。用万用表核实分压与 D1 方向、压降。允许驱动的暂定窗口为 6.8 V ≤ VBAT_PROT < 8.6 V，不能代替电池保护。检查 MPU6050 在线、失联停机、低压闭锁、舵机中位和行程，再评估带载。2S 下电机堵转电流、双 SG90 峰值、模块温升和供电余量均待实测。

运行 `python -m unittest discover -s tests -v` 核对两份 Closeout 网表、21 个 GPIO、历史共线及平台功能。用主机 C++17 编译器运行命令、分压、编码器和模拟时钟互锁测试，将路径替换为本地库目录。测试从草图提取实际命令处理、驱动输出、撤防、急停和看门狗函数，用模拟引脚代替硬件。它不覆盖实际中断、无线链路或电气性能。

```sh
python tests/run_v31.py /path/to/ArduinoJson --compiler c++
```
