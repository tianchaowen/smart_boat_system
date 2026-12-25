# Smart Boat V3.1 DIP 固件

从 A6 派生，独立草图。仅按[仓库发布版引脚表](../../hardware/esp32_carrier_pcb_v31_dip/Pinout.csv)适配，尚未上板验证。嘉立创工作副本如有改线，应先核对实际网络。不要将 A6 固件或校准值直接用于此板。

## 编译

安装 Arduino-ESP32 3.2.1，使用 ESP32S3 Dev Module，16 MB Flash，OPI PSRAM。在仓库根目录执行默认编译。

```sh
arduino-cli compile --fqbn esp32:esp32:esp32s3:FlashSize=16M,PSRAM=opi firmware/ship_mcu_controller_v31_dip
```

默认串口 115200。需要 UDP 时在本地配置草图中的网络参数并定义 USE_WIFI=1。不要提交凭据。遥测增加 board_rev 和 water_source，校准使用独立 NVS 命名空间 smartboat_v31。

## 水位与电机反馈

- 默认 V31_SPLIT_EC11=0。J_MENC 接电机霍尔反馈，J_EC11 留空。J_WATER 接有效的 3.3 V 域模拟信号，GPIO4 满量程暂设 3100 mV，悬空读数无效。
- 发布版 J_EC11 与 J_MENC 的 3、4 脚共用 ENC_A/B。**不要同时插入两个编码器**。要独立模拟水位，先断电，将 EC11 A/B 单独接 GPIO10/11（U_S3_L 第 16、17 脚，原表 NC），模块用 3.3 V 和共地，核实模块 C 脚接法。确认两路与 GPIO42/41 隔离后，在编译命令的 compile 后加 `--build-property "compiler.cpp.extra_flags=-DV31_SPLIT_EC11=1"`。每四次有效相变对应 1%，范围 0–100%，启动归零。实测旋向和每格步数。
- 电机 A/B 为 GPIO42/41，当前只计 A 上升沿，不能据此判断方向。每输出轴转 330 脉冲为初值，按减速比和实测校准。

## 首次台架检查

先断开动力负载并卸下舵臂。核对 GPIO6/7/16 驱动输入与休眠、17/18 双舵机、8/9 I²C、15 温度、14 蜂鸣器、1/2 指示灯。ST7920 串行 CS/SID/SCLK/RST 使用 40/39/38/21，核实 PSB 接地及 5 V 屏和 AHCT125 供电。

GPIO5 按 R1 10 kΩ、R2 2.2 kΩ 换算 D1 后 VBAT_PROT。用万用表核实分压与 D1 方向、压降。允许驱动的暂定窗口为 6.8 V ≤ VBAT_PROT < 8.6 V，不能代替电池保护。检查 MPU6050 在线、失联停机、低压闭锁、舵机中位和行程，再评估带载。2S 下电机堵转电流、双 SG90 峰值、模块温升和供电余量均待实测。

运行 `python -m unittest discover -s tests -p test_v31_firmware.py` 对比发布表。该测试不验证实物针序或实际电气性能。
