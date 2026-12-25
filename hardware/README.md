# 硬件目录

## v3.1-dip 集成入口

以下命令均从仓库根目录运行。

- [选定打样版 Closeout](esp32_carrier_pcb_v31_dip/Closeout_UNVERIFIED/) 为 100×80 mm 双层 DIP 载板。父目录旧工程与 [12 月 23 日复核快照](esp32_carrier_pcb_v31_dip/review/) 仅供历史追溯，禁止混用或据此制板。选定版仍未完成实物、功能、载流、温升和订单光绘比对。

- [独立固件与配置](../firmware/ship_mcu_controller_v31_dip/) 使用 ESP32-S3 N16R8、Arduino-ESP32 3.2.1 和 ArduinoJson 7.4.2。默认串口 115200、GPIO4 模拟水位。Closeout 可选 GPIO10/11 旋钮，与 GPIO42/41 电机反馈独立。按文档准备本地 `include/boat_wifi.h` 后用 PowerShell 运行 `./firmware/build-v31.ps1` 编译水位和 Wi-Fi 四组合。根目录 PlatformIO 仍构建 [A6 原固件](../firmware/ship_mcu_controller/)。

- [后端](../backend/) 和 [网页](../frontend/) 沿用主线。运行 `python -m pip install -r requirements.txt` 和 `python -m unittest discover -s tests -v` 进行离线检查。本目录还保留其他板型和船壳。[原平台与 A6 资料](../README.md#原平台与-a6-资料)中的 A6 装配、接线与供电说明仅适用于相应版本。
