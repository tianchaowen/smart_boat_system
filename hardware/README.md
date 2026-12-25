# 硬件目录

## 载板版本对照

| 版本与资料 | 装配与接线 | 固件与验证状态 |
| --- | --- | --- |
| [A6 最终装配版](A6_最终版/先读我.md) | 100 × 100 mm，无安装孔，使用[宽体船壳与压板](boat_hull_3d/A6_HULL.md)。仅限 2S 7.4 V 电池，双路独立 5 V 供电。 | 根目录 PlatformIO 默认构建 [A6 固件](../firmware/ship_mcu_controller/)。已核对设计规则、网络和贴装资料，检查范围不含实物配合、固件及电气实测。 |
| [方案 A v3.0](esp32_carrier_pcb/README.md) | 历史全直插手焊版，100 × 80 mm，四孔间距 90 × 70 mm，配套[船模 v3.2](boat_hull_3d/README.md)。 | 保留原方案 A 引脚定义。复现前按旧板资料核对固件引脚和模块针序。 |
| [方案 B v3.1](esp32_carrier_pcb_smt/README.md) | 历史贴片与直插混装版，板框和孔距同方案 A。J1 可接外部 UBEC，JP1 选择舵机电源。 | 带载验证未完成。[B v3.0 归档](esp32_carrier_pcb_smt/archive-v3.0/README.md) 仅供复现旧版，工程和物料清单须分开使用。 |
| V3.1 DIP Closeout | 100 × 80 mm 双层直插打样版，EC11 与电机编码器独立。 | 使用下方专用固件。实物和功能待验证。 |

历史 A、B 方案没有单列的专用固件目录。请按实际板型核对接线和供电，不要直接套用 A6 或 DIP 的校准值。

## v3.1-dip 集成入口

以下命令均从仓库根目录运行。

- 打样选用 [Closeout](esp32_carrier_pcb_v31_dip/Closeout_UNVERIFIED/)。父目录旧工程与 [12 月 23 日复核快照](esp32_carrier_pcb_v31_dip/review/) 仅供历史追溯，禁止混用或据此制板。选定版仍未完成实物、功能、载流、温升和订单光绘比对。

- [独立固件与配置](../firmware/ship_mcu_controller_v31_dip/) 使用 ESP32-S3 N16R8、Arduino-ESP32 3.2.1 和 ArduinoJson 7.4.2。默认串口 115200、GPIO4 模拟水位。Closeout 可选 GPIO10/11 旋钮，与 GPIO42/41 电机反馈独立。按文档准备本地 `include/boat_wifi.h` 后用 PowerShell 运行 `./firmware/build-v31.ps1` 编译水位和 Wi-Fi 四组合。

- [后端](../backend/) 和 [网页](../frontend/) 沿用主线。运行 `python -m pip install -r requirements.txt` 和 `python -m unittest discover -s tests -v` 进行离线检查。
