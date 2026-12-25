# 硬件目录

| 载板版本 | 装配与接线 | 固件、资料与验证状态 |
| --- | --- | --- |
| [A6 最终装配版 · 混装](esp32_carrier_pcb_a6/先读我.md) | 100 × 100 mm，无安装孔，配[宽体船壳与压板](boat_hull_3d/A6_HULL.md)。仅限 2S 7.4 V，双路独立 5 V 供电。 | PlatformIO 默认构建 [A6 固件](../firmware/ship_mcu_controller/)。已核对设计、网络和贴装资料，未涵盖实物配合、固件和电气实测。 |
| [V3.1 DIP · 直插 Closeout](esp32_carrier_pcb_v31_dip/Closeout_UNVERIFIED/)（选定打样版） | 100 × 80 mm，双层直插。水位默认用 GPIO4，可选 EC11 接 GPIO10/11，独立于电机反馈 GPIO42/41。旧板共线，禁止同时接两个编码器。 | [独立固件与配置](../firmware/ship_mcu_controller_v31_dip/README.md)。实物、功能、载流、温升和订单光绘比对待验证。父目录旧工程与[历史快照](esp32_carrier_pcb_v31_dip/review/)仅供追溯，禁止混用或据此制板。 |
| [方案 A v3.0](archive/v3.0/esp32_carrier_pcb_v30_dip/README.md)（[归档](archive/v3.0/README.md)） | 100 × 80 mm，全直插手焊，四孔间距 90 × 70 mm，配[船模 v3.2](boat_hull_3d/README.md)。 | 复现旧板时按原理图核对固件、模块针序和供电，不沿用 A6 或 DIP 校准值。 |
| [方案 B v3.1](esp32_carrier_pcb_v31_smt/README.md)（历史） | 100 × 80 mm，贴片与直插混装。J1 可接外部 UBEC，JP1 选择舵机电源。 | 尚未完成带载验证。[B v3.0 归档](archive/v3.0/esp32_carrier_pcb_v30_smt/README.md)仅供复现，勿跨版混用工程、生产文件和清单。 |
