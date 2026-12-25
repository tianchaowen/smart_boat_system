# 智能船 ESP32-S3 载板 V3.1 DIP

**当前工作版为 [CopperFix_UNVERIFIED](CopperFix_UNVERIFIED/)，更新于 2026-12-25。** 底层 GND 铺铜轮廓下移 4.318 mm，修正了板底和 ESP32 天线避让区的错位。该版尚未完成实物验证，不能直接投产。

| 用途 | 文件 |
| --- | --- |
| 用嘉立创 EDA 专业版打开 | [可编辑工程包](CopperFix_UNVERIFIED/BoatV31_DIP_CopperFix_UNVERIFIED.epro2) |
| 查看板上布局 | [整板图](CopperFix_UNVERIFIED/BoatV31_CopperFix_UNVERIFIED_Board.png) · [顶视图](CopperFix_UNVERIFIED/BoatV31_CopperFix_UNVERIFIED_Top.png) |
| 复核铺铜及钻孔 | [修复后 Gerber](CopperFix_UNVERIFIED/BoatV31_CopperFix_UNVERIFIED_Gerber.zip) · [检查记录与待测项](CopperFix_UNVERIFIED/README.md) |
| 查阅控制器配置 | [V3.1 DIP 固件说明](../../firmware/ship_mcu_controller_v31_dip/README.md) |

## 版本选择

- 继续设计请用上表的工程包。包内工程标题沿用 `BoatV31_DIP_Closeout_UNVERIFIED`，可用 [SHA-256 清单](CopperFix_UNVERIFIED/SHA256SUMS.txt) 区分文件。
- 对照 2026-12-24 的打样记录请看 [Closeout 归档](archive/2026-12-24/)。该次打样早于本次修复。旧版交互装配图、BOM 和 PCB 图纸保留在归档中。
- [早期直插版](archive/initial/)的 EC11 和电机编码器共用信号线。[根目录针脚表](Pinout.csv)与 [Closeout 两份网表](Closeout_UNVERIFIED/)保留在原路径，供固件回归测试分别读取。请勿按早期表给当前板接线。
- [更早的复核快照](review/)仅用于追溯。请勿跨版本拼用工程、光绘或配料文件。
