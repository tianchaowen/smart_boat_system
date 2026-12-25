# V3.0 载板归档

两套历史设计均为 100 × 80 mm 四孔载板，仅供旧板复现与维修。先按装配方式确认版本，再使用同一目录的工程、图纸和物料清单。

- [A · 全直插](esp32_carrier_pcb_v30_dip/README.md) 用于手工焊接。按 BOM.csv 核对 45 个手焊位置，保留 BoatA3.pretty 封装库。
- [B · 混装](esp32_carrier_pcb_v30_smt/README.md) 将贴片 BOM、坐标 CPL 和手焊清单分开，使用 BoatV3.pretty 封装库。不要与增加外接 UBEC 接口的 [B v3.1](../../esp32_carrier_pcb_v31_smt/README.md) 混用。

用 KiCad 9 打开对应目录的工程，保留同目录的符号库和库表。修改或重新生成前先复制整套目录，再复核网络、孔位、供电和模块针序。归档文件不代表已经完成带载验证。

[载板版本对照](../../README.md) · [船壳装配](../../boat_hull_3d/README.md)
