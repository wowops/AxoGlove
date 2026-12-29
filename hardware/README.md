# 硬件模型

用 SolidWorks 打开下表中的总装配体。请先下载对应目录的全部文件，并保留原文件名和相对位置，以便加载零件和子装配体。

| 模型目录 | 总装配体 | 装配体数 | 零件文件数 | 来源与 SHA-256 |
|---|---|---:|---:|---|
| [手套 v5](solidworks/Exo-glove_v5/) | [Exo-glove_v5.SLDASM](solidworks/Exo-glove_v5/Exo-glove_v5.SLDASM) | 10 | 27 | [手套清单](source_manifest.json) |
| [前臂芯片盒](solidworks/electronics_box/) | [box.SLDASM](solidworks/electronics_box/box.SLDASM) | 1 | 13 | [芯片盒清单](electronics_box_manifest.json) |

## 前臂芯片盒

芯片盒来自 `UROP2100/Mglove/components4b.zip` 中的 `components4b/electronics_box/`，作为独立装配体保存。目录保留了多个设计版本，表中的零件文件数包含这些版本。

- 底座 `forearm_box_base` 和上盖 `forearm_box_lid` 各有无版本号、4.1、4.2、4.3 四个版本。
- 上层支架 `forearm_box_upper_deck` 有无版本号和 4.1 两个版本。
- 电子元件模型包括 `mega2560.SLDPRT`、`urt2.SLDPRT` 和 `breadboard_400_reference.SLDPRT`。

具体使用的零件版本请以 `box.SLDASM` 的装配引用为准。

## 手套 v5

手套模型导入自 `UROP3200/AxoGlove_v1/Exo-glove_v5`。其中 5 个文件与旧压缩包不同，仓库保留了导入时该目录中的版本。

两套模型均已核对文件数量和校验值。尚未在 SolidWorks 中重建装配体，外部引用完整性仍需确认。
