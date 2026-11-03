# 连杆机构建模与参数优化

本目录完整保存 `article_main/modelling` 的 19 个来源文件，包括 MCP、PIP 两组平面四杆机构的数学模型、杆长参数综合、标定参数与既有结果。来源文件逐字节保留，原始路径及 SHA-256 见 [source_manifest.json](source_manifest.json)。

| 文件 | 用途 |
| --- | --- |
| `linkage_unified_optimization.py` | 统一四杆运动学、关节角与输入角的映射、杆长网格搜索及传动质量优化，输出曲线和优化结果。 |
| `animate_linkage.py` | 按机构几何关系生成 MCP、PIP 屈曲动画。 |
| `MODELLING_SECTION_v2.md` | 建模公式、参数定义与推导存档。文档注明部分优化目标为历史工程参考，不应将所有描述视为现行论文结论。 |
| `install_from_cali4.json`、`cali/` | 安装参数、标定照片、标记与提取脚本。 |
| `optimization_unified_results.json`、`optimization_unified_summary.txt` | 留存的优化结果及摘要。 |
| `mcp_pip_*.png`、`mcp_pip_*.pdf`、`anim_*.gif` | 留存的曲线图和连杆动画。 |

## 依赖与运行范围

- 优化脚本依赖 NumPy、Matplotlib；动画另需 Pillow；照片参数提取另需 OpenCV。
- 优化脚本会在脚本所在目录写入结果与图像，运行前应保存需要保留的历史结果。
- 动画脚本的主入口仍使用旧工程目录 `paper_work/modelling/revised` 作为输出位置。直接运行前应将其输出目录调整到预期位置并确保目录存在。
- 原文中的 `paper_work/...`、`paper/...` 以及 `fig6_synthesis_io_2x2.py` 是历史工程引用；本次来源目录中没有该合并出图脚本。
- 本次迁入校验文件哈希、Python 语法及 JSON 格式，未重新运行优化、出图或动画生成。模型映射与现有控制程序的接入仍需后续验证。
