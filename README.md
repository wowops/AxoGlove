# AxoGlove

外骨骼手套的标定、控制与键盘训练策略项目。用本仓库保存代码版本、实施计划、研究决策和进度证据。

## 从哪里看

- [策略实施计划](strategy_plan.md)：目标、实施步骤、完成标准及里程碑对应关系。
- [进度总览](progress/README.md)：当前状态和每次更新的入口。
- [首次进度记录](progress/2026-11-03.md)：建库时确认的基础和下一步。
- [已有代码说明](docs/code_baseline.md)：控制能力、版本差异和复用边界。
- [代码来源与校验值](docs/source_manifest.json)：首版代码的来源和 SHA-256。

## 项目结构

```text
AxoGlove/
├── strategy_plan.md
├── code/finger_main/
│   ├── finger_main.ino
│   └── host/
│       ├── finger_host.py
│       └── joint_calibration.py
├── docs/
└── progress/
```

## 当前状态

已导入既有食指三自由度固件与配套 Python 主机程序，代码按原样保存。现有基础包括自由、位置、虚拟弹簧模式、遥测解析及自动模式 CSV 记录。

下一阶段先确认当前实物对应的关节 ID、选定控制与主机组合，再建立键位到动作的映射及真实键盘事件记录。已导入的模式不等同于完整键盘训练系统；本次建库未进行硬件运行验证。

## 怎样记录进度

完成一项有意义的工作后，在 `progress/` 新增日期记录，写清目标、实际操作、证据、结论及下一步；同时更新进度总览。代码或参数发生变化时，与对应记录一起提交。

```powershell
git status
git add -- strategy_plan.md code docs progress
git diff --cached
git commit -m "docs: record calibration progress"
git push
```

也可以在 VS Code 的源代码管理面板查看差异、提交和同步。

## 文件范围

首版只纳入自编控制代码、计划和进度文档。历史工程保留原处；原始实验数据、参与者资料、录像、压缩包、CAD 二进制和构建输出默认不入库。需要展示实验结果时，加入经过筛选、去标识化且允许共享的结果说明。

Arduino 草图目录名与 `.ino` 文件名保持一致。Python 主机需要 `pyserial`；Arduino 端依赖匹配的 FEETECH `SCServo.h` 库，具体板卡、库版本和接线需在后续控制基线确认中记录。本仓库不提供自动启动设备的脚本。
