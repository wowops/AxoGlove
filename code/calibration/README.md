# Mglove 三姿势人工标点连杆长度标定

本目录只负责从三张侧视照片恢复 `linkss` 和 `index_m` 数学模型所需的连杆长度。

它不读取或保存舵机编码器，不拟合编码器方向/零偏，不生成关节角查找表，也不修改 `finger_host.py` 或固件控制行为。

## 1. 标点定义

每张照片人工标记以下 9 个实体点：

```text
A B C D E F J I K
```

其中：

- `F = MCP`
- `C = PIP`
- `E = DIP`
- `G` 是点 `B` 到直线 `CE` 的垂足；由 `B/C/E` 自动计算
- `H` 是点 `D` 到直线 `CF` 的垂足；由 `C/D/F` 自动计算
- `L` 是点 `J` 到直线 `FC` 的垂足；由 `F/C/J` 自动计算

因此 `G/H/L` 不需要在照片中寻找或点击。

## 2. 已知尺寸

求解时必须输入当前实物或 CAD 中可信的四条轴心距：

- `AD`
- `AB`
- `IK`
- `IJ`

程序利用这四条已知边和三种机构姿势拟合像素到毫米的二维仿射度量，再计算其他长度。

## 3. 拍摄要求

- 依次拍摄 `extended`、`middle`、`flexed` 三种明显不同的姿势。
- 三张照片保持相同相机、焦距、分辨率和数字缩放。
- 机构运动平面应尽量与相机成固定侧视关系，避免出平面倾斜。
- `A/B/C/D/E/F/J/I/K` 的中心必须清晰可辨。
- 拍摄前必须关闭或断开所有执行器扭矩，使机构能够安全地由手缓慢摆放。

## 4. 在本目录拍照

进入标定目录：

```powershell
Set-Location "E:\university\projects\AxoGlove\code\calibration"
```

使用 Intel RealSense D435i RGB：

```powershell
python .\calibrate.py capture `
  --confirm-torque-off `
  --camera-device realsense-rgb `
  --width 640 --height 480 --camera-fps 30 `
  --participant P01 `
  --output ".\sessions\P01"
```

`--confirm-torque-off` 表示操作者已经确认执行器处于关闭或断电状态。采集程序只打开相机，不打开 COM 口，也不会运行 Arduino 或读取编码器。

窗口操作：

- 空格：保存当前姿势；
- `Q` 或 `Esc`：取消。

完成后生成：

```text
sessions\P01\
├── 1_extended.png
├── 2_middle.png
├── 3_flexed.png
└── session.json
```

`session.json` 只保存图片、相机信息和参与者编号。

如果已有三张照片，可直接建立 session：

```powershell
python .\calibrate.py init `
  --extended .\extended.png `
  --middle .\middle.png `
  --flexed .\flexed.png `
  --participant P01 `
  --output .\sessions\P01\session.json
```

## 5. 人工标点并求解长度

```powershell
python .\calibrate.py manual `
  ".\sessions\P02\session.json" `
  --ad 14.28 --ab 14.14 --ik 20.50 --ij 21.35 `
  --output ".\sessions\P02\calibration.json"
```

尺寸必须换成当前实物的真实值。

标点界面操作：

- 左键：放置当前点或拖动已有点；
- 右键：删除最近点；
- 滚轮：以鼠标位置为中心缩放；
- 中键拖动：平移；
- `[` / `]`：切换标签；
- `U`：撤销；
- `N`：9 个点齐全后确认当前姿势；
- `Q` / `Esc`：取消。

后两张照片会继承上一张点位作为可编辑的初始猜测。所有点都必须在每张照片中重新确认。

也可以分开运行：

```powershell
python .\calibrate.py annotate ".\sessions\P01\session.json"

python .\calibrate.py solve `
  ".\sessions\P01\session.json" `
  --ad 14.28 --ab 13.96 --ik 19.50 --ij 21.33 `
  --output ".\sessions\P01\calibration.json"
```

## 6. 输出参数

`calibration.json` 的 `model_parameters` 可直接用于 `Mglove/code/hw` 下的数学模型：

```text
linkss:
  L_AD, L_AB, L_CG, B_offset, L_crank, L_base, xD, yD, R_B

index_m:
  L_FL, L_LJ, L_JI, L_IK, L_KF, R_FJ
```

计算关系：

- `CG/BG`：把向量 `CB` 分解到 `CE` 方向及其法向方向；
- `CH/DH`：把向量 `CD` 分解到 `CF` 方向及其法向方向；
- `FL/LJ`：把向量 `FJ` 分解到 `FC` 方向及其法向方向；
- `L_crank = CE`，`L_base = CF`，`L_KF = KF`；
- `R_B = hypot(CG, BG)`，`R_FJ = hypot(FL, LJ)`。

每个直接边长和投影长度均保存三姿势测量值、均值、标准差与变异系数。

## 7. 质量判断

默认标准：

- 已知边拟合相对误差不超过 2%；
- 同一刚性长度在三姿势间的变异系数不超过 2%；
- `G/H/L` 的垂足必须落在对应的有限线段上。

不通过时仍会写出 JSON 和 `calibration.quality.txt` 供诊断，但 `quality.accepted=false`，这些均值不应直接写入正式数学模型。应优先重新检查报告中变化最大的边及对应标点，并确认拍摄时没有出平面旋转。

## 8. 离线测试

```powershell
Set-Location "E:\university\projects\AxoGlove\code"
& python `
  -m unittest -v calibration.test_calibration
```

测试使用合成三姿势机构数据验证仿射尺度、`G/H/L` 投影长度、整体画面平移、漏标和重复标点，不打开 COM、相机或其他硬件。
