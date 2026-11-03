# 三自由度佩戴状态解耦实验

本目录用于验证 MCP 屈曲、PIP 屈曲和 MCP 侧摆之间的姿态串扰。实验全程佩戴手套，每次只有一个主动轴由舵机从当前佩戴的零位 `q0` 移动到统一测试位置 `q_test`，另外两轴保持在零位 `0` 或测试位 `T`。

这里不再测量完整 ROM，也不再使用 `0.5ROM`。每次佩戴只采集一次三轴零位；经当前硬件实测确认，三个自由度从零侧进入测试区间时编码均增加，因此方向在台架配置中固定为 `+1`，不再执行轻移方向识别。电机编码只保证不同条件使用同一个机械输入位置；MCP/PIP 的真实角来自四圆片侧视相机，侧摆真实角来自 AS5600。

## 1. 文件

- `three_dof_decoupling.ino`：Mega2560 固件，协议版本 v8；上电默认三轴断扭矩。
- `capture.py`：实时采集、模拟采集、相机叠加和逐轴检查点保存。
- `analyze.py`：离线计算正式角差、保持轴漂移和电流结果。
- `common.py`：协议解析、位置计算、条件分组顺序和数据质量规则。
- `bench_config.example.json`：安全配置模板，不能直接用于人体实验。
- `bench_config.local.json`：本机已填写配置，不应复制为其他硬件的确认结果。
- `test_offline.py`：不连接硬件的测试。

## 2. 固定映射和测试位置

当前映射为：

| 自由度 | 舵机 |
|---|---:|
| PIP 屈曲 | ID1 |
| MCP 屈曲 | ID2 |
| MCP 侧摆 | ID3 |

配置明确保存当前硬件的编码方向、正的测试幅度和既往佩戴 ROM 编码跨度：

```json
"decoupling_positions": {
  "mcp":  {"direction": 1, "target_amplitude_counts": 200, "previous_rom_span_counts": 312},
  "pip":  {"direction": 1, "target_amplitude_counts": 120, "previous_rom_span_counts": 250},
  "side": {"direction": 1, "target_amplitude_counts": 120, "previous_rom_span_counts": 252}
}
```

程序直接读取配置中的 `direction`，随后计算：

```text
q_test  = q0 + direction × target_amplitude_counts
q_limit = q0 + direction × previous_rom_span_counts
```

`q_limit`只是固件的编码安全包络，不是本参与者的解剖学 ROM 结论。正式运动只到 `q_test`。

## 3. 实验数量和比较方法

对某个主动轴，另外两个保持轴记为 A、B：

| 主动轴 | A | B |
|---|---|---|
| MCP | side | pip |
| PIP | side | mcp |
| side | mcp | pip |

保持姿态为：

| 条件 | A | B |
|---|---|---|
| `(0,0)` | `q0` | `q0` |
| `(0,T)` | `q0` | `q_test` |
| `(T,0)` | `q_test` | `q0` |
| `(T,T)` | `q_test` | `q_test` |

每轴先做3次`(0,0)`独立对照。正式实验先随机决定四种姿态的组间顺序，然后把同一种姿态连续完成5次，再切换到下一种姿态；因此每轴仍有20次正式运动。三轴全部完成时共有69次舵机单程运动。

例如某轴随机得到的条件组顺序为`(T,0) → (0,0) → (T,T) → (0,T)`，实际执行顺序就是：先连续5次`(T,0)`，再连续5次`(0,0)`，依次完成。`block=1..5`仍保留在数据中，用于在分析时对应每种条件的第1至第5次重复。

三次对照末端真实角的均值定义为该轴的对照目标角：

```text
正式误差 = 正式段 q_test 末端真实角 - 3次对照末端真实角均值
编码到位误差 = 末端舵机编码 - q_test
```

不能把 `q_test` 的 raw counts 直接和真实关节角相减。

## 4. 实物测试前准备

1. 在无人佩戴台架上确认 Mega2560、STS3032、ID1–3、方向、限位、速度、扭矩和物理断电。
2. 手动上传本目录的 v8 固件。程序不会自动编译或上传。
3. 供电标称值保持7.4 V；固件接受的反馈读数为5.5–7.5 V，连续三帧越界才故障。低于5.5 V的持续压降仍会立即停止实验。
4. 确认 AS5600、磁铁、四枚圆片、绳路和指环固定可靠。
5. 保证操作者可立即切断物理电源；软件急停不能替代物理断电。
6. 复制并核对配置：

```powershell
Copy-Item .\bench_config.example.json .\bench_config.local.json
```

模板中的扭矩和速度为 `null`，必须填写台架实际验证值。测试幅度也必须在佩戴前确认不会超出当前结构的舒适范围。

## 5. 启动命令

在本目录执行：

```powershell
& ..\..\..\.venv\Scripts\python.exe capture.py live `
  --participant P01 `
  --port COM8 `
  --camera 1 `
  --camera-backend dshow `
  --bench-config .\bench_config.local.json `
  --enable-live `
  --record-video
```

打开串口会使 Mega 复位。主机必须看到精确启动标识：

```text
Mglove three_dof_decoupling v8
```

如果仍显示v4–v7或提示固件不一致，先断电并在Arduino IDE中重新上传当前草图。

## 6. 相机窗口按键

- `o`：三轴断扭矩时打开 DirectShow 摄像头属性；保持或运动时禁用。
- `i`：重新识别 H/MCP/PIP/DIP 四枚圆片。
- `y`：确认当前人工步骤。
- `e`：仅在主动轴到达 `q_test` 后开始 1 秒末端采集。
- `n`、`x`、`ESC`：软件急停并请求三轴断扭矩。

画面中 `JOINT ANGLES` 显示三轴真实角，`SERVO ENCODER` 显示当前/目标 raw counts、舵机轴角和误差。红色表示没有达到要求，绿色表示在允许范围内。

所有等待操作者按 `y` 或 `e` 的步骤均不设倒计时，可在佩戴状态下从容调整。等待期间程序仍持续发送心跳并检查通信、过流、温度、电压、越界、保持轴漂移和急停；这些安全保护不会因为取消人工确认超时而关闭。

## 7. 具体操作流程

### 7.1 三轴零位

1. 程序确认固件处于 `state=0`、`mask=0`、`fault=0`。
2. 三轴断扭矩时，将 MCP、PIP、侧摆同时放在各自计划使用的舒适 `0` 侧。
3. 按 `i`，核对圆片标签、黄色骨段和角度方向。
4. 保持三轴稳定并按 `y`。
5. 程序采集 1 秒窗口，三轴 `q0` 使用对应舵机编码中位数。
6. MCP/PIP 零位角使用相机角度中位数；侧摆使用 AS5600 展开值建立本次软件零点。
7. 如果帧率不足、圆片有效率不足、AS5600 无效、角度仍漂移或不是三轴断扭矩，程序不会接受本次窗口；重新稳定后再按 `y`，不需要重启会话。

零位确认后不要移动摄像头、圆片、手套或绳路。物理位置发生改变必须重新开始会话。

### 7.2 使用已确认的编码方向

零位窗口通过后，程序直接读取 `bench_config.local.json` 中三个自由度的 `direction=1`，不要求参与者逐轴轻移，也不需要再次回零。程序随即计算各轴的 `q_test` 和 `q_limit`。

这个方向是当前舵机、绳路和安装方式的台架假设。更换舵机、重新绕绳或改变安装方向后，必须先在无人佩戴台架重新确认符号，再修改配置；不能为了绕过方向错误而只改数值。

### 7.3 确认计算结果

三轴零位采集完成后，终端显示：

```text
mcp:  q0=... / direction=... / q_test=... / q_limit=...
pip:  q0=... / direction=... / q_test=... / q_limit=...
side: q0=... / direction=... / q_test=... / q_limit=...
```

程序会拒绝方向不是 `+1/-1`、编码超出 `0–4095`、测试位不在安全包络内或跨度大于等于2048 counts的配置。确认数值和实际方向无误后，在终端输入 `y`；输入 `n`会安全结束。

### 7.4 选择被测自由度

标定只做一次。随后终端显示 MCP、PIP、side 菜单，可自行选择本次先测哪个轴。完成一个轴后，程序立即保存该轴的3次对照、20次正式段和分析结果，再以 `y/n`询问是否继续。

如果后续轴发生故障，之前已完整完成的轴仍标记为 `complete`，其20个正式角差仍可分析。重新佩戴后的下一次会话只需重新采集三轴零位，随后可只选择尚未完成的自由度。

### 7.5 每个对照或正式段

1. 程序先请求三轴断扭矩。
2. 终端显示本段条件和三轴目标：主动轴目标为 `q0`，两个保持轴分别为 `q0` 或 `q_test`。
3. 三轴保持断扭矩，由操作者手动把主动轴放回`q0`，两个保持轴放到本条件要求的`q0`或`q_test`。
4. 观察画面`SERVO ENCODER`。人工设姿容差为`±20 counts`；三轴均变绿后按`y`。如果尚未到位，程序继续等待，不消耗正式段重测次数。
5. 程序核对实际编码并配置固件，此时仍不运动。确认没有牵拉或卡滞后再次按`y`，三轴在各自当前实际位置使能：主动轴准备运动，另外两轴锁住。
6. 程序采集主动轴起点1秒参考角。最后确认后按`y`，主动轴沿余弦轨迹从当前起点单程运动到`q_test`。
7. 参与者不主动协助、不对抗，不改变前臂和相机相对位置。
8. 到达`q_test±20 counts`并稳定后，固件保持位置。
9. 画面显示`AT Q_TEST: PRESS E TO CAPTURE 1S`。确认参考标记稳定后按`e`开始1秒末端采集；按`y`不会开始采集。
10. 末端采集完成后程序立即三轴断扭矩。下一段再次人工复位或切换`0/T`姿态。

人工设姿、正式终点和保持轴漂移的编码阈值现统一为`20 counts`。程序仍会保存起点实际编码和参考角；分析时应同时检查起点及保持轴位置。

到达测试位后不限时等待 `e`，但保持期间安全监测持续有效。如需长时间调整，应主动按 `n`、`x`或 `ESC`断扭矩，而不是让舵机持续保持。

## 8. 段有效性

有效末端窗口至少要求：

- 串口数据不少于约20 Hz，摄像头不少于约26 fps；
- 四圆片有效帧比例不少于95%；
- AS5600和三轴舵机反馈有效；
- MCP/PIP窗口角度标准差不超过2°；
- side窗口角度标准差不超过0.5°；
- 角度漂移不超过1°/s；
- 主动轴位于`q_test±20 counts`；
- 两保持轴相对段起点漂移均不超过20 counts；
- 没有固件故障、急停或通信错误。

普通数据质量失败会断扭矩后最多重测一次；连续两次无效会终止当前会话。安全故障不会被当作普通重测忽略。

人工设姿没有进入`±20 counts`时，程序会继续提示调整，不计入质量重测。若画面已到位但固件因瞬时反馈读取失败拒绝配置，主机最多自动重发3次；真正的`FAULT`仍立即断扭矩并终止。

## 9. 输出文件

每个新运行目录把公共记录与三个主动自由度分开：

```text
worn_decoupling_YYYYMMDD_HHMMSS/
├─ metadata.json、test_config.json、calibration.json
├─ telemetry.csv、frames.csv、events.json、serial_raw.log
├─ raw_video.mp4、annotated_video.mp4（启用录像时）
├─ mcp/
│  ├─ schedule.json、trials.json、errors.csv、summary.csv、summary.md
│  └─ conditions.png、conditions.svg
├─ pip/
│  └─ 同上
└─ side/
   └─ 同上
```

根目录只保存贯穿整次连接的公共标定、串口、相机和视频记录；这些连续原始流不能可靠归属于某一个自由度，因此不重复复制。`mcp/`、`pip/`和`side/`只保存对应主动轴的排程、有效/无效试次和分析结果。尚未测试的轴目录保持为空。

具体文件说明：

- `test_config.json`：schema 2、随机种子、相机和台架配置。
- `metadata.json`：标定状态、各轴状态、完成顺序和停止原因。
- `calibration.json`：三轴 `q0`、零位真实角、配置方向、`q_test`和`q_limit`。
- `test_config.json`和`metadata.json`中的`firmware_protocol=v8_voltage_5.5_to_7.5V`记录本次电压保护版本。
- `<axis>/schedule.json`：该轴随机后的四个条件组及每组连续5次的执行顺序。
- `<axis>/trials.json`：只包含该主动轴的有效和无效对照/正式段。
- `telemetry.csv`、`frames.csv`、`events.json`、`serial_raw.log`。
- `<axis>/errors.csv`：全部20次正式结果，每个条件保留完整5次。
- `<axis>/summary.csv`、`summary.md`：按每个条件完整5次计算。
- `<axis>/conditions.png/svg`：只画末端角度误差，不再绘制近乎无漂移的保持轴编码和不可用的全零电流子图；每个条件显示5个误差点和1个均值点。
- 使用 `--record-video`时保存 `raw_video.mp4`和`annotated_video.mp4`。

新运行不再创建根目录混合的`schedule_<axis>.json`、`trials.json`、`errors.csv`或`summary.*`，也不创建 `anchors.json`、`rom_cycles.json`或`rom.json`。`analyze.py`仍可读取旧运行中的根目录`trials.json`和`rom.json`，把旧 `q50/q1`映射为 `q_test/q_limit`，并在不删除旧文件的情况下生成三个逐轴子目录。

## 10. 离线验证

在本目录运行：

```powershell
& ..\..\..\.venv\Scripts\python.exe -m unittest test_offline.py
& ..\..\..\.venv\Scripts\python.exe -m py_compile common.py capture.py analyze.py test_offline.py
```

完整无硬件模拟：

```powershell
& ..\..\..\.venv\Scripts\python.exe capture.py simulate `
  --participant P01 `
  --seed 23 `
  --output .\synthetic_run
```

模拟命令不会打开串口、相机或驱动舵机。输出报告会明确标记为合成数据。

## 11. 立即停止条件

出现疼痛、明显牵拉、异响、卡滞、绳索松脱、指环滑移、异常发热、失控运动或方向与预期不一致时：

1. 立即切断物理电源；
2. 不要依赖软件等待恢复；
3. 不要通过提高扭矩、扩大范围或反复重启绕过故障；
4. 排查完成后先回到无人佩戴台架验证。

本实验只能表述为在当前测试位置、保持姿态和单人佩戴条件下的工程性串扰观察，不能仅凭重复段外推为一般人群的完全机械解耦。
