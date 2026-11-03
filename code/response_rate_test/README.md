# Mglove 三自由度舵机轴最高稳定响应频率测试

本目录测量完整手套台架中三个驱动自由度的**舵机编码器轴最高稳定跟踪频率**：

- ID 1：PIP屈伸；
- ID 2：MCP屈伸；
- ID 3：MCP侧摆。

测试使用各自由度安全ROM中点附近的正弦目标。每次运行先选择50%或80% ROM峰峰值；同次的低频预检和正式扫频只使用这一种摆幅。结果只说明舵机轴跟踪能力，不能替代绳驱末端或人体关节角测量。

**PIP 50%／80%共用、最高7.00 Hz（新配置）**：先按第5节上传本目录`response_rate_test.ino` **v4.2**，确认启动标题为`Mglove response_rate_test v4.2`；旧v4.1不会被新配置接受。然后在本目录运行：

```powershell
& python ".\response_capture.py" run ".\test_config_P01_pip_rom50_80_delay20_max7hz.json" --port COM8
```

输入`50`或`80`，**一次运行只测试所选摆幅**：50%目标`2415..2529`（±57 raw），80%目标`2380..2564`（±92 raw），中心均为2472。两者均以0.50 Hz同摆幅预检，正式扫频从2.00 Hz开始，上限7.00 Hz。程序先要求操作者确认当前装配下所选区间已在断扭矩状态手动验证；输入`n`会在打开串口前退出。7.00 Hz是扫频上限，**不是已经通过的结果**。

**PIP硬件状态提醒（2026-09-15）**：操作者报告ID 1为STS3032，并选择7.4 V；此设定已记入新配置，但STS3032具体版本、额定电压及现有固件保护适配性未独立核实。PIP绳张力曾改变，因此运行前仍须核验所选运动区间；人工确认不是软件实测限位或供电安全证明。v4.2在80%／7 Hz时将频率—半幅限制放宽至`644000 mHz·raw`，按现有4095 counts/s速度模型仅剩约1.2%名义余量；速度与扭矩命令值、位置边界、温度、心跳及急停逻辑均未提高或移除。旧PIP在0.50 Hz预检曾因26.5 ms相位折算延迟停止；提高上限不会绕过预检或改变20 ms通过标准。不要手工跳过确认或关闭固件保护。

**原P01 PIP屈伸50%／20 ms、5 Hz配置（当前暂停运行）**：来源为`P01_pip_20260913_223921`的5轮合格ROM，ID 1舵机区间`2357..2588`，中心`2472`，目标`2415..2529`（半幅`±57 raw`）。以下仅保留历史命令；在上述硬件问题处理前不要再次执行：

```powershell
& python ".\response_capture.py" run ".\test_config_P01_pip_rom50_delay20.json" --port COM8
```

百分比提示输入`50`；0.50 Hz同摆幅预检后从2.00 Hz正式扫频，上限5.00 Hz。程序在扭矩使能前检查ID 1启动读数是否位于来源ROM区间内，但这**不能证明重新装配后的绳路和限位安全**。若装配有变化，先停止，重新核验当前PIP安全区间；不要仅凭旧编码值运行。

**重测P01 MCP屈伸50%／20 ms，扩展频率上限至8.00 Hz**：先按第5节将当前`response_rate_test.ino`编译并上传到Mega，串口启动标题应为`Mglove response_rate_test v4.2`（原v4.1也兼容此配置）。然后在本目录运行：

```powershell
& python ".\response_capture.py" run ".\test_config_P01_mcp_anchor2259_span302_rom50_delay20_extended8hz.json" --port COM8
```

百分比提示输入`50`。保守区间仍为`1957..2259`、中心`2108`，预检和正式半幅均为`±75 raw`（目标`2033..2183`）；0.50 Hz预检后从2.00 Hz正式扫频。8 Hz是根据`4095 counts/s`速度设置和75-count半幅计算的受约束上限，**不是无限频率，也不保证舵机可通过8 Hz**。旧v4固件只接受到5 Hz，此专用配置会在使能扭矩前拒绝它。装配、绳路、限位或供电条件改变时，先重新核验，不要直接运行。

**当前P01 MCP屈伸80%／20 ms测试**：在本目录运行

```powershell
& python ".\response_capture.py" run ".\test_config_P01_mcp_anchor2259_span302_rom80_delay20.json" --port COM8
```

百分比提示输入`80`；此专用配置会拒绝`50`，且在拒绝时不会打开串口。确认运动前核对保守区间`1957..2259`、中心`2108`、预检和正式测试半幅均为`±120 raw`（目标`1988..2228`）以及“20 ms判据”；任一不符就输入`n`或`q`停止。当前高端2259到中点2108需先移动151 raw。0.50 Hz预检使用**同一80%摆幅**，正式扫频从**2.00 Hz**开始。先在舵机供电端核实运动时7.4 V稳压，并满足第2节安全条件；若装配或绳路已变，不要沿用此区间。**不要把旧的`test_config_P01_mcp_anchor2265_span302.json`用于本次测试**。

**当前P01侧摆50%／20 ms测试**：

```powershell
& python ".\response_capture.py" run ".\test_config_P01_side_anchor2259_span459_delay20.json" --port COM8
```

百分比提示输入`50`。0.50 Hz安全预检完成后，正式扫频从**2.00 Hz**开始。确认运动前核对终端显示保守区间`1800..2259`、中心`2030`、半幅`±114 raw`以及“20 ms判据”；任一不符就输入`n`或`q`停止。须先满足第2节安全条件。**不要把旧的`test_config_P01_side.json`用于本次测试**：它使用旧区间`1815..2274`，且默认按20°／原始NRMSE判定。

**P01侧摆80%／20 ms测试**：在本目录运行

```powershell
& python ".\response_capture.py" run ".\test_config_P01_side_anchor2259_span459_rom80_delay20.json" --port COM8
```

百分比提示输入`80`。配置固定保守区间`1800..2259`、中心`2030`，预检和正式半幅均为`±183 raw`（目标`1847..2213`）。0.50 Hz同摆幅预检通过后从2.00 Hz正式扫频，最高只到**3.35 Hz**：更高频率的80%正弦目标会接近或超过4095 counts/s速度设置。本配置接受v4、v4.1或v4.2固件，无须仅为此再改固件。80%比此前50%更接近边界；若装配、绳路、限位或张力有变化，先重新核验区间，不要直接运行。

## 1. 目录内容

```text
response_rate_test/
├── response_rate_test.ino    Mega 2560测试固件
├── response_capture.py       ROM配置准备和串口扫频采集
├── response_4hz_side.py       P01侧摆50%保守区间的4 Hz单点探测
├── response_analyze.py       离线指标、图表和汇总
├── test_response_offline.py  不连接硬件的单元测试
├── test_response_4hz_offline.py  4 Hz程序的离线测试
├── requirements.txt
├── data/                     原始实验数据（Git忽略）
├── results/                  分析结果（Git忽略）
└── legacy_criterion/         旧判据历史数据与对应结果（Git忽略）
    ├── data/P01/
    └── results/
```

现有 `human_rom_test/` 只作为ROM数据源；本测试不会修改其中的原始数据或分析结果。重新安装后若舵机编码整体改变，可生成单独标记的保守测试区间配置，不能把它称为重新测得的人体ROM。

2026-09-14已将四组使用旧20°相位/原始NRMSE判据的P01历史采集及各自图表移入`legacy_criterion/`，保留原批次文件名和`data/P01/`、`results/`配对结构。当前`data/`和`results/`仅保留20 ms判据采集；归档不会重算或修改原始CSV。旧判据与20 ms判据的频率数值不可直接比较。

## 2. 安全边界

正式扫频只能在**完整机构台架、无人佩戴**状态下进行。开始前确认：

1. Mega 2560、FE-URT-2和三轴舵机接线正确并共地；逐轴核对实物型号及其额定电压。PIP新配置记录的是操作者选择的7.4 V，不代表已核实STS3032具体版本或证明旧STS3020保护假设适用。
2. 固定映射仍为PIP=ID1、MCP=ID2、侧摆=ID3；不要临时修改ID或舵机波特率。
3. 手套、绳路和固定架没有卡滞、松脱、夹点或障碍物，操作者可以立即切断舵机电源。
4. 上传、复位和首次回中时机构周围无人；串口监视器和Python程序不能同时占用COM口。
5. 不要使用 `finger_main.ino` 或旧 `servo_wiggle_test.ino` 代替本目录固件。

固件上电立即关闭ID 1～3的扭矩。运动必须依次经过ROM配置、回中和运行命令，并依赖100 ms主机心跳。以下情况会停止位置写入并关闭三轴扭矩：

- 超过500 ms没有心跳；
- 三次连续位置读取失败；
- 被测轴目标或反馈越过导入ROM或明确记录的保守舵机测试区间硬边界；
- 舵机温度达到55°C；
- 电流反馈有效且超过约1.5 A并持续500 ms；ID 1的STS3032电流反馈能力尚未在当前硬件上核实，不能依赖这一项代替物理断电；
- 回中超过15秒；
- 正弦结束后15秒内不能稳定回到中点；
- 收到 `x`、主机捕获到Ctrl+C，或运行期间按下空格键/Esc软件急停。

固件目前不以低电压读数自动急停。若运动中的`H v`明显低于预定的`74`（单位0.1 V），应先停止测试，用万用表在舵机供电端核查运动时电压和接线压降；不要将供电条件不一致的频率结果直接比较。

固件只写SRAM中的目标、扭矩开关和本次扭矩限制，不修改EEPROM、舵机ID、波特率或持久保护参数。

当前版本只允许`0..4095`内不跨零的单圈ROM。若两个端点分布在0和4095两侧，`prepare`
会直接拒绝配置；不要通过把最大位置限制设为0来绕过检查。跨零ROM必须重新采集或先从
机械布置上调整安全零点，使完整运动范围在单圈坐标内连续表示。

## 3. Python环境与离线检查

预期解释器为项目环境：

```powershell
& python -m pip install -r requirements.txt
& python -m unittest -v test_response_offline.py
```

单元测试不会导入 `pyserial`、打开COM口或驱动舵机。它覆盖：

- 固件遥测解析；
- ROM质量检查、端点聚合、中点与80%/20%摆幅；
- 跨越0/4095的异常ROM拒绝；
- 频率序列和0.05 Hz细化；
- Arduino `micros()` 回绕；
- 已知幅值和相位的正弦拟合；
- NRMSE、丢样、保持轴漂移和2/3多数确认判定。

## 4. 由一个或多个ROM结果生成配置

准备步骤完全离线，不会打开串口。可以只提供一个自由度，也可以提供同一参与者的多个ROM结果。

只准备MCP侧摆（Windows PowerShell单行命令）：

```powershell
& python ".\response_capture.py" prepare --side-rom "..\human_rom_test\results\P01_side_20260824_212944" --output ".\test_config_P01_side.json"
```

只准备MCP屈曲（将目录名中的时间戳替换为不跨0/4095的实际结果）：

```powershell
& python ".\response_capture.py" prepare --mcp-rom "..\human_rom_test\results\P01_mcp_20260912_205129" --output ".\test_config_P01_mcp.json"
```

只准备PIP屈伸（现有P01合格ROM结果）：

```powershell
& python ".\response_capture.py" prepare --pip-rom "..\human_rom_test\results\P01_pip_20260913_223921" --output ".\test_config_P01_pip.json"
```

三个自由度都已完成ROM后，也可一次生成完整配置：

```powershell
& python ".\response_capture.py" prepare --pip-rom "..\human_rom_test\results\P01_pip_YYYYMMDD_HHMMSS" --mcp-rom "..\human_rom_test\results\P01_mcp_YYYYMMDD_HHMMSS" --side-rom "..\human_rom_test\results\P01_side_YYYYMMDD_HHMMSS" --output ".\test_config_P01.json"
```

程序要求：

- `analysis_config.json` 的条件为 `worn-isolated`；
- 舵机映射与ID 1/2/3固定映射完全一致；
- `rom_trials.csv` 中相关循环全部通过质量检查；
- 每个有效循环必须恰好有两个不同的质量合格的电机极限位置；无效端点舍去，重测编号可以是endpoint 3等；
- 若Trial 1作为两点标定而未出现在`motor_endpoint_comparison.csv`，则从`motor_calibration.csv`读取其两个合格标定端点；
- 如果一次提供多个结果，它们必须来自同一参与者；
- 两端点都在`0..4095`内，且数值跨度小于半圈；跨零ROM会被拒绝。

程序按人体关节最小/最大角度配对每轮的两个电机端点，分别求编码器中位数，再计算：

```text
center = round((low + high) / 2)
run_amplitude = floor((high - low) × selected_percent / 200)
```

`prepare`生成的schema v2配置仍保留原80%正式/20%预检摆幅字段，供旧流程和历史数据识别；`run`会只读复核来源ROM，再根据本次选择重算两个运动阶段的摆幅，并把实际选择写入该次`test_config.json`。无需为50%重新采集ROM或执行`prepare`。普通配置的`low_raw/high_raw/center_raw`必须在`0..4095`内，中心±所选摆幅不得越过来源ROM；明确标记的重新锚定配置必须通过手动见证区间和来源跨度的额外核验。仍须人工检查参与者、来源目录、舵机ID、边界和中点。仅提供`--side-rom`时，`run`只主动测试ID 3。

### 重新安装后的MCP屈伸或侧摆保守舵机区间

仅当ID 2或ID 3重新安装导致编码偏移、但旧ROM的舵机跨度仍想作为保守测试宽度使用时，先在**断扭矩**下确认当前读数较大的一侧极限，再用手动移动或固件受控运动的编码遥测确认低侧实际到达的读数。后者必须不高于“高端－旧配置跨度”，以证明整个拟定区间都在实际走过的路径内。`reanchor-mcp`和`reanchor-side`只生成新配置，不连接串口、不改原ROM数据。**下列是历史生成示例，不是当前测试的运行命令；当前测试使用文首配置。**

```powershell
& python ".\response_capture.py" reanchor-mcp ".\test_config_P01_mcp.json" --anchor-high 2265 --witness-low 1740 --output ".\test_config_P01_mcp_anchor2265_span302.json"
& python ".\response_capture.py" reanchor-side ".\test_config_P01_side.json" --anchor-high 2197 --witness-low 1738 --witness-mode controlled --output ".\test_config_P01_side_anchor2197_span459.json"
```

此例生成区间`1963..2265`、中心`2114`；运行时选择50%得到峰值半幅`±75`，目标`2039..2189`。这是“旧302格跨度在当前编码下的保守舵机测试区间”，**不是重新测得的完整人体ROM**，所以其50%频率结果只能与同一测试区间定义的数据比较。新数据目录带`_reanchored`，配置、CSV、汇总和图题都记录区间来源。若当前高端读数变化、绳路或机械装配改变，应重新手动核验；不能沿用这份配置。

上述侧摆示例是**2026-09-13的历史区间**：`--witness-mode controlled`表示低侧`1738`是通过固件受控运动的编码遥测实际读到；其区间为`1738..2197`、中心`1968`。当前侧摆高端已重新读到`2259`，本次测试应使用文首的新配置。不能把口头可达但未读到的数值写作“遥测见证”。

## 5. 编译和上传固件

1. 关闭所有串口程序并让机构保持无人佩戴。
2. Arduino IDE打开 `response_rate_test/response_rate_test.ino`。
3. 选择 `Arduino Mega or Mega 2560` 和正确COM口。
4. 确认已安装项目正在使用的FEETECH `SCServo` 库。
5. 只执行编译和上传；上传后不要直接发送运动命令。
6. 在串口监视器115200 baud下复位，应看到：

```text
=== Mglove response_rate_test v4.2 ===
SAFE START: torque is off; no motion until n/c/a/g
INFO speed_unit=encoder_counts_per_second test_speed=4095 center_speed=300 test_acc=0 center_acc=5
INFO servo id=1 detected=1
INFO servo id=2 detected=1
INFO servo id=3 detected=1
INFO servos_found=3
F us=... q=... st=0 j=0 f=0 tp=... ap=... e=0
H us=... st=0 p1=... p2=... p3=... sp=0 c=0 v=0 tm=0
```

`F`应约100 Hz持续输出，`H`应约10 Hz持续输出；空闲状态的`H`只读三个舵机位置，不会使能扭矩。所有位置必须在0～4095内。三个舵机没有全部检测到或没有连续`F/H`遥测时，不得继续。预检完成后关闭串口监视器。

v4.2在v4.1基础上，仅把5 Hz以上的频率—半幅乘积上限从`619000`提高到`644000 mHz·raw`，允许PIP 80%（±92 raw）测试到7.00 Hz；4095速度命令值、扭矩、位置、温度、心跳和急停逻辑不变。旧配置要求的v4或v4.1标题可匹配v4.2；新的PIP 50%／80%共用7 Hz配置**只接受v4.2**。新固件未上传前不要运行该共用配置；旧PIP 80%／6.70 Hz配置仍可使用v4.1。

若主机在总安全确认输入`y`后报告启动握手失败：

- 完全没有串口数据：确认COM口属于Mega、USB线可传数据，并重新上传本目录的固件；
- 输出乱码：确认串口为115200 baud且没有选错设备；
- 出现`human_rom_test`、`R ...`、`finger_main`或`T ...`：Mega上仍是其他测试固件，需要重新上传；
- 只有正确标题但没有连续`F/H`：复位Mega；若仍然如此，重新上传当前版本固件。

Python打开串口时Mega通常会复位，程序会先等待合法`F`遥测，再发送断扭矩命令；握手成功且取得空闲`H`位置以后才启动心跳和后续交互。握手阶段不会发送位置目标或使能扭矩。

## 6. 执行台架扫频

`run` 会产生真实运动，必须显式指定实际COM口：

MCP屈伸80%／20 ms（使用本次专用配置，不要使用旧的`test_config_P01_mcp_anchor2265_span302.json`）：

```powershell
& python ".\response_capture.py" run ".\test_config_P01_mcp_anchor2259_span302_rom80_delay20.json" --port COM8
```

MCP屈伸50%／20 ms扩展至8 Hz（需v4.1或v4.2固件）：

```powershell
& python ".\response_capture.py" run ".\test_config_P01_mcp_anchor2259_span302_rom50_delay20_extended8hz.json" --port COM8
```

MCP侧摆50%／20 ms（使用已核验的新侧摆配置）：

```powershell
& python ".\response_capture.py" run ".\test_config_P01_side_anchor2259_span459_delay20.json" --port COM8
```

MCP侧摆80%／20 ms（固定选择80%，频率安全上限3.35 Hz）：

```powershell
& python ".\response_capture.py" run ".\test_config_P01_side_anchor2259_span459_rom80_delay20.json" --port COM8
```

PIP屈伸50%／20 ms原5 Hz命令（历史记录，当前硬件状态下不要执行）：

```powershell
& python ".\response_capture.py" run ".\test_config_P01_pip_rom50_delay20.json" --port COM8
```

PIP 8 Hz离线准备配置为`test_config_P01_pip_rom50_delay20_extended8hz.json`。它保留原区间、50%半幅、2.00 Hz起点和20 ms判据，仅把硬上限改为8.00 Hz、要求v4.1固件；**当前没有可执行的PIP 8 Hz测试命令**。`run_blocked_reason`会在任何串口动作前阻止误运行，不能通过手工删除该字段来代替实物型号、电压、绳路和保护核验。

当前需要50%或80%且上限均为7.00 Hz时，使用文首的`test_config_P01_pip_rom50_80_delay20_max7hz.json`和v4.2固件；每次运行先选择一个百分比，不能在同一轮混测。旧50%／8 Hz准备配置仍保持锁定，旧80%／6.70 Hz配置仍可用于复现历史条件。

旧PIP **80% ROM／6.70 Hz**配置为`test_config_P01_pip_rom80_delay20_extended6p7hz.json`，固定选择80%，记录操作者选择的7.4 V（不是型号额定值验证），预检和正式运动半幅均为`±92 raw`，目标`2380..2564`，20 ms正式扫频从2.00 Hz开始、硬上限6.70 Hz；要求v4.1或v4.2固件。仅需复现旧上限时，在当前装配、断扭矩状态下手动确认目标两端顺畅可达且未碰机械限位后运行：

```powershell
& python ".\response_capture.py" run ".\test_config_P01_pip_rom80_delay20_extended6p7hz.json" --port COM8
```

输入`80`后程序先要求确认本次目标区间；输入`n`会在打开串口前退出。随后还须确认供电、ID和急停，接着才会进行0.50 Hz预检；预检未通过不会进入2.00 Hz正式扫频。若直接运行旧PIP 50%配置并输入80，会在打开串口前被拒绝。

程序不会探测或猜测COM口。单轴测试先选择摆幅，再给出三个`[y/n]`确认；侧摆50%的终端关键信息应类似：

```text
本次测试使用多少保守舵机测试区间峰峰值？输入50或80，q取消 [50/80/q]: 50
本次采用20 ms判据：原始NRMSE只记录，不作为PASS门槛；正式扫频从2.00 Hz开始
MCP侧摆 测试区间: 1800..2259, 中心 2030, 峰值半幅 ±114 raw
确认7.4 V稳压、ID1/2/3正确、急停可用并允许打开串口？[y/n]: y
确认整机台架无人佩戴、周围无障碍物，开始50% 保守舵机区间、0.50 Hz预检？[y/n]: y
确认预检运动方向、绳路和限位正常，开始50% 保守舵机区间正式测试？[y/n]: y
```

摆幅只接受`50`或`80`，其他输入会重新询问；MCP和PIP的80%专用配置要求输入`80`，误选`50`会在连接前退出。输入`q`可在打开串口和创建运行目录前取消。确认只接受单个`y`（大小写均可）；输入`n`、直接回车或其他文字都会安全取消。总确认被拒绝时不会打开串口；预检或正式确认被拒绝时会发送断扭矩命令并关闭串口。如果配置中还包含PIP或MCP，程序会对每个自由度分别请求预检和正式确认；同一次运行所有自由度使用同一百分比。单轴侧摆测试时，固件仍要求ID 1～3全部在线；程序先在断扭矩状态读取ID 1/2当前位置，再在ID 3运动期间以受限扭矩保持该位置。

每轴先以所选区间峰峰值、0.50 Hz运行预检。只有预检按本次所选判据、通信和保持状态均通过，而且操作者确认方向、绳路和限位正常，才进入同摆幅正式测试。**选择80%时，预检运动幅度也为80%，大于旧版20%预检**；务必在无人佩戴的台架上观察绳路和限位。每一段开始前，终端都会先显示自由度、阶段、重复编号、当前频率、周期数和预计正弦运动时长。

每个正式频率段包含2个过渡周期和5个分析周期。旧`legacy`判据从1.00 Hz开始；当前`delay20`判据从**2.00 Hz**开始。随后按1.25倍粗扫，普通配置最高5 Hz，MCP屈伸50%扩展配置最高8 Hz，PIP共用配置的50%和80%均最高7 Hz，旧PIP 80%配置最高6.70 Hz，侧摆80%速度受限配置最高3.35 Hz，并在通过/失败区间内以0.05 Hz细化。正式扫频中的每个有效段只判定一次。每轴完成三次独立扫频后，以三轮截止频率的中位数作为候选；候选固定测试三次，至少两次通过即接受，否则候选降低0.05 Hz并重新进行完整三次确认。若少于两轮能在本次正式起点频率通过，最终结果为N/A；2.00 Hz以下只做安全预检，不作为新判据的正式性能结果。

被测轴使用：

- STS位置模式速度字段按编码器counts/s解释，正式速度命令使用本地STS驱动的默认高速度值`4095 counts/s`（约60 RPM）；
- 加速度参数 `0`，不增加额外平滑限制；
- 测试轴扭矩限制 `1000/1000`；
- 已选其他轴使用各自ROM中点，未选轴使用启动时实测位置，均以 `300/1000` 保持。

回中速度为`300 counts/s`（约26.4 deg/s），回中加速度参数为`5`。旧版固件曾将`92`误当作约67 RPM，实测却形成约92 counts/s的人工限速，导致80% ROM在0.25 Hz下只有约41%目标振幅；v2已修正该单位错误。v3加入高速段末尾的受控回中流程；v4修正进入回中状态同一轮循环内的毫秒时间戳回绕误判，并恢复为严格单圈位置控制；v4.1增加5～8 Hz受限配置能力；v4.2为PIP 80%／7 Hz把速度余量从约5%缩小到约1.2%。固件会在整周期结束后保持扭矩，以回中速度把被测轴稳定在中点500 ms，之后才报告完成并允许主机断扭矩。上传当前固件后的第一次运行必须重新执行所选ROM摆幅的预检，不得沿用旧版正式结果。

若某段在正弦运动开始前发生回中超时，主机会将其标为`INVALID`而不是响应`FAIL`，断扭矩后自动重试一次。连续两次仍无法形成有效运动段时会安全终止本次实验，要求检查绳路和回中位置；不会把该段写成0 Hz性能结果。

运行期间按**空格键或Esc**会立即发送`x`，无需按回车；Ctrl+C仍然有效。终端窗口必须保持焦点，软件急停不能替代物理断电。任何异常声响、过热、绳索卡滞或机构松脱都应立即切断舵机电源。

## 7. 指标定义

固件以200 Hz更新正弦目标，以100 Hz读取被测轴编码器，并以10 Hz读取三轴位置及被测舵机速度、电流、电压、温度。分析阶段在已知命令频率下分别拟合：

```text
angle(t) = offset + a·sin(2πft) + b·cos(2πft)
amplitude = sqrt(a² + b²)
phase = atan2(b, a)
```

默认 `legacy` 判据下，某频率只有同时满足以下条件才通过：

- 实测/目标幅值比为0.90～1.10；
- 目标相位减实测相位的绝对值不超过20°；
- 目标与实测逐样本RMSE不超过目标峰峰值的10%；
- 固件遥测丢样不超过1%；
- 另外两轴相对中点最大漂移不超过25 raw counts；
- 没有运行中的固件故障、越界或未完成段。未进入正弦运行的回中故障属于无效段，不参与性能判定。

最终值为固定三次确认中至少两次通过的最高频率。三轮截止频率的平均值只作描述，中位数用于产生初始候选。旧`legacy`结果名称为：

> 舵机轴最高稳定跟踪频率（Hz）

当前侧摆配置采用的`delay20`判据见第11节，结果另称“舵机轴最高20 ms相位折算响应频率”；不得将两种判据的数值混为一谈。

## 8. 数据和图表

每次采集写入：

```text
data/<participant>/response_<participant>_<dof(s)>_rom<50|80>_<timestamp>/
├── test_config.json
├── metadata.json
├── serial_raw.log
├── telemetry.csv
├── health.csv
└── segments.csv
```

正常完成后会自动分析，也可离线重新运行：

```powershell
& python ".\response_analyze.py" ".\data\P01\response_P01_mcp_rom50_YYYYMMDD_HHMMSS"
```

如需重新分析归档的旧判据批次，须同时指定归档内输出路径，以免把旧图表重新写回当前`results/`：

```powershell
& python ".\response_analyze.py" ".\legacy_criterion\data\P01\response_P01_mcp_20260912_215619" --output ".\legacy_criterion\results\response_P01_mcp_20260912_215619"
```

新结果写入同名目录 `results/response_<participant>_<dof(s)>_rom<50|80>_<timestamp>/`；重新锚定区间增加`_reanchored`，20 ms判据再增加`_delay20ms`，5 Hz以上扩展配置增加上限标记，例如8 Hz为`_max8hz`、7 Hz为`_max7hz`、6.70 Hz为`_max6p7hz`。多自由度测试按 `pip_mcp_side` 顺序拼接。已有未标百分比的历史数据和结果目录保持原名，分析时仍使用其配置中的正式/预检摆幅。目录内包括：

- `per_frequency_metrics.csv`；
- `highest_stable_frequency.csv`；
- `summary.md`；
- 最终多数确认的临界通过段和高于最终值的首个多数失败频率的目标/实测电机角度—时间PNG/SVG；若多数确认尚未完成，也会输出最高有效通过点的`timeseries_<dof>_best_valid`图；
- 指标—频率PNG/SVG：旧判据显示幅值比、相位滞后和原始NRMSE；20 ms判据显示幅值比、相位折算时间偏移和相位对齐NRMSE；
- 三自由度最高稳定频率对比PNG/SVG。

## 9. 固件串口协议摘要

主机端使用以下命令，普通实验不需要手工输入：

```text
n <pip_center> <mcp_center> <side_center>
c <id> <low> <high> <center> <amplitude> <frequency_mHz> <cycles>
a      回中并进入READY
g      开始整周期正弦段；结束后稳定回中，再输出OK done
k      心跳
x      立即停止并断开三轴扭矩
?      状态
```

100 Hz主遥测：

```text
F us=<micros> q=<seq> st=<state> j=<id> f=<mHz> tp=<target> ap=<actual> e=<fault>
```

10 Hz健康遥测：

```text
H us=<micros> st=<state> p1=<raw> p2=<raw> p3=<raw> sp=<speed> c=<current> v=<0.1V> tm=<degC>
```

主机仅把字段完整且恰好符合上述格式的`F`、`H`行写入各自CSV。若串口偶发把两行粘成`F ... e=0H ...`，原始内容仍保留在`serial_raw.log`，但该畸形行不参与拟合或健康指标；丢失的`F`序号仍按原丢样规则计算。采集线程若发生真正的串口或写盘异常，会尝试发送`x`并向主流程报告错误，不把整次测试记为完成。

## 10. 侧摆4 Hz单点探测（不改变原扫频结果）

`response_4hz_side.py`固定使用**历史**`test_config_P01_side_anchor2197_span459.json`：P01、ID 3、
保守区间`1738..2197`、中心`1968`、50%峰值半幅`±114 raw`，正弦目标为`1854..2082`。
当前只读高端为2259，已超出该程序的旧区间高端2197；**不要用此4 Hz专用程序进行当前侧摆测试**，应使用文首的通用扫频命令。若装配、锚点、绳路或供电状态自上次区间见证后有变化，也不能沿用此程序直接运动。
程序会在打开串口之前复核配置及来源ROM，并再次请求人工安全确认；4 Hz单点程序可使用本目录`response_rate_test.ino` v4、v4.1或v4.2，**无需仅为单点测试另行上传**。

在确认Mega 2560、COM口、STS3020 ID1/2/3、7.4 V稳压、无人佩戴和物理断电手段后运行（端口以实际情况为准）：

```powershell
& python ".\response_4hz_side.py" run --port COM8
```

先执行**同摆幅0.50 Hz、7周期预检**。预检通过且操作者再次确认运动正常后，才做**4.00 Hz、每次7周期、最多3次**的单点探测；每次之间再次询问`y/n`。4 Hz下每段正弦约1.75秒。原来的0.90–1.10幅值比、通信、保持轴漂移和固件安全故障仍受监测；仅相位滞后和NRMSE超出旧判据时继续采样，不将其误记为安全通过或最高稳定跟踪频率。任何未完成段、固件故障、幅值不足、丢样或保持轴异常都会停止后续测试。每段开始及结束均断扭矩，空格/Esc和Ctrl+C仍可急停。

本程序**不提前发送指令**。结果分别报告目标与实测的原始NRMSE、相位滞后换算的毫秒数，以及仅供诊断的“事后相位对齐NRMSE”。后者仅说明固定延迟以外的波形误差，不能证明实时预测控制已成功。新原始数据写入`data/P01/response_P01_side_rom50_probe4hz_<timestamp>/`；
`results/`中的同名目录包含`probe_metrics.csv`、`summary.md`和每次4 Hz目标/实测角度—时间PNG（图像依赖matplotlib）。不会覆盖或重算既有50%/80%扫频结果。

已有采集可不连接舵机地重新分析：

```powershell
& python ".\response_4hz_side.py" analyze ".\data\P01\response_P01_side_rom50_probe4hz_YYYYMMDD_HHMMSS"
```

## 11. 50%／80%区间的20 ms判据扫频

运行 `response_capture.py run <已核验的单轴或多轴配置> --port <实际COM口> --criterion delay20`，在运行时按配置选择`50`或`80`。若配置本身含有`tracking_criterion: delay20`，可省略命令行判据；旧配置仍默认`legacy`。新判据按基波正弦拟合的相位差计算带符号时间偏移 `delay_ms = phase_lag_deg / (360 × frequency_hz) × 1000`，要求其绝对值不超过20 ms。它是**周期信号的相位折算值**，不是实测的指令传输或手指末端端到端延迟。

幅值比仍须在0.90～1.10；事后只消去最佳固定相位差的归一化RMSE不得超过目标峰峰值的10%；丢样、保持轴漂移、越界、故障、7周期段、三轮扫频和2/3多数确认规则均不变。**原始NRMSE继续显示和保存，但不再作为此判据的PASS门槛。** 相位对齐只用于评估波形失真，不会提前发送指令。预检同样使用本次所选摆幅、0.50 Hz和20 ms判据；正式扫频从2.00 Hz起，不能用预检推断低于2 Hz的正式结果。

结果目录增加`_delay20ms`，配置、元数据、CSV和汇总明确记录判据；曲线图显示幅值比、相位折算时间偏移和相位对齐NRMSE。旧数据缺少`tracking_criterion`时仍按`legacy`分析，原目录不会自动改名或重算。新报告应称为“舵机轴最高20 ms相位折算响应频率”，不能与旧20°/原始NRMSE定义的最高稳定跟踪频率直接混用。

侧摆新配置 `test_config_P01_side_anchor2259_span459_delay20.json` 记录2026-09-14在COM8安全空闲遥测中反复读到的高端2259；沿用质量检查后的旧ROM跨度459，推算保守低端1800、中点2030，50%半幅114，目标1916..2144。低端1800**不是本次实测极限**；它高于此前固件受控运动确实到达的1738，且操作者确认此后舵盘安装、绳路、限位和张力均未变。配置保存了该证据链，不修改旧配置。若当前装配改变，必须重新核验，不能沿用此文件。该配置默认使用`delay20`和2.00 Hz正式起点，实际运行仍会再次询问50/80和各安全确认；本次需要选50。

侧摆80%配置 `test_config_P01_side_anchor2259_span459_rom80_delay20.json` 沿用同一保守区间和证据链，固定选择80%；`floor(459×80/200)=183 raw`，目标1847..2213。距保守低/高边界分别约47/46 raw。为不让正弦目标峰值速度超过4095 counts/s设置的95%，按0.05 Hz网格把正式上限设为3.35 Hz；此上限是测试边界，不保证能跟踪到3.35 Hz。80%预检也会到达同样的目标端点；若机械条件有变化，必须重新确认可达范围。

MCP屈伸新配置 `test_config_P01_mcp_anchor2259_span302_delay20.json` 记录2026-09-14在COM8空闲遥测中连续读到的ID 2高端2259；沿用合格来源ROM跨度302，推算保守低端1957、中点2108，50%半幅75，目标2033..2183。低端1957同样**不是本次实测极限**；它高于此前断扭矩手动到达的1740，操作者确认装配和绳路未变。该配置默认`delay20`和2.00 Hz正式起点；运行时选50，并先观察0.50 Hz同摆幅预检。若机械条件变化，必须重新核验区间。读取时遥测电压约7.2～7.3 V，正式测试前仍需用电源和测量确认7.4 V稳压条件。

本次80%专用配置 `test_config_P01_mcp_anchor2259_span302_rom80_delay20.json` 沿用上述保守区间和证据链，并固定`required_rom_percent=80`；预检和正式半幅均为`floor(302×80/200)=120 raw`，目标`1988..2228`，不等于新测得的人体ROM端点。输入50会在连接前退出。80%预检幅度比50%大，必须先核实当前机械装配、绳路、限位、急停和运动时舵机端电压；旧50%采集或之前供电异常的采集不能证明本次80%运动安全。

MCP屈伸50%扩展配置 `test_config_P01_mcp_anchor2259_span302_rom50_delay20_extended8hz.json` 沿用相同保守区间，固定选择50%，半幅75、目标2033..2183。主机和v4.1固件共同限制最高8.00 Hz；8 Hz时正弦目标理论峰值速度约`2π×8×75=3770 counts/s`，低于4095 counts/s速度设置，但不代表实际负载下仍可跟踪。v4固件在握手阶段会被拒绝；没有自动上传或自动改变舵机EEPROM。其他ROM百分比或自由度不适用此扩展配置。旧采集保持原样，不会重算。

PIP原配置 `test_config_P01_pip_rom50_delay20.json` 来自2026-09-13的5轮合格ROM。端点按每轮ID 1两侧编码的中位数得到`2357..2588`，跨度231，中心2472；50%半幅为`floor(231×50/200)=57 raw`，预检与正式目标同为`2415..2529`。这段轨迹也位于5轮实际舵机端点的共同覆盖区间`2376..2578`内。原配置固定选择50%、20 ms判据、2.00 Hz正式起点及5.00 Hz上限。PIP 8 Hz准备配置保持相同目标，在8 Hz时理论峰值速度`2π×8×57≈2865 counts/s`，且固件频率—半幅乘积`8000×57=456000`低于619000限制；这些只说明命令参数落在软件边界内，**不能证明STS3032在当前张力、供电下能安全达到8 Hz**。采集以来PIP绳张力已变，旧ROM不能证明当前路径安全；须先重新核验，不能直接使能ID 1扭矩。程序只读检查当前ID 1编码是否在来源区间内，越界时保持断扭矩退出，但区间内的单点读数也不能代替机械核验。

PIP 80%历史配置 `test_config_P01_pip_rom80_delay20_extended6p7hz.json` 保持同一来源ROM与中心，半幅`floor(231×80/200)=92 raw`，目标`2380..2564`。目标在原5轮端点共同覆盖区间`2376..2578`内，但低侧只留4 raw余量，且当前绳张力已经改变，不能把旧端点视为现有机械限位。按速度设置4095 counts/s预留5%余量，6.70 Hz时理论峰值速度约`2π×6.70×92≈3873 counts/s`；v4.1固件频率—半幅乘积为`6700×92=616400`，低于619000，而下一格6.75 Hz的乘积`6750×92=621000`超限。新共用配置要求v4.2，将乘积上限提高到`644000`，因此7.00 Hz时`7000×92=644000`刚好被接受，理论峰值约`4046 counts/s`，相对4095仅约1.2%名义余量；7.05 Hz则被拒绝。这是**软件允许的测试上限，不是已经通过的频率或实际负载下的速度保证**。
