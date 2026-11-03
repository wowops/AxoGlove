/*
 * finger_main.ino — Mglove 食指力反馈固件
 *
 * 硬件: Arduino Mega 2560 + FE-URT-2 + SCS-Y4-2012 数据分线板
 * 舵机: 3× STS/SMS 系列, 通过 SMS_STS 类驱动
 * 自由度: MCP 内收外展 + MCP 屈曲伸展 + PIP 屈伸伸展
 *
 * 力控方式: 扭矩限制寄存器 + 虚拟弹簧锚点 (SMS_STS 无原生力控)
 * 角度反馈: 舵机内部位置传感器, 带跨圈解缠绕
 */

#include "SCServo.h"
#include <math.h>

// =====================================================================
// 编译期常量
// =====================================================================

// --- 舵机 ID 分配 (索引指) ---
// 对应 client_record_v0.py 中的编号体系
static const uint8_t SERVO_ID_MCP_ABD  = 1;   // MCP 内收外展
static const uint8_t SERVO_ID_MCP_FLEX = 2;   // MCP 屈曲伸展
static const uint8_t SERVO_ID_PIP_FLEX = 3;   // PIP 屈曲伸展

// --- 串口波特率 ---
static const long DEBUG_BAUD  = 115200;   // USB 串口监视器
static const long SERVO_BAUD  = 1000000;  // 舵机总线初始探测波特率

// --- Mega 2560 Serial1 → FE-URT-2 TTL ---
// FE-URT-2 按板上标识同名连接: D19/RX1 → RX, D18/TX1 → TX

// --- 舵机位置范围 (STS/SMS 位置模式) ---
static const int    POS_MIN   = 0;
static const int    POS_MAX   = 4095;
static const float  DEG_RANGE = 360.0f;

// --- 力反馈调节参数 ---
static const float  MAX_STRENGTH        = 100.0f;
static const float  FREE_MODE_THRESHOLD = 0.02f;
static const float  DUTY_GATE_MAX_STR   = 3.0f;
static const uint16_t DUTY_WINDOW_MS    = 120;

// --- 运动参数默认值 ---
static const uint16_t DEFAULT_SPEED = 600;    // 0~4095
static const uint8_t  DEFAULT_ACC   = 15;     // 0~255

// --- 遥测 ---
static const uint16_t DEFAULT_TELEM_PERIOD_MS = 100;

// --- 舵机总线扫描参数 ---
static const long BAUD_CANDIDATES[] = { 1000000, 115200, 38400, 9600 };
static const uint8_t ID_SCAN_MIN = 0;
static const uint8_t ID_SCAN_MAX = 20;
static const uint8_t MIN_REQUIRED_SERVOS = 1;

// --- 串口输入缓冲 ---
static const uint8_t CMD_LINE_MAX = 64;   // 单条命令最大长度

// =====================================================================
// 枚举
// =====================================================================

enum JointIndex {
  JOINT_MCP_ABD  = 0,   // MCP 内收外展
  JOINT_MCP_FLEX = 1,   // MCP 屈曲伸展
  JOINT_PIP_FLEX = 2,   // PIP 屈伸伸展
  JOINT_COUNT    = 3
};

enum OperatingMode {
  MODE_FORCE    = 0,    // 力反馈模式 (虚拟弹簧)
  MODE_FREE     = 1,    // 标定模式 (无扭矩, 仅读角度)
  MODE_POSITION = 2     // 位置模式 (主动移动到目标角度)
};

// =====================================================================
// 每关节状态结构体
// =====================================================================

struct JointState {
  // --- 身份 ---
  uint8_t     servoId;          // 舵机 ID
  const char* name;             // 全名 "pip_flex" / "mcp_abd" / "mcp_flex"
  const char* shortName;        // 短名 "pip" / "abd" / "flex"
  bool        detected;         // 总线上探测到?

  // --- 力反馈参数 (force 模式) ---
  float       userStrength;     // 用户面力度 0.0~100.0
  int         anchorPosition;   // 弹簧锚点 (raw 0~4095)
  uint16_t    reactionSpeed;    // WritePosEx 速度
  uint8_t     reactionAcc;      // WritePosEx 加速度
  float       ditherAccum;      // 扭矩小数累加 (抖动)
  uint16_t    lastTorqueLimit;  // 上次写入的扭矩值 (缓存去重)
  bool        torqueEnabled;    // 当前扭矩使能状态

  // --- 位置模式目标 ---
  int         targetPosition;   // raw 0~4095

  // --- 角度追踪 ---
  float       angleDeg;         // 单圈角度 0~360
  float       totalDeg;         // 解缠绕累计角度
  float       prevDeg;          // 上一帧单圈角度 (delta 计算)
  bool        angleInited;      // 首次读数完成?

  // --- 回读缓存 ---
  int         rawPos;           // 最后一次 ReadPos 结果
  int         rawCurrent;       // 最后一次 ReadCurrent 结果 (mA)
  bool        lastReadOk;       // 上一次读取成功?
};

// =====================================================================
// 全局状态
// =====================================================================

// 关节数组 — 按照 JointIndex 顺序
static JointState joints[JOINT_COUNT] = {
  { SERVO_ID_MCP_ABD,  "mcp_abd",  "abd",  false, 0.0f, 2048, DEFAULT_SPEED, DEFAULT_ACC, 0.0f, 65535, false, 2048, 0.0f, 0.0f, 0.0f, false, 0, 0, false },
  { SERVO_ID_MCP_FLEX, "mcp_flex", "flex", false, 0.0f, 2048, DEFAULT_SPEED, DEFAULT_ACC, 0.0f, 65535, false, 2048, 0.0f, 0.0f, 0.0f, false, 0, 0, false },
  { SERVO_ID_PIP_FLEX, "pip_flex", "pip",  false, 0.0f, 2048, DEFAULT_SPEED, DEFAULT_ACC, 0.0f, 65535, false, 2048, 0.0f, 0.0f, 0.0f, false, 0, 0, false }
};

// 舵机总线
static SMS_STS sms_sts;
static bool    busReady       = false;
static long    activeServoBaud = 0;

// 全局模式
static OperatingMode globalMode = MODE_FORCE;

// 遥测
static bool     telemetryEnabled = true;
static uint16_t telemetryPeriodMs = DEFAULT_TELEM_PERIOD_MS;
static uint32_t lastTelemetryMs = 0;

// =====================================================================
// 工具函数 (从 hand_main.ino 移植)
// =====================================================================

const char* commErrToText(uint8_t e) {
  switch (e) {
    case ERR_NO_REPLY: return "NO_REPLY";
    case ERR_CRC_CMP:  return "CRC_MISMATCH";
    case ERR_SLAVE_ID: return "SLAVE_ID_MISMATCH";
    case ERR_BUFF_LEN: return "BUFFER_LENGTH_ERROR";
    default:           return "UNKNOWN";
  }
}

float posToDeg(int pos) {
  pos = constrain(pos, POS_MIN, POS_MAX);
  return (float)(pos - POS_MIN) * DEG_RANGE / (float)(POS_MAX - POS_MIN);
}

int degToPos(float deg) {
  deg = constrain(deg, 0.0f, DEG_RANGE);
  return (int)(deg * (float)(POS_MAX - POS_MIN) / DEG_RANGE + 0.5f);
}

float strengthToEffectiveTorque(float userStrength) {
  if (userStrength < 0.0f) userStrength = 0.0f;
  if (userStrength > MAX_STRENGTH) userStrength = MAX_STRENGTH;

  if (userStrength <= 1.0f) {
    return 0.30f * userStrength;
  }

  float x = (userStrength - 1.0f) / (MAX_STRENGTH - 1.0f);
  if (x < 0.0f) x = 0.0f;
  if (x > 1.0f) x = 1.0f;
  return 0.30f + (MAX_STRENGTH - 0.30f) * powf(x, 2.2f);
}

float lowStrengthDuty(float userStrength) {
  if (userStrength <= FREE_MODE_THRESHOLD) return 0.0f;
  if (userStrength >= DUTY_GATE_MAX_STR)  return 1.0f;

  float x = userStrength / DUTY_GATE_MAX_STR;
  if (x < 0.0f) x = 0.0f;
  if (x > 1.0f) x = 1.0f;
  return 0.08f + 0.92f * x * x;
}

bool shouldTorqueBeOn(float userStrength, uint32_t nowMs) {
  float duty = lowStrengthDuty(userStrength);
  if (duty >= 0.999f) return true;
  if (duty <= 0.001f) return false;

  uint16_t phaseMs = (uint16_t)(nowMs % DUTY_WINDOW_MS);
  float phase = (float)phaseMs / (float)DUTY_WINDOW_MS;
  return phase < duty;
}

void updateUnwrappedAngle(float currentDeg, float wrapDeg,
                          float& prevDeg, float& totalDeg, bool& inited) {
  if (!inited) {
    prevDeg  = currentDeg;
    totalDeg = 0.0f;
    inited   = true;
    return;
  }

  float delta    = currentDeg - prevDeg;
  float halfWrap = wrapDeg * 0.5f;

  if (delta > halfWrap) {
    delta -= wrapDeg;
  } else if (delta < -halfWrap) {
    delta += wrapDeg;
  }

  totalDeg += delta;
  prevDeg   = currentDeg;
}

// =====================================================================
// 每关节操作
// =====================================================================

// 写入扭矩限制寄存器 (带缓存去重 + 小数抖动)
void applyReactionParameters(int idx) {
  JointState& j = joints[idx];
  float strength = strengthToEffectiveTorque(j.userStrength);

  uint16_t torqueLimit = (uint16_t)strength;
  float frac = strength - (float)torqueLimit;
  j.ditherAccum += frac;
  if (j.ditherAccum >= 1.0f && torqueLimit < (uint16_t)MAX_STRENGTH) {
    torqueLimit += 1;
    j.ditherAccum -= 1.0f;
  }

  if (torqueLimit != j.lastTorqueLimit) {
    sms_sts.writeWord(j.servoId, SMS_STS_TORQUE_LIMIT_L, torqueLimit);
    j.lastTorqueLimit = torqueLimit;
  }
}

// 设置单关节扭矩使能 (带缓存)
void setTorqueEnabled(int idx, bool enable) {
  JointState& j = joints[idx];
  if (enable == j.torqueEnabled) return;

  sms_sts.EnableTorque(j.servoId, enable ? 1 : 0);
  j.torqueEnabled = enable;
}

// 读取单关节位置并更新解缠绕角度
void readJointPosition(int idx) {
  JointState& j = joints[idx];
  int pos = sms_sts.ReadPos(j.servoId);

  if (!sms_sts.getLastError() && pos >= POS_MIN && pos <= POS_MAX) {
    j.rawPos     = pos;
    j.angleDeg   = posToDeg(pos);
    j.lastReadOk = true;
    updateUnwrappedAngle(j.angleDeg, DEG_RANGE,
                         j.prevDeg, j.totalDeg, j.angleInited);
  } else {
    j.lastReadOk = false;
  }
}

// 读取单关节电流
void readJointCurrent(int idx) {
  JointState& j = joints[idx];
  int cur = sms_sts.ReadCurrent(j.servoId);
  if (!sms_sts.getLastError() && cur >= 0) {
    j.rawCurrent = cur;
  }
}

// 重置单关节累计角度
void resetJointAngle(int idx) {
  JointState& j = joints[idx];
  j.totalDeg = 0.0f;
  j.prevDeg  = j.angleDeg;
  j.angleInited = true;
}

// 设置单关节锚点为当前角度
void setAnchorToCurrent(int idx) {
  JointState& j = joints[idx];
  j.anchorPosition = j.rawPos;
}

// 设置单关节锚点为指定角度
void setAnchorToDeg(int idx, float deg) {
  JointState& j = joints[idx];
  deg = constrain(deg, 0.0f, DEG_RANGE);
  j.anchorPosition = degToPos(deg);
}

// =====================================================================
// 多舵机探测
// =====================================================================

bool discoverAllServos() {
  uint8_t foundCount = 0;
  long selectedBaud = 0;

  // 重置所有关节的检测标志
  for (int i = 0; i < JOINT_COUNT; ++i) {
    joints[i].detected = false;
  }

  // 遍历波特率候选
  for (uint8_t b = 0; b < sizeof(BAUD_CANDIDATES) / sizeof(BAUD_CANDIDATES[0]); ++b) {
    long baud = BAUD_CANDIDATES[b];
    Serial1.end();
    delay(30);
    Serial1.begin(baud);
    delay(60);

    foundCount = 0;

    // 扫描 ID 范围
    for (uint8_t id = ID_SCAN_MIN; id <= ID_SCAN_MAX; ++id) {
      int pingRet = sms_sts.Ping(id);
      if (pingRet >= 0 && !sms_sts.getLastError()) {
        // 检查是否是配置的关节 ID
        for (int i = 0; i < JOINT_COUNT; ++i) {
          if (joints[i].servoId == id) {
            joints[i].detected = true;
            ++foundCount;
            break;
          }
        }
      }
    }

    if (foundCount >= MIN_REQUIRED_SERVOS) {
      selectedBaud = baud;
      break;
    }
  }

  if (foundCount < MIN_REQUIRED_SERVOS) {
    uint8_t e = sms_sts.getLastError();
    Serial.print("ERR bus scan failed: found=");
    Serial.print(foundCount);
    Serial.print(" min=");
    Serial.print(MIN_REQUIRED_SERVOS);
    Serial.print(" lastErr=");
    Serial.print((int)e);
    Serial.print(" (");
    Serial.print(commErrToText(e));
    Serial.println(")");
    return false;
  }

  activeServoBaud = selectedBaud;

  // 配置已检测到的舵机
  for (int i = 0; i < JOINT_COUNT; ++i) {
    if (!joints[i].detected) continue;

    JointState& j = joints[i];
    setTorqueEnabled(i, true);
    sms_sts.ServoMode(j.servoId);

    // 读取初始位置作为默认锚点
    int pos = sms_sts.ReadPos(j.servoId);
    if (!sms_sts.getLastError() && pos >= POS_MIN && pos <= POS_MAX) {
      j.rawPos        = pos;
      j.anchorPosition = pos;
      j.angleDeg      = posToDeg(pos);
      j.prevDeg       = j.angleDeg;
      j.totalDeg      = 0.0f;
      j.angleInited   = true;
    }
  }

  // 打印探测结果
  Serial.print("OK bus ready: baud=");
  Serial.print(activeServoBaud);
  Serial.print(" found=");
  Serial.println(foundCount);
  for (int i = 0; i < JOINT_COUNT; ++i) {
    Serial.print("  ID ");
    Serial.print(joints[i].servoId);
    Serial.print(" (");
    Serial.print(joints[i].name);
    Serial.print("): ");
    Serial.println(joints[i].detected ? "OK" : "MISSING");
  }

  return true;
}

// =====================================================================
// 串口协议 — 行缓冲 + 分词解析
// =====================================================================

// 解析关节名称 → JointIndex, 失败返回 -1
int parseJointName(const char* s) {
  if (!s || !*s) return -1;

  // 数字索引
  if (s[0] >= '0' && s[0] <= '9' && !s[1]) {
    int idx = s[0] - '0';
    return (idx >= 0 && idx < JOINT_COUNT) ? idx : -1;
  }

  // 通配符
  if (strcmp(s, "*") == 0 || strcmp(s, "all") == 0) {
    return -2;   // -2 = 全局
  }

  // 全名 / 短名匹配
  for (int i = 0; i < JOINT_COUNT; ++i) {
    if (strcasecmp(s, joints[i].name) == 0)      return i;
    if (strcasecmp(s, joints[i].shortName) == 0)  return i;
  }

  // 额外别名
  if (strcasecmp(s, "pip_flex") == 0 || strcasecmp(s, "pip_f") == 0) return JOINT_PIP_FLEX;
  if (strcasecmp(s, "mcp_abd") == 0  || strcasecmp(s, "mcp_a") == 0) return JOINT_MCP_ABD;
  if (strcasecmp(s, "mcp_flex") == 0 || strcasecmp(s, "mcp_f") == 0) return JOINT_MCP_FLEX;

  return -1;
}

// 解析模式名称 → OperatingMode, 失败返回 -1
int parseModeName(const char* s) {
  if (!s) return -1;
  if (strcasecmp(s, "force")    == 0) return MODE_FORCE;
  if (strcasecmp(s, "free")     == 0) return MODE_FREE;
  if (strcasecmp(s, "position") == 0 || strcasecmp(s, "pos") == 0) return MODE_POSITION;
  if (s[0] >= '0' && s[0] <= '2' && !s[1]) return s[0] - '0';
  return -1;
}

// 跳过空白字符
const char* skipWS(const char* p) {
  while (*p == ' ' || *p == '\t') ++p;
  return p;
}

// 取下一个空白分隔的 token (返回静态缓冲指针, 无更多 token 时返回 NULL)
const char* nextToken(const char*& p) {
  p = skipWS(p);
  if (!*p) return NULL;

  static char buf[16];
  uint8_t i = 0;
  while (*p && *p != ' ' && *p != '\t' && *p != '\r' && *p != '\n' && i < sizeof(buf) - 1) {
    buf[i++] = *p++;
  }
  buf[i] = '\0';
  return buf;
}

// 打印帮助
void printHelp() {
  Serial.println(F("=== finger_main commands ==="));
  Serial.println(F("  m <force|free|position>    global mode"));
  Serial.println(F("  s <joint> <0..100>         set strength"));
  Serial.println(F("  a <joint>                  set anchor = current"));
  Serial.println(F("  a <joint> <deg>            set anchor = angle"));
  Serial.println(F("  p <joint> <deg>            move to angle (pos mode)"));
  Serial.println(F("  z [joint]                  reset cumulative angle"));
  Serial.println(F("  t <0|1>                    telemetry off/on"));
  Serial.println(F("  T <ms>                     telemetry period"));
  Serial.println(F("  h                          this help"));
  Serial.println(F("  ?                          status snapshot"));
  Serial.println(F("  !                          re-scan servo bus"));
  Serial.println(F("joints: 0/abd/mcp_abd  1/flex/mcp_flex  2/pip/pip_flex"));
  Serial.println(F("         * or all = all joints"));
}

// 打印单关节状态
void printJointStatus(int idx) {
  JointState& j = joints[idx];
  if (!j.detected) {
    Serial.print(j.name);
    Serial.print(F(": MISSING"));
    return;
  }

  // 短格式 key=value
  Serial.print(j.name);
  Serial.print(F(" p="));
  Serial.print(j.rawPos);
  Serial.print(F(" d="));
  Serial.print(j.angleDeg, 2);
  Serial.print(F(" td="));
  Serial.print(j.totalDeg, 2);
  Serial.print(F(" s="));
  Serial.print(j.userStrength, 2);
  Serial.print(F(" tq="));
  Serial.print(j.torqueEnabled ? 1 : 0);
  Serial.print(F(" cur="));
  Serial.print(j.rawCurrent);
}

// 打印遥测行
void printTelemetry() {
  Serial.print(F("T "));
  Serial.print(millis());

  for (int i = 0; i < JOINT_COUNT; ++i) {
    Serial.print(' ');
    printJointStatus(i);
  }
  Serial.println();
}

// 打印即时状态快照
void printStatus() {
  Serial.print(F("OK mode="));
  switch (globalMode) {
    case MODE_FORCE:    Serial.print(F("force"));    break;
    case MODE_FREE:     Serial.print(F("free"));     break;
    case MODE_POSITION: Serial.print(F("position")); break;
  }
  Serial.print(F(" telemetry="));
  Serial.print(telemetryEnabled ? 1 : 0);
  Serial.print(F(" period="));
  Serial.print(telemetryPeriodMs);
  Serial.print(F(" busBaud="));
  Serial.print(activeServoBaud);
  Serial.println();

  for (int i = 0; i < JOINT_COUNT; ++i) {
    Serial.print(F("  ["));
    Serial.print(i);
    Serial.print(F("] "));
    printJointStatus(i);
    Serial.println();
  }
}

// 处理一行命令
void processLine(const char* line) {
  const char* p = line;
  const char* cmd = nextToken(p);
  if (!cmd) return;

  char c = cmd[0];
  // 大小写不敏感
  if (c >= 'A' && c <= 'Z') c += ('a' - 'A');

  // ---- 帮助 ----
  if (c == 'h' || c == '?') {
    if (c == 'h') printHelp();
    else          printStatus();
    return;
  }

  // ---- 重新扫描总线 ----
  if (c == '!') {
    Serial.println(F("OK re-scanning bus..."));
    discoverAllServos();
    return;
  }

  // ---- 遥测周期 T <ms> (大写 T — 转小写前检测原始字符) ----
  if (cmd[0] == 'T') {
    const char* val = nextToken(p);
    if (!val) { Serial.println(F("ERR T: need ms")); return; }
    int ms = atoi(val);
    if (ms < 10 || ms > 10000) { Serial.println(F("ERR T: range 10~10000ms")); return; }
    telemetryPeriodMs = (uint16_t)ms;
    Serial.print(F("OK telemetryPeriod="));
    Serial.println(telemetryPeriodMs);
    return;
  }

  // ---- 遥测开关 t <0|1> (小写 t) ----
  if (c == 't') {
    const char* val = nextToken(p);
    if (!val) { Serial.println(F("ERR t: need 0 or 1")); return; }
    telemetryEnabled = (atoi(val) != 0);
    Serial.print(F("OK telemetry="));
    Serial.println(telemetryEnabled ? 1 : 0);
    return;
  }
  // ---- 以下命令都需要一个关节参数 (除了 m 可以无关节) ----
  const char* jointStr = nextToken(p);

  // ---- 全局模式 m <mode> ----
  if (c == 'm') {
    if (!jointStr) { Serial.println(F("ERR m: need mode (force/free/position)")); return; }

    // 如果 jointStr 正好也是模式名 → 全局模式设置
    int mode = parseModeName(jointStr);
    if (mode >= 0) {
      globalMode = (OperatingMode)mode;
      Serial.print(F("OK global mode = "));
      Serial.println(jointStr);
      return;
    }
    // 否则可能是 "m <joint> <mode>" 的格式 (预留每关节模式)
    const char* modeStr = nextToken(p);
    if (!modeStr) { Serial.println(F("ERR m: need mode")); return; }
    int jIdx = parseJointName(jointStr);
    if (jIdx < 0) { Serial.print(F("ERR unknown joint: ")); Serial.println(jointStr); return; }
    mode = parseModeName(modeStr);
    if (mode < 0) { Serial.print(F("ERR unknown mode: ")); Serial.println(modeStr); return; }
    // v1: 暂不支持每关节独立模式，统一使用全局模式
    globalMode = (OperatingMode)mode;
    Serial.print(F("OK global mode = "));
    Serial.println(modeStr);
    return;
  }

  // ---- 以下命令都需要关节参数 ----
  if (!jointStr) { Serial.print(F("ERR ")); Serial.print(cmd); Serial.println(F(": need joint")); return; }

  int jIdx = parseJointName(jointStr);
  bool isGlobal = (jIdx == -2);

  // ---- 设定强度 s <joint> <0..100> ----
  if (c == 's') {
    const char* valStr = nextToken(p);
    if (!valStr) { Serial.println(F("ERR s: need strength 0..100")); return; }
    float strength = atof(valStr);
    if (strength < 0.0f || strength > MAX_STRENGTH) {
      Serial.print(F("ERR s: strength range 0~")); Serial.println(MAX_STRENGTH, 0);
      return;
    }

    if (isGlobal) {
      for (int i = 0; i < JOINT_COUNT; ++i) {
        if (joints[i].detected) joints[i].userStrength = strength;
      }
      Serial.print(F("OK s all = "));
      Serial.println(strength, 2);
    } else if (jIdx >= 0) {
      if (!joints[jIdx].detected) { Serial.println(F("ERR joint not detected")); return; }
      joints[jIdx].userStrength = strength;
      Serial.print(F("OK s "));
      Serial.print(joints[jIdx].name);
      Serial.print(F(" = "));
      Serial.println(strength, 2);
    } else {
      Serial.print(F("ERR unknown joint: ")); Serial.println(jointStr);
    }
    return;
  }

  // ---- 设定锚点 a <joint> [deg] ----
  if (c == 'a') {
    const char* valStr = nextToken(p);
    if (isGlobal) {
      // 全局锚点: 全部设为当前位置
      for (int i = 0; i < JOINT_COUNT; ++i) {
        if (joints[i].detected) setAnchorToCurrent(i);
      }
      Serial.println(F("OK a all = current"));
    } else if (jIdx >= 0) {
      if (!joints[jIdx].detected) { Serial.println(F("ERR joint not detected")); return; }
      if (valStr) {
        float deg = atof(valStr);
        setAnchorToDeg(jIdx, deg);
        Serial.print(F("OK a "));
        Serial.print(joints[jIdx].name);
        Serial.print(F(" = "));
        Serial.print(deg, 2);
        Serial.print(F(" deg (raw="));
        Serial.print(joints[jIdx].anchorPosition);
        Serial.println(')');
      } else {
        setAnchorToCurrent(jIdx);
        Serial.print(F("OK a "));
        Serial.print(joints[jIdx].name);
        Serial.print(F(" = current (raw="));
        Serial.print(joints[jIdx].anchorPosition);
        Serial.println(')');
      }
    } else {
      Serial.print(F("ERR unknown joint: ")); Serial.println(jointStr);
    }
    return;
  }

  // ---- 位置目标 p <joint> <deg> ----
  if (c == 'p') {
    const char* valStr = nextToken(p);
    if (!valStr) { Serial.println(F("ERR p: need target angle deg")); return; }
    float deg = atof(valStr);
    int target = degToPos(deg);

    if (isGlobal) {
      for (int i = 0; i < JOINT_COUNT; ++i) {
        if (joints[i].detected) joints[i].targetPosition = target;
      }
      Serial.print(F("OK p all = "));
      Serial.print(deg, 2);
      Serial.print(F(" deg (raw="));
      Serial.print(target);
      Serial.println(')');
    } else if (jIdx >= 0) {
      if (!joints[jIdx].detected) { Serial.println(F("ERR joint not detected")); return; }
      joints[jIdx].targetPosition = target;
      Serial.print(F("OK p "));
      Serial.print(joints[jIdx].name);
      Serial.print(F(" = "));
      Serial.print(deg, 2);
      Serial.print(F(" deg (raw="));
      Serial.print(target);
      Serial.println(')');
    } else {
      Serial.print(F("ERR unknown joint: ")); Serial.println(jointStr);
    }
    return;
  }

  // ---- 重置累计角度 z [joint] ----
  if (c == 'z') {
    if (isGlobal || !jointStr) {
      for (int i = 0; i < JOINT_COUNT; ++i) {
        if (joints[i].detected) resetJointAngle(i);
      }
      Serial.println(F("OK z all = 0"));
    } else if (jIdx >= 0) {
      if (!joints[jIdx].detected) { Serial.println(F("ERR joint not detected")); return; }
      resetJointAngle(jIdx);
      Serial.print(F("OK z "));
      Serial.print(joints[jIdx].name);
      Serial.println(F(" = 0"));
    } else {
      Serial.print(F("ERR unknown joint: ")); Serial.println(jointStr);
    }
    return;
  }

  // ---- 未知命令 ----
  Serial.print(F("ERR unknown cmd: "));
  Serial.println(cmd);
}

// 串口行缓冲 + 分发
void handleSerialCommand() {
  static char line[CMD_LINE_MAX];
  static uint8_t idx = 0;

  while (Serial.available()) {
    char c = (char)Serial.read();

    if (c == '\n' || c == '\r') {
      if (idx > 0) {
        line[idx] = '\0';
        processLine(line);
        idx = 0;
      }
    } else if (idx < CMD_LINE_MAX - 1) {
      line[idx++] = c;
    }
    // 超过缓冲区: 丢弃 (等待换行重置)
  }
}

// =====================================================================
// Arduino 主函数
// =====================================================================

void setup() {
  Serial.begin(DEBUG_BAUD);
  Serial1.begin(SERVO_BAUD);

  sms_sts.pSerial   = &Serial1;
  sms_sts.IOTimeOut = 50;
  delay(300);

  Serial.println(F("=== Mglove finger_main v1 ==="));
  Serial.println(F("Index finger: 3 DOF (MCP abd + MCP flex + PIP flex)"));

  if (!discoverAllServos()) {
    Serial.println(F("WARN bus not ready — check wiring/power. Send ! to retry."));
    // 不 return — 允许后续 ! 命令重新扫描
  } else {
    busReady = true;
  }

  // 初始状态: force 模式, 低强度
  globalMode = MODE_FORCE;
  for (int i = 0; i < JOINT_COUNT; ++i) {
    joints[i].userStrength = 0.0f;
  }
  telemetryEnabled = true;
  telemetryPeriodMs = DEFAULT_TELEM_PERIOD_MS;

  printHelp();
}

void loop() {
  // 1. 处理串口命令 (非阻塞, 排空缓冲)
  handleSerialCommand();

  // 如果总线未就绪, 跳过控制循环但仍可接收命令
  if (!busReady) {
    delay(100);
    return;
  }

  uint32_t now = millis();

  // 2. READ phase — 所有已检测舵机先读取位置
  for (int i = 0; i < JOINT_COUNT; ++i) {
    if (!joints[i].detected) continue;
    readJointPosition(i);
    // 电流读取开销较大, 每 5 个循环只读一次
    if ((now / 50) % 5 == 0) {
      readJointCurrent(i);
    }
  }

  // 3. WRITE phase — 按全局模式控制
  for (int i = 0; i < JOINT_COUNT; ++i) {
    if (!joints[i].detected) continue;
    JointState& j = joints[i];

    switch (globalMode) {

      case MODE_FREE:
        // 标定模式: 关扭矩, 不写位置, 仅读取角度
        setTorqueEnabled(i, false);
        break;

      case MODE_FORCE:
        // 力反馈模式: 虚拟弹簧
        if (j.userStrength <= FREE_MODE_THRESHOLD) {
          setTorqueEnabled(i, false);
        } else {
          bool tq = shouldTorqueBeOn(j.userStrength, now);
          setTorqueEnabled(i, tq);
          if (tq) {
            applyReactionParameters(i);
            sms_sts.WritePosEx(j.servoId, j.anchorPosition,
                               j.reactionSpeed, j.reactionAcc);
          }
        }
        break;

      case MODE_POSITION:
        // 位置模式: 全扭矩移动到目标
        setTorqueEnabled(i, true);
        sms_sts.WritePosEx(j.servoId, j.targetPosition,
                           j.reactionSpeed, j.reactionAcc);
        break;
    }
  }

  // 4. 周期遥测
  if (telemetryEnabled) {
    uint32_t elapsed = now - lastTelemetryMs;
    if (elapsed >= telemetryPeriodMs) {
      printTelemetry();
      lastTelemetryMs = now;
    }
  }

  // 5. 循环节拍 (~60-100 Hz)
  delay(10);
}
