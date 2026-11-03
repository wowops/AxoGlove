/*
 * human_rom_test.ino — Mglove 人体 ROM 按自由度隔离采集固件
 *
 * 硬件:
 *   Arduino Mega 2560 + FE-URT-2 + 3×STS/SMS 舵机
 *   AS5600: SDA=D20, SCL=D21, VDD=5V, GND=GND
 *   FE-URT-2: Mega D19/RX1 -> RX, D18/TX1 -> TX（同名连接）
 *
 * 安全约束:
 *   - 上电后关闭 ID 1~3 的扭矩。
 *   - MCP/PIP 屈伸测试时，ID 1 和 ID 2 均保持断扭矩，只让 ID 3
 *     以受限扭矩保持 MCP 侧摆位置，避免另一屈伸自由度限制主动 ROM。
 *   - MCP 侧摆测试时，ID 3 保持断扭矩，ID 1 和 ID 2 保持当前位置。
 *   - 隔离模式必须由上位机持续发送看门狗心跳；超时自动关闭全部扭矩。
 *   - 不写 EEPROM，不提供任意位置或运动命令。
 *   - z 只设置 RAM 中的软件零点，不写 AS5600 ZPOS。
 *
 * 遥测（默认 50 Hz）:
 *   R ms=<time> seq=<n> side_p=<raw> mcp_p=<raw> pip_p=<raw>
 *     as_raw=<raw> side_deg=<deg> hold=<0|1> free_id=<0|1..3>
 *     hold_mask=<0..7>
 *   free_id 保留“当前被测电机 ID”的兼容语义；实际保持集合以 hold_mask
 *   为准，bit0/bit1/bit2 分别对应 ID 1/2/3。
 */

#include "SCServo.h"
#include <Wire.h>

// =====================================================================
// 硬件配置
// =====================================================================

static const uint8_t SERVO_ID_PIP  = 1;  // PIP 屈伸电机
static const uint8_t SERVO_ID_MCP  = 2;  // MCP 屈伸电机
static const uint8_t SERVO_ID_SIDE = 3;  // MCP 侧摆电机
static const uint8_t SERVO_IDS[] = {
  SERVO_ID_PIP, SERVO_ID_MCP, SERVO_ID_SIDE
};
static const uint8_t SERVO_COUNT = sizeof(SERVO_IDS) / sizeof(SERVO_IDS[0]);
static const uint8_t SERVO_INDEX_PIP  = 0;
static const uint8_t SERVO_INDEX_MCP  = 1;
static const uint8_t SERVO_INDEX_SIDE = 2;

static const long DEBUG_BAUD = 115200;
static const long SERVO_BAUD = 1000000;
static const uint16_t DEFAULT_SAMPLE_PERIOD_MS = 20;  // 50 Hz
static const uint16_t TORQUE_SAFETY_REFRESH_MS = 500;
static const uint16_t HOLD_WATCHDOG_TIMEOUT_MS = 1500;
static const uint16_t HOLD_SPEED = 200;
static const uint8_t HOLD_ACC = 10;
static const uint16_t MIN_HOLD_TORQUE_LIMIT = 1;
static const uint16_t MAX_HOLD_TORQUE_LIMIT = 1000;

// AS5600 固定 I2C 地址和寄存器
static const uint8_t AS5600_ADDR = 0x36;
static const uint8_t REG_STATUS  = 0x0B;
static const uint8_t REG_RAW_HI  = 0x0C;
static const uint8_t REG_AGC     = 0x1A;
static const uint8_t REG_MAG_HI  = 0x1B;

// 若实物正方向与论文定义相反，将 +1 改成 -1。
static const int8_t SIDE_SIGN = +1;

// =====================================================================
// 状态
// =====================================================================

static SMS_STS smsSts;
static bool servoDetected[SERVO_COUNT] = {false, false, false};
static int servoPosition[SERVO_COUNT] = {-1, -1, -1};

static uint16_t samplePeriodMs = DEFAULT_SAMPLE_PERIOD_MS;
static uint32_t lastSampleMs = 0;
static uint32_t lastTorqueSafetyMs = 0;
static uint32_t sequenceNumber = 0;

static bool isolationActive = false;
static uint8_t freeServoId = 0;
static uint8_t heldServoMask = 0;
static uint16_t holdTorqueLimit = 0;
static uint32_t lastHoldKeepaliveMs = 0;

static uint16_t asRaw = 0xFFFF;
static uint8_t asStatus = 0xFF;
static uint8_t asAgc = 0xFF;
static uint16_t asMagnitude = 0xFFFF;
static bool asOnline = false;
static bool sideZeroValid = false;
static float sideZeroDeg = 0.0f;
static float sideDeg = 0.0f;

// =====================================================================
// AS5600 只读访问
// =====================================================================

uint16_t readAs5600Reg12(uint8_t regHi) {
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(regHi);
  if (Wire.endTransmission() != 0) return 0xFFFF;

  Wire.requestFrom(AS5600_ADDR, (uint8_t)2);
  if (Wire.available() < 2) return 0xFFFF;
  uint8_t hi = Wire.read();
  uint8_t lo = Wire.read();
  return (((uint16_t)hi << 8) | lo) & 0x0FFF;
}

uint8_t readAs5600Reg8(uint8_t reg) {
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission() != 0) return 0xFF;

  Wire.requestFrom(AS5600_ADDR, (uint8_t)1);
  if (Wire.available() < 1) return 0xFF;
  return Wire.read();
}

float rawToDeg(uint16_t raw) {
  return (float)raw * 360.0f / 4096.0f;
}

float wrapSignedDeg(float deg) {
  while (deg >= 180.0f) deg -= 360.0f;
  while (deg < -180.0f) deg += 360.0f;
  return deg;
}

void updateAs5600() {
  asRaw = readAs5600Reg12(REG_RAW_HI);
  asStatus = readAs5600Reg8(REG_STATUS);
  asAgc = readAs5600Reg8(REG_AGC);
  asMagnitude = readAs5600Reg12(REG_MAG_HI);
  asOnline = (asRaw != 0xFFFF && asStatus != 0xFF);

  if (!asOnline) return;
  float currentDeg = rawToDeg(asRaw);
  if (!sideZeroValid) {
    sideZeroDeg = currentDeg;
    sideZeroValid = true;
  }
  sideDeg = (float)SIDE_SIGN * wrapSignedDeg(currentDeg - sideZeroDeg);
}

void zeroSideInRam() {
  updateAs5600();
  if (!asOnline) {
    Serial.println(F("ERR z: AS5600 offline"));
    return;
  }
  sideZeroDeg = rawToDeg(asRaw);
  sideZeroValid = true;
  sideDeg = 0.0f;
  Serial.print(F("OK zero side raw="));
  Serial.println(asRaw);
}

// =====================================================================
// 舵机位置采集、按自由度隔离和安全断扭矩
// =====================================================================

void disableAllTorque() {
  for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
    if (servoDetected[i]) {
      smsSts.EnableTorque(SERVO_IDS[i], 0);
    }
  }
  isolationActive = false;
  freeServoId = 0;
  heldServoMask = 0;
  holdTorqueLimit = 0;
  lastTorqueSafetyMs = millis();
}

void discoverConfiguredServos() {
  Serial.println(F("INFO checking servo IDs 1..3 at 1000000 baud"));
  uint8_t found = 0;
  for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
    int ret = smsSts.Ping(SERVO_IDS[i]);
    servoDetected[i] = (ret >= 0 && !smsSts.getLastError());
    if (servoDetected[i]) {
      ++found;
      // 扫描阶段只允许关闭扭矩；隔离保持必须由后续 l 命令显式进入。
      smsSts.EnableTorque(SERVO_IDS[i], 0);
    }
    Serial.print(F("INFO servo id="));
    Serial.print(SERVO_IDS[i]);
    Serial.print(F(" detected="));
    Serial.println(servoDetected[i] ? 1 : 0);
  }
  Serial.print(F("INFO servos_found="));
  Serial.println(found);
  if (found != SERVO_COUNT) {
    Serial.println(F("WARN not all servos detected; do not start a participant trial"));
  }
}

void updateServoPositions() {
  for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
    if (!servoDetected[i]) {
      servoPosition[i] = -1;
      continue;
    }
    int pos = smsSts.ReadPos(SERVO_IDS[i]);
    if (!smsSts.getLastError() && pos >= 0 && pos <= 4095) {
      servoPosition[i] = pos;
    } else {
      servoPosition[i] = -1;
    }
  }
}

uint8_t servoIdForDof(const char* dof) {
  if (strcmp(dof, "pip") == 0) return SERVO_ID_PIP;
  if (strcmp(dof, "mcp") == 0) return SERVO_ID_MCP;
  if (strcmp(dof, "side") == 0) return SERVO_ID_SIDE;
  return 0;
}

uint8_t servoMask(uint8_t servoId) {
  return (servoId >= 1 && servoId <= 3) ? (uint8_t)(1U << (servoId - 1)) : 0;
}

uint8_t heldMaskForDof(const char* dof) {
  // 两个屈伸自由度需要共同释放，才能让被测关节达到主动位置极限。
  if (strcmp(dof, "pip") == 0 || strcmp(dof, "mcp") == 0) {
    return servoMask(SERVO_ID_SIDE);
  }
  if (strcmp(dof, "side") == 0) {
    return servoMask(SERVO_ID_PIP) | servoMask(SERVO_ID_MCP);
  }
  return 0;
}

bool servoIsHeld(uint8_t servoId, uint8_t mask) {
  return (mask & servoMask(servoId)) != 0;
}

bool startIsolatedHold(
    uint8_t requestedFreeId, uint8_t requestedHeldMask, uint16_t torqueLimit) {
  // 任何配置失败都回到三个舵机全部断扭矩的安全状态。
  disableAllTorque();
  updateServoPositions();

  if (requestedFreeId == 0 || requestedHeldMask == 0 ||
      (requestedHeldMask & servoMask(requestedFreeId)) != 0 ||
      (requestedHeldMask & 0xF8) != 0 ||
      torqueLimit < MIN_HOLD_TORQUE_LIMIT ||
      torqueLimit > MAX_HOLD_TORQUE_LIMIT) {
    return false;
  }
  for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
    if (!servoDetected[i] || servoPosition[i] < 0 || servoPosition[i] > 4095) {
      disableAllTorque();
      return false;
    }
  }

  // 先在断扭矩状态下把保持目标写成对应舵机的实测当前位置，再开启扭矩，
  // 避免重新启用扭矩时追逐舵机内残留的旧目标位置。
  for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
    if (!servoIsHeld(SERVO_IDS[i], requestedHeldMask)) continue;
    smsSts.writeWord(SERVO_IDS[i], SMS_STS_TORQUE_LIMIT_L, torqueLimit);
    if (smsSts.getLastError()) {
      disableAllTorque();
      return false;
    }
    smsSts.WritePosEx(SERVO_IDS[i], servoPosition[i], HOLD_SPEED, HOLD_ACC);
    if (smsSts.getLastError()) {
      disableAllTorque();
      return false;
    }
  }
  for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
    bool shouldHold = servoIsHeld(SERVO_IDS[i], requestedHeldMask);
    smsSts.EnableTorque(SERVO_IDS[i], shouldHold ? 1 : 0);
    if (smsSts.getLastError()) {
      disableAllTorque();
      return false;
    }
  }

  isolationActive = true;
  freeServoId = requestedFreeId;
  heldServoMask = requestedHeldMask;
  holdTorqueLimit = torqueLimit;
  lastHoldKeepaliveMs = millis();
  lastTorqueSafetyMs = millis();
  return true;
}

void maintainTorqueSafety(uint32_t nowMs) {
  if (isolationActive) {
    if (nowMs - lastHoldKeepaliveMs > HOLD_WATCHDOG_TIMEOUT_MS) {
      disableAllTorque();
      Serial.println(F("WARN hold watchdog timeout; all torque disabled"));
      return;
    }
    if (nowMs - lastTorqueSafetyMs >= TORQUE_SAFETY_REFRESH_MS) {
      // 周期性确认所有非保持电机均断扭矩；不重复写保持目标。
      for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
        if (servoIsHeld(SERVO_IDS[i], heldServoMask)) continue;
        smsSts.EnableTorque(SERVO_IDS[i], 0);
        if (smsSts.getLastError()) {
          disableAllTorque();
          Serial.println(F("WARN free-servo torque-off refresh failed; all torque disabled"));
          return;
        }
      }
      lastTorqueSafetyMs = nowMs;
    }
    return;
  }

  if (nowMs - lastTorqueSafetyMs >= TORQUE_SAFETY_REFRESH_MS) {
    disableAllTorque();
  }
}

// =====================================================================
// 串口命令与遥测
// =====================================================================

void printHelp() {
  Serial.println(F("=== human_rom_test commands ==="));
  Serial.println(F("  z        software-zero AS5600 side angle (RAM only)"));
  Serial.println(F("  l <dof> <limit>  flexion: free IDs 1/2, hold ID 3"));
  Serial.println(F("                   side: free ID 3, hold IDs 1/2"));
  Serial.println(F("                   dof=pip|mcp|side, limit=1..1000"));
  Serial.println(F("  k        hold watchdog keepalive"));
  Serial.println(F("  x        disable torque on servo IDs 1..3"));
  Serial.println(F("  T <ms>   sample period 20..1000 ms"));
  Serial.println(F("  ?        status snapshot"));
  Serial.println(F("  h        help"));
  Serial.println(F("No arbitrary movement command is implemented."));
}

void printStatus() {
  Serial.print(F("OK period_ms="));
  Serial.print(samplePeriodMs);
  Serial.print(F(" side_sign="));
  Serial.print(SIDE_SIGN);
  Serial.print(F(" as_online="));
  Serial.print(asOnline ? 1 : 0);
  Serial.print(F(" as_status="));
  Serial.print(asStatus);
  Serial.print(F(" agc="));
  Serial.print(asAgc);
  Serial.print(F(" mag="));
  Serial.print(asMagnitude);
  Serial.print(F(" hold="));
  Serial.print(isolationActive ? 1 : 0);
  Serial.print(F(" free_id="));
  Serial.print(isolationActive ? freeServoId : 0);
  Serial.print(F(" hold_mask="));
  Serial.print(isolationActive ? heldServoMask : 0);
  Serial.print(F(" hold_limit="));
  Serial.println(isolationActive ? holdTorqueLimit : 0);

  for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
    Serial.print(F("  servo id="));
    Serial.print(SERVO_IDS[i]);
    Serial.print(F(" detected="));
    Serial.print(servoDetected[i] ? 1 : 0);
    Serial.print(F(" pos="));
    Serial.println(servoPosition[i]);
  }
}

void processCommand(char* line) {
  while (*line == ' ' || *line == '\t') ++line;
  if (!*line) return;

  if (line[0] == 'z' || line[0] == 'Z') {
    zeroSideInRam();
  } else if (line[0] == 'l' || line[0] == 'L') {
    char dof[8] = {0};
    int limit = 0;
    if (sscanf(line + 1, "%7s %d", dof, &limit) != 2) {
      Serial.println(F("ERR l: use l <pip|mcp|side> <limit 1..1000>"));
      return;
    }
    if (limit < MIN_HOLD_TORQUE_LIMIT || limit > MAX_HOLD_TORQUE_LIMIT) {
      Serial.println(F("ERR l: hold limit range 1..1000"));
      return;
    }
    uint8_t requestedFreeId = servoIdForDof(dof);
    uint8_t requestedHeldMask = heldMaskForDof(dof);
    if (!startIsolatedHold(requestedFreeId, requestedHeldMask, (uint16_t)limit)) {
      Serial.println(F("ERR l: isolation failed; all torque disabled"));
      return;
    }
    Serial.print(F("OK isolated free="));
    Serial.print(dof);
    Serial.print(F(" id="));
    Serial.print(freeServoId);
    Serial.print(F(" hold_mask="));
    Serial.print(heldServoMask);
    Serial.print(F(" hold_limit="));
    Serial.println(holdTorqueLimit);
  } else if (line[0] == 'k' || line[0] == 'K') {
    if (isolationActive) lastHoldKeepaliveMs = millis();
  } else if (line[0] == 'x' || line[0] == 'X') {
    disableAllTorque();
    Serial.println(F("OK torque disabled on detected servos"));
  } else if (line[0] == '?') {
    printStatus();
  } else if (line[0] == 'h' || line[0] == 'H') {
    printHelp();
  } else if (line[0] == 'T') {
    int value = atoi(line + 1);
    if (value < 20 || value > 1000) {
      Serial.println(F("ERR T: range 20..1000 ms"));
      return;
    }
    samplePeriodMs = (uint16_t)value;
    Serial.print(F("OK period_ms="));
    Serial.println(samplePeriodMs);
  } else {
    Serial.println(F("ERR unknown command; h for help"));
  }
}

void handleCommands() {
  static char line[48];
  static uint8_t index = 0;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (index > 0) {
        line[index] = '\0';
        processCommand(line);
        index = 0;
      }
    } else if (index < sizeof(line) - 1) {
      line[index++] = c;
    }
  }
}

void printTelemetry(uint32_t nowMs) {
  Serial.print(F("R ms="));
  Serial.print(nowMs);
  Serial.print(F(" seq="));
  Serial.print(sequenceNumber++);
  Serial.print(F(" side_p="));
  Serial.print(servoPosition[SERVO_INDEX_SIDE]);
  Serial.print(F(" mcp_p="));
  Serial.print(servoPosition[SERVO_INDEX_MCP]);
  Serial.print(F(" pip_p="));
  Serial.print(servoPosition[SERVO_INDEX_PIP]);
  Serial.print(F(" as_raw="));
  if (asOnline) Serial.print(asRaw); else Serial.print(-1);
  Serial.print(F(" side_deg="));
  if (asOnline) Serial.print(sideDeg, 3); else Serial.print(F("nan"));
  Serial.print(F(" hold="));
  Serial.print(isolationActive ? 1 : 0);
  Serial.print(F(" free_id="));
  Serial.print(isolationActive ? freeServoId : 0);
  Serial.print(F(" hold_mask="));
  Serial.println(isolationActive ? heldServoMask : 0);
}

// =====================================================================
// Arduino 主函数
// =====================================================================

void setup() {
  Serial.begin(DEBUG_BAUD);
  Serial1.begin(SERVO_BAUD);
  Wire.begin();

  smsSts.pSerial = &Serial1;
  smsSts.IOTimeOut = 20;
  delay(300);

  Serial.println(F("=== Mglove human_rom_test v3 ==="));
  Serial.println(F("SAFE DOF HOLD: flexion frees IDs 1/2; side hold policy is explicit"));
  discoverConfiguredServos();
  disableAllTorque();
  updateAs5600();
  printStatus();
  printHelp();
}

void loop() {
  handleCommands();
  uint32_t now = millis();

  maintainTorqueSafety(now);

  if (now - lastSampleMs >= samplePeriodMs) {
    lastSampleMs = now;
    updateServoPositions();
    updateAs5600();
    printTelemetry(now);
  }
}
