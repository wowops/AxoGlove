/*
 * response_rate_test.ino — Mglove 三自由度舵机轴响应频率测试
 *
 * 硬件: Arduino Mega 2560 + FE-URT-2 + 3 x FEETECH SMS/STS总线舵机
 * 当前报告: ID1=STS3032；ID2/3原方案按STS3020配置，实物版本须逐轴核对。
 * 映射: ID1=PIP 屈伸, ID2=MCP 屈伸, ID3=MCP 侧摆
 *
 * 重要安全规则:
 *   - 上电、复位、配置和故障状态均关闭三个舵机扭矩。
 *   - 只有收到 n/c/a/g 命令序列并持续收到 k 心跳才会运动。
 *   - 被测轴目标和反馈必须留在由 ROM 实验导入的0..4095单圈硬边界内。
 *   - 不写 EEPROM，不修改舵机 ID、波特率或持久保护参数。
 *   - x 可在任何时刻立即停止位置写入并关闭全部扭矩。
 *
 * 协议:
 *   n <pip_center> <mcp_center> <side_center>
 *   c <id> <low> <high> <center> <amplitude> <freq_mHz> <cycles>
 *   a                         回中并进入 READY
 *   g                         从中心开始整周期正弦测试
 *   k                         心跳
 *   x                         急停/全部断扭矩
 *   ?                         状态
 *
 * 高频遥测（100 Hz，短 key=value 以适配 115200 baud）:
 *   F us=... q=... st=... j=... f=... tp=... ap=... e=...
 * 低频保持轴遥测（10 Hz）:
 *   H us=... st=... p1=... p2=... p3=... sp=... c=... v=... tm=...
 */

#include <SCServo.h>
#include <math.h>

// =====================================================================
// 固定硬件和实验参数
// =====================================================================

static const uint8_t SERVO_IDS[] = {1, 2, 3};
static const uint8_t SERVO_COUNT = 3;
static const long DEBUG_BAUD = 115200;
static const long SERVO_BAUD = 1000000;

// STS位置模式的WritePosEx速度字段按编码器counts/s解释。本测试采用本地
// STS驱动的默认高速度值4095；它解除旧值92造成的人工限速，实际速度仍
// 受舵机、供电和机构负载限制。正弦目标仍以200 Hz连续、小步更新。
static const uint16_t TEST_SPEED_COUNTS_PER_S = 4095;
// v4.2的PIP 80%/7 Hz专用上限：7000 mHz * 92 counts = 644000。
// 按现有counts/s速度模型，峰值约4046 counts/s，距4095仅约1.2%余量。
// 仍限制所有位置目标在来源ROM内；不提高速度或扭矩命令值。
static const uint32_t EXTENDED_PEAK_SPEED_PRODUCT_LIMIT = 644000UL;
static const uint8_t TEST_ACC = 0;           // 正式极限测试不增加额外加速度限制
static const uint16_t TEST_TORQUE_LIMIT = 1000;
static const uint16_t HOLD_TORQUE_LIMIT = 300;
// 回中无需使用最高速度；300 counts/s约为26.4 deg/s，且配合加速度5。
static const uint16_t CENTER_SPEED_COUNTS_PER_S = 300;
static const uint8_t CENTER_ACC = 5;

static const uint32_t CONTROL_PERIOD_US = 5000;     // 200 Hz
static const uint32_t FEEDBACK_PERIOD_US = 10000;   // 100 Hz
static const uint32_t HEALTH_PERIOD_US = 100000;    // 10 Hz
static const uint32_t HEARTBEAT_TIMEOUT_MS = 500;
static const uint32_t CENTER_TIMEOUT_MS = 15000;
static const uint32_t CENTER_STABLE_MS = 500;
static const int CENTER_TOLERANCE_COUNTS = 20;
static const uint32_t SETTLE_TIMEOUT_MS = 15000;
static const uint32_t SETTLE_STABLE_MS = 500;
static const int SETTLE_TOLERANCE_COUNTS = 20;
static const uint8_t MAX_CONSECUTIVE_READ_ERRORS = 3;

static const int MAX_TEMPERATURE_C = 55;
static const int MAX_CURRENT_RAW = 231;  // 231 * 6.5 mA ~= 1.50 A
static const uint32_t OVERCURRENT_HOLD_MS = 500;

// =====================================================================
// 状态
// =====================================================================

enum TestState : uint8_t {
  STATE_SAFE_IDLE = 0,
  STATE_CONFIGURED = 1,
  STATE_CENTERING = 2,
  STATE_READY = 3,
  STATE_RUNNING = 4,
  STATE_SETTLING = 5,
  STATE_FAULT = 6
};

enum FaultCode : uint8_t {
  FAULT_NONE = 0,
  FAULT_WATCHDOG = 1,
  FAULT_SERVO_COMM = 2,
  FAULT_ROM_RANGE = 3,
  FAULT_OVERTEMP = 4,
  FAULT_OVERCURRENT = 5,
  FAULT_BAD_CONFIG = 6,
  FAULT_CENTER_TIMEOUT = 7,
  FAULT_SETTLE_TIMEOUT = 8
};

static SMS_STS smsSts;
static bool servoDetected[SERVO_COUNT] = {false, false, false};
static int servoPosition[SERVO_COUNT] = {-1, -1, -1};
static int neutralCenter[SERVO_COUNT] = {2048, 2048, 2048};

static TestState state = STATE_SAFE_IDLE;
static FaultCode faultCode = FAULT_NONE;
static bool neutralConfigured = false;
static bool segmentConfigured = false;

static uint8_t testServoId = 0;
static int testLow = 0;
static int testHigh = 4095;
static int testCenter = 2048;
static int testAmplitude = 0;
static uint32_t testFrequencyMilliHz = 0;
static uint16_t testCycles = 0;

static uint32_t segmentStartUs = 0;
static uint32_t segmentDurationUs = 0;
static int targetPosition = 2048;
static int actualPosition = -1;
static int actualSpeed = 0;
static int actualCurrent = 0;
static int actualVoltage = 0;
static int actualTemperature = 0;

static uint32_t lastControlUs = 0;
static uint32_t lastFeedbackUs = 0;
static uint32_t lastHealthUs = 0;
static uint32_t lastTelemetryUs = 0;
static uint32_t lastHeartbeatMs = 0;
static uint32_t centerStartMs = 0;
static uint32_t centerStableStartMs = 0;
static uint32_t settleStartMs = 0;
static uint32_t settleStableStartMs = 0;
static uint32_t overcurrentStartMs = 0;
static uint32_t telemetrySequence = 0;
static uint8_t consecutiveReadErrors = 0;

// =====================================================================
// 安全和舵机访问
// =====================================================================

int servoIndex(uint8_t id) {
  if (id < 1 || id > 3) return -1;
  return (int)id - 1;
}

void disableAllTorque() {
  for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
    if (servoDetected[i]) smsSts.EnableTorque(SERVO_IDS[i], 0);
  }
}

void enterSafeIdle() {
  disableAllTorque();
  state = STATE_SAFE_IDLE;
  faultCode = FAULT_NONE;
  segmentConfigured = false;
  targetPosition = testCenter;
  overcurrentStartMs = 0;
}

void enterFault(FaultCode code, const __FlashStringHelper* message) {
  disableAllTorque();
  state = STATE_FAULT;
  faultCode = code;
  Serial.print(F("FAULT code="));
  Serial.print((int)code);
  Serial.print(F(" reason="));
  Serial.println(message);
}

bool readPosition(uint8_t id, int& value) {
  int result = smsSts.ReadPos(id);
  if (smsSts.getLastError() || result < 0 || result > 4095) return false;
  value = result;
  return true;
}

bool readAllPositions() {
  for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
    if (!servoDetected[i] || !readPosition(SERVO_IDS[i], servoPosition[i])) return false;
  }
  return true;
}

void discoverServos() {
  uint8_t found = 0;
  for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
    int response = smsSts.Ping(SERVO_IDS[i]);
    servoDetected[i] = (response >= 0 && !smsSts.getLastError());
    if (servoDetected[i]) {
      ++found;
      smsSts.EnableTorque(SERVO_IDS[i], 0);
    }
    Serial.print(F("INFO servo id="));
    Serial.print(SERVO_IDS[i]);
    Serial.print(F(" detected="));
    Serial.println(servoDetected[i] ? 1 : 0);
  }
  Serial.print(F("INFO servos_found="));
  Serial.println(found);
}

bool writeCenterGoalsAndEnable() {
  // 先在断扭矩状态写入当前实验的中点，避免重新使能时追逐旧目标。
  disableAllTorque();
  for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
    uint16_t limit = (SERVO_IDS[i] == testServoId) ? TEST_TORQUE_LIMIT : HOLD_TORQUE_LIMIT;
    smsSts.writeWord(SERVO_IDS[i], SMS_STS_TORQUE_LIMIT_L, limit);
    if (smsSts.getLastError()) return false;
    int centerGoal = (SERVO_IDS[i] == testServoId) ? testCenter : neutralCenter[i];
    smsSts.WritePosEx(
      SERVO_IDS[i], centerGoal, CENTER_SPEED_COUNTS_PER_S, CENTER_ACC
    );
    if (smsSts.getLastError()) return false;
  }
  for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
    smsSts.EnableTorque(SERVO_IDS[i], 1);
    if (smsSts.getLastError()) return false;
  }
  return true;
}

void checkActiveSafety(uint32_t nowMs) {
  if (state != STATE_CENTERING && state != STATE_READY &&
      state != STATE_RUNNING && state != STATE_SETTLING) return;

  if (nowMs - lastHeartbeatMs > HEARTBEAT_TIMEOUT_MS) {
    enterFault(FAULT_WATCHDOG, F("heartbeat_timeout"));
    return;
  }
  if (actualTemperature >= MAX_TEMPERATURE_C) {
    enterFault(FAULT_OVERTEMP, F("temperature_limit"));
    return;
  }
  if (abs(actualCurrent) > MAX_CURRENT_RAW) {
    if (overcurrentStartMs == 0) overcurrentStartMs = nowMs;
    if (nowMs - overcurrentStartMs >= OVERCURRENT_HOLD_MS) {
      enterFault(FAULT_OVERCURRENT, F("current_limit"));
    }
  } else {
    overcurrentStartMs = 0;
  }
}

// =====================================================================
// 运动状态机
// =====================================================================

void startCentering() {
  if (!neutralConfigured || !segmentConfigured || state != STATE_CONFIGURED) {
    enterFault(FAULT_BAD_CONFIG, F("arm_without_config"));
    return;
  }
  if (!readAllPositions()) {
    enterFault(FAULT_SERVO_COMM, F("center_setup_failed"));
    return;
  }
  if (!writeCenterGoalsAndEnable()) {
    enterFault(FAULT_SERVO_COMM, F("center_setup_failed"));
    return;
  }
  centerStartMs = millis();
  centerStableStartMs = 0;
  lastHeartbeatMs = millis();
  state = STATE_CENTERING;
  Serial.println(F("OK centering"));
}

void updateCentering(uint32_t nowMs) {
  if (state != STATE_CENTERING) return;
  bool allCentered = true;
  for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
    bool centered = false;
    if (SERVO_IDS[i] == testServoId) {
      centered = actualPosition >= 0 &&
                  abs(actualPosition - testCenter) <= CENTER_TOLERANCE_COUNTS;
    } else {
      centered = servoPosition[i] >= 0 &&
                 abs(servoPosition[i] - neutralCenter[i]) <= CENTER_TOLERANCE_COUNTS;
    }
    if (!centered) {
      allCentered = false;
    }
  }

  if (allCentered) {
    if (centerStableStartMs == 0) centerStableStartMs = nowMs;
    if (nowMs - centerStableStartMs >= CENTER_STABLE_MS) {
      state = STATE_READY;
      targetPosition = testCenter;
      Serial.println(F("OK ready"));
    }
  } else {
    centerStableStartMs = 0;
  }

  if (nowMs - centerStartMs > CENTER_TIMEOUT_MS) {
    enterFault(FAULT_CENTER_TIMEOUT, F("center_timeout"));
  }
}

void startSegment() {
  if (state != STATE_READY || !segmentConfigured) {
    Serial.println(F("ERR g: not_ready"));
    return;
  }
  if (testFrequencyMilliHz == 0 || testCycles == 0) {
    enterFault(FAULT_BAD_CONFIG, F("zero_frequency_or_cycles"));
    return;
  }

  // duration_us = cycles / frequency_hz * 1e6 = cycles * 1e9 / frequency_mHz
  uint64_t duration = ((uint64_t)testCycles * 1000000000ULL) / testFrequencyMilliHz;
  if (duration == 0 || duration > 0xFFFFFFFFULL) {
    enterFault(FAULT_BAD_CONFIG, F("segment_too_long"));
    return;
  }
  segmentDurationUs = (uint32_t)duration;
  segmentStartUs = micros();
  lastControlUs = segmentStartUs;
  targetPosition = testCenter;
  lastHeartbeatMs = millis();
  state = STATE_RUNNING;
  Serial.println(F("OK running"));
}

void startSettling(uint32_t nowMs) {
  targetPosition = testCenter;
  smsSts.WritePosEx(
    testServoId, targetPosition,
    CENTER_SPEED_COUNTS_PER_S, CENTER_ACC
  );
  if (smsSts.getLastError()) {
    enterFault(FAULT_SERVO_COMM, F("final_center_write_failed"));
    return;
  }
  // 使用本轮状态机统一采样的nowMs。若在这里重新调用millis()，随后传入
  // updateSettling()的旧nowMs可能小1 ms，无符号相减会回绕并误报超时。
  settleStartMs = nowMs;
  settleStableStartMs = 0;
  state = STATE_SETTLING;
  Serial.println(F("OK settling"));
}

void updateSettling(uint32_t nowMs) {
  if (state != STATE_SETTLING) return;

  bool centered = actualPosition >= 0 &&
                  abs(actualPosition - testCenter) <= SETTLE_TOLERANCE_COUNTS;
  if (centered) {
    if (settleStableStartMs == 0) settleStableStartMs = nowMs;
    if (nowMs - settleStableStartMs >= SETTLE_STABLE_MS) {
      state = STATE_READY;
      Serial.println(F("OK done"));
      return;
    }
  } else {
    settleStableStartMs = 0;
  }

  if (nowMs - settleStartMs > SETTLE_TIMEOUT_MS) {
    enterFault(FAULT_SETTLE_TIMEOUT, F("settle_timeout"));
  }
}

void updateControl(uint32_t nowUs, uint32_t nowMs) {
  if (state != STATE_RUNNING) return;
  if ((uint32_t)(nowUs - lastControlUs) < CONTROL_PERIOD_US) return;
  lastControlUs = nowUs;

  uint32_t elapsedUs = (uint32_t)(nowUs - segmentStartUs);
  if (elapsedUs >= segmentDurationUs) {
    // 不立即报告完成或断扭矩。先保持位置控制并确认实测轴稳定回到中点，
    // 避免高速段末尾因惯性越过中点，导致下一段回中失败。
    startSettling(nowMs);
    return;
  }

  float frequencyHz = (float)testFrequencyMilliHz / 1000.0f;
  float phase = 2.0f * PI * frequencyHz * ((float)elapsedUs / 1000000.0f);
  targetPosition = testCenter + (int)lroundf((float)testAmplitude * sinf(phase));
  if (targetPosition < testLow || targetPosition > testHigh) {
    enterFault(FAULT_ROM_RANGE, F("target_outside_rom"));
    return;
  }

  smsSts.WritePosEx(
    testServoId, targetPosition,
    TEST_SPEED_COUNTS_PER_S, TEST_ACC
  );
  if (smsSts.getLastError()) {
    enterFault(FAULT_SERVO_COMM, F("position_write_failed"));
  }
}

// =====================================================================
// 反馈和遥测
// =====================================================================

void updateFeedback(uint32_t nowUs) {
  if ((uint32_t)(nowUs - lastFeedbackUs) < FEEDBACK_PERIOD_US) return;
  lastFeedbackUs = nowUs;

  if (testServoId == 0) return;
  int value = -1;
  if (!readPosition(testServoId, value)) {
    ++consecutiveReadErrors;
    actualPosition = -1;
    if (consecutiveReadErrors >= MAX_CONSECUTIVE_READ_ERRORS &&
        (state == STATE_CENTERING || state == STATE_READY ||
         state == STATE_RUNNING || state == STATE_SETTLING)) {
      enterFault(FAULT_SERVO_COMM, F("position_read_failed"));
    }
    return;
  }
  consecutiveReadErrors = 0;
  actualPosition = value;
  servoPosition[servoIndex(testServoId)] = actualPosition;

  if ((state == STATE_RUNNING || state == STATE_SETTLING) &&
      (actualPosition < testLow || actualPosition > testHigh)) {
    enterFault(FAULT_ROM_RANGE, F("feedback_outside_rom"));
  }
}

void printHealth(uint32_t nowUs) {
  Serial.print(F("H us="));
  Serial.print(nowUs);
  Serial.print(F(" st="));
  Serial.print((int)state);
  Serial.print(F(" p1="));
  Serial.print(servoPosition[0]);
  Serial.print(F(" p2="));
  Serial.print(servoPosition[1]);
  Serial.print(F(" p3="));
  Serial.print(servoPosition[2]);
  Serial.print(F(" sp="));
  Serial.print(actualSpeed);
  Serial.print(F(" c="));
  Serial.print(actualCurrent);
  Serial.print(F(" v="));
  Serial.print(actualVoltage);
  Serial.print(F(" tm="));
  Serial.println(actualTemperature);
}

void updateHealth(uint32_t nowUs) {
  if ((uint32_t)(nowUs - lastHealthUs) < HEALTH_PERIOD_US) return;
  lastHealthUs = nowUs;

  // 上电后的安全空闲状态也必须回报三轴位置。单自由度测试需要用这些
  // 实测值保持未选中的两轴，且这里只读位置，不会使能扭矩或写目标。
  if (testServoId == 0) {
    for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
      int value = -1;
      if (servoDetected[i] && readPosition(SERVO_IDS[i], value)) {
        servoPosition[i] = value;
      } else {
        servoPosition[i] = -1;
      }
    }
    actualSpeed = 0;
    actualCurrent = 0;
    actualVoltage = 0;
    actualTemperature = 0;
    printHealth(nowUs);
    return;
  }

  if (smsSts.FeedBack(testServoId) < 0 || smsSts.getLastError()) {
    ++consecutiveReadErrors;
    actualPosition = -1;
    return;
  }
  int index = servoIndex(testServoId);
  int feedbackPosition = smsSts.ReadPos(-1);
  if (feedbackPosition < 0 || feedbackPosition > 4095) {
    ++consecutiveReadErrors;
    actualPosition = -1;
    return;
  }
  actualPosition = feedbackPosition;
  actualSpeed = smsSts.ReadSpeed(-1);
  actualCurrent = smsSts.ReadCurrent(-1);
  actualVoltage = smsSts.ReadVoltage(-1);
  actualTemperature = smsSts.ReadTemper(-1);
  servoPosition[index] = actualPosition;

  for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
    if (SERVO_IDS[i] == testServoId) continue;
    int value = -1;
    if (readPosition(SERVO_IDS[i], value)) servoPosition[i] = value;
  }

  printHealth(nowUs);
}

void printFrame(uint32_t nowUs) {
  Serial.print(F("F us="));
  Serial.print(nowUs);
  Serial.print(F(" q="));
  Serial.print(telemetrySequence++);
  Serial.print(F(" st="));
  Serial.print((int)state);
  Serial.print(F(" j="));
  Serial.print(testServoId);
  Serial.print(F(" f="));
  Serial.print(testFrequencyMilliHz);
  Serial.print(F(" tp="));
  Serial.print(targetPosition);
  Serial.print(F(" ap="));
  Serial.print(actualPosition);
  Serial.print(F(" e="));
  Serial.println((int)faultCode);
}

// =====================================================================
// 命令解析
// =====================================================================

void printStatus() {
  Serial.print(F("OK status st="));
  Serial.print((int)state);
  Serial.print(F(" fault="));
  Serial.print((int)faultCode);
  Serial.print(F(" j="));
  Serial.print(testServoId);
  Serial.print(F(" low="));
  Serial.print(testLow);
  Serial.print(F(" high="));
  Serial.print(testHigh);
  Serial.print(F(" center="));
  Serial.print(testCenter);
  Serial.print(F(" amp="));
  Serial.print(testAmplitude);
  Serial.print(F(" f_mHz="));
  Serial.print(testFrequencyMilliHz);
  Serial.print(F(" cycles="));
  Serial.println(testCycles);
}

void printHelp() {
  Serial.println(F("=== response_rate_test commands ==="));
  Serial.println(F("n <pip_center> <mcp_center> <side_center>"));
  Serial.println(F("c <id> <low> <high> <center> <amp> <freq_mHz> <cycles>"));
  Serial.println(F("a=arm/center  g=run  k=heartbeat  x=torque_off  ?=status  h=help"));
}

void processCommand(char* line) {
  while (*line == ' ' || *line == '\t') ++line;
  if (!*line) return;

  if (line[0] == 'x' || line[0] == 'X') {
    enterSafeIdle();
    Serial.println(F("OK torque_off"));
    return;
  }
  if (line[0] == 'k' || line[0] == 'K') {
    lastHeartbeatMs = millis();
    return;
  }
  if (line[0] == '?') {
    printStatus();
    return;
  }
  if (line[0] == 'h' || line[0] == 'H') {
    printHelp();
    return;
  }

  if (line[0] == 'n' || line[0] == 'N') {
    int p1, p2, p3;
    if (state != STATE_SAFE_IDLE || sscanf(line + 1, "%d %d %d", &p1, &p2, &p3) != 3 ||
        p1 < 0 || p1 > 4095 || p2 < 0 || p2 > 4095 || p3 < 0 || p3 > 4095) {
      Serial.println(F("ERR n: idle_and_three_centers_required"));
      return;
    }
    neutralCenter[0] = p1;
    neutralCenter[1] = p2;
    neutralCenter[2] = p3;
    neutralConfigured = true;
    Serial.println(F("OK neutral"));
    return;
  }

  if (line[0] == 'c' || line[0] == 'C') {
    int id, low, high, center, amplitude, cycles;
    unsigned long frequencyMilliHz;
    int fields = sscanf(line + 1, "%d %d %d %d %d %lu %d",
                        &id, &low, &high, &center, &amplitude, &frequencyMilliHz, &cycles);
    bool frequencyAllowed = fields == 7 && frequencyMilliHz >= 50 &&
                            (frequencyMilliHz <= 5000 ||
                             (frequencyMilliHz <= 8000 && amplitude > 0 &&
                              (uint64_t)frequencyMilliHz * (uint32_t)amplitude <=
                                  EXTENDED_PEAK_SPEED_PRODUCT_LIMIT));
    bool valid = state == STATE_SAFE_IDLE && neutralConfigured && fields == 7 && id >= 1 && id <= 3 &&
                 low >= 0 && high <= 4095 && low < high && high - low < 2048 &&
                 center >= low && center <= high &&
                 center == neutralCenter[id - 1] &&
                 amplitude > 0 && (long)center - amplitude >= low &&
                 (long)center + amplitude <= high &&
                 frequencyAllowed && cycles >= 1 && cycles <= 50;
    if (!valid) {
      Serial.println(F("ERR c: invalid_or_not_idle"));
      return;
    }
    testServoId = (uint8_t)id;
    testLow = low;
    testHigh = high;
    testCenter = center;
    testAmplitude = amplitude;
    testFrequencyMilliHz = (uint32_t)frequencyMilliHz;
    testCycles = (uint16_t)cycles;
    targetPosition = center;
    actualPosition = -1;
    segmentConfigured = true;
    state = STATE_CONFIGURED;
    faultCode = FAULT_NONE;
    Serial.println(F("OK configured"));
    return;
  }

  if (line[0] == 'a' || line[0] == 'A') {
    startCentering();
    return;
  }
  if (line[0] == 'g' || line[0] == 'G') {
    startSegment();
    return;
  }
  Serial.println(F("ERR unknown_command"));
}

void handleCommands() {
  static char line[96];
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

// =====================================================================
// Arduino 入口
// =====================================================================

void setup() {
  Serial.begin(DEBUG_BAUD);
  Serial1.begin(SERVO_BAUD);
  smsSts.pSerial = &Serial1;
  smsSts.IOTimeOut = 5;
  delay(300);

  Serial.println(F("=== Mglove response_rate_test v4.2 ==="));
  Serial.println(F("SAFE START: torque is off; no motion until n/c/a/g"));
  Serial.print(F("INFO speed_unit=encoder_counts_per_second test_speed="));
  Serial.print(TEST_SPEED_COUNTS_PER_S);
  Serial.print(F(" center_speed="));
  Serial.print(CENTER_SPEED_COUNTS_PER_S);
  Serial.print(F(" test_acc="));
  Serial.print(TEST_ACC);
  Serial.print(F(" center_acc="));
  Serial.println(CENTER_ACC);
  discoverServos();
  disableAllTorque();
  printHelp();
}

void loop() {
  handleCommands();
  uint32_t nowUs = micros();
  uint32_t nowMs = millis();

  updateControl(nowUs, nowMs);
  updateFeedback(nowUs);
  updateHealth(nowUs);
  updateCentering(nowMs);
  updateSettling(nowMs);
  checkActiveSafety(nowMs);

  if ((uint32_t)(nowUs - lastTelemetryUs) >= FEEDBACK_PERIOD_US) {
    lastTelemetryUs = nowUs;
    printFrame(nowUs);
  }
}
