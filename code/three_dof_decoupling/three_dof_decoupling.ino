/*
 * three_dof_decoupling.ino — 佩戴状态三自由度统一测试位置解耦实验
 * Mega2560 + 3 x FEETECH STS3032 (Serial1, 1 Mbaud) + AS5600 (D20/D21)
 * STS3032 总线使用标称 7.4 V 稳压电源；反馈读数容差为 5.5--7.5 V。
 * ID1=PIP, ID2=MCP, ID3=侧摆。上电默认三轴断扭矩。
 *
 * h id held1 held2 hold_limit : 兼容旧手动流程；主动轴断扭矩，仅保持另两轴
 * p t1 t2 t3 lo1 hi1 lo2 hi2 lo3 hi3 duration_ms tq1 tq2 tq3 speed
 *   : 三轴从当前安全位置同步缓慢运行到下一段起始姿态并保持
 * c id q0 q_test q_limit held1 held2 duration_ms active_limit hold_limit speed
 * a : 兼容旧人工设姿流程；自动设姿完成后 c 会直接进入 ARMED
 * g : 从主动轴实测起点平滑运行到 q_test；结束后保持，待主机采样再 x
 * k : 心跳；x : 三轴断扭矩；? : 状态。
 * T 行以 20 Hz 输出三轴位置、电流、电压、温度、AS5600 和故障。
 * 所有扭矩限值仅写 SRAM，不修改 EEPROM/ID/波特率。
 */

#include <SCServo.h>
#include <Wire.h>
#include <math.h>

static const uint8_t IDS[] = {1, 2, 3};
static const long USB_BAUD = 115200;
static const long BUS_BAUD = 1000000;
static const uint8_t AS_ADDR = 0x36;
static const uint8_t AS_RAW_HI = 0x0C;
static const uint8_t AS_STATUS = 0x0B;
static const uint32_t TELEMETRY_PERIOD_MS = 50;
static const uint32_t CONTROL_PERIOD_US = 10000;
static const uint32_t HEARTBEAT_TIMEOUT_MS = 350;
static const int POSITION_TOLERANCE = 20;
static const int MANUAL_POSE_TOLERANCE = 20;
static const int HOLD_DRIFT_LIMIT = 20;
// 飞特 STS/SMS 电流反馈单位为 6.5 mA。STS3032 官方堵转电流为
// 1.2 A@6 V，未给出 7.4 V 堵转值，因此采用更保守的约 1.0 A 软件阈值。
static const int MAX_CURRENT_RAW = 154;  // 154 * 6.5 mA ~= 1.00 A
static const int MIN_VOLTAGE_RAW = 55;   // 5.5 V 反馈下界
static const int MAX_VOLTAGE_RAW = 75;   // 7.5 V 反馈容差上界；不是建议供电设定值
static const int MAX_TEMPERATURE_C = 55;
static const uint32_t OVERCURRENT_HOLD_MS = 500;
static const uint8_t VOLTAGE_ERROR_LIMIT = 3;  // 连续 3 帧（约 150 ms）越界才故障
static const uint8_t TEMPERATURE_ERROR_LIMIT = 3;  // 过滤单帧温度反馈毛刺
static const uint32_t SETTLE_TIMEOUT_MS = 5000;

enum State : uint8_t {
  IDLE = 0, MANUAL_HOLD = 1, CONFIGURED = 2, ARMED = 3,
  RUNNING = 4, SETTLING = 5, DONE = 6, FAULT = 7,
  PREPARING_MANUAL = 8, PREPARING_ARM = 9,
  POSE_RUNNING = 10, POSE_SETTLING = 11, POSE_DONE = 12,
  PREPARING_POSE = 13
};
enum Fault : uint8_t {
  NO_FAULT = 0, WATCHDOG = 1, COMM = 2, RANGE = 3,
  OVERCURRENT = 4, OVERTEMP = 5, AS5600_LOST = 6,
  HELD_DRIFT = 7, SETTLE_TIMEOUT = 8, VOLTAGE = 9
};

static SMS_STS servo;
static bool found[3] = {false, false, false};
static int pos[3] = {-1, -1, -1};
static int current[3] = {0, 0, 0};
static int voltage[3] = {0, 0, 0};
static int temperature[3] = {0, 0, 0};
static int heldTarget[3] = {-1, -1, -1};
static uint32_t overcurrentSince[3] = {0, 0, 0};
static uint8_t voltageErrorCount[3] = {0, 0, 0};
static uint8_t temperatureErrorCount[3] = {0, 0, 0};
static State state = IDLE;
static Fault faultCode = NO_FAULT;
static int activeId = 0;
static int q0 = 0, qTest = 0, qLimit = 0;
static int heldExpected[3] = {-1, -1, -1};
static int runStartRaw = 0, targetRaw = -1;
static int poseStart[3] = {0, 0, 0};
static int poseGoal[3] = {0, 0, 0};
static int poseLow[3] = {0, 0, 0};
static int poseHigh[3] = {4095, 4095, 4095};
static uint16_t poseTorque[3] = {0, 0, 0};
static uint16_t activeLimit = 0, holdLimit = 0, speedLimit = 0;
static uint32_t durationMs = 0;
static uint32_t runStartUs = 0, poseStartUs = 0;
static uint32_t settleStartMs = 0, settleStableSince = 0;
static uint32_t lastHeartbeatMs = 0, lastTelemetryMs = 0, lastControlUs = 0;
static uint32_t lastFreeRefreshMs = 0, sequence = 0;
static uint8_t consecutiveCommErrors = 0, consecutiveAsErrors = 0;
static int asRaw = -1, asStatus = -1, previousAsRaw = -1;
static int manualAsCandidateRaw = -1;

int otherIndex(int active, int ordinal) {
  int count = 0;
  for (int i = 0; i < 3; ++i) {
    if (i == active - 1) continue;
    if (count++ == ordinal) return i;
  }
  return -1;
}

void torqueOff() {
  for (int i = 0; i < 3; ++i) {
    if (found[i]) servo.EnableTorque(IDS[i], 0);
  }
}

void enterIdle() {
  torqueOff();
  state = IDLE;
  faultCode = NO_FAULT;
  activeId = 0;
  targetRaw = -1;
  for (int i = 0; i < 3; ++i) {
    heldTarget[i] = -1;
    overcurrentSince[i] = 0;
    voltageErrorCount[i] = 0;
    temperatureErrorCount[i] = 0;
  }
  manualAsCandidateRaw = -1;
}

void enterFault(Fault code, const __FlashStringHelper* reason) {
  torqueOff();
  state = FAULT;
  faultCode = code;
  Serial.print(F("FAULT code="));
  Serial.print((int)code);
  Serial.print(F(" reason="));
  Serial.println(reason);
}

bool readPosition(int i) {
  int value = servo.ReadPos(IDS[i]);
  if (servo.getLastError() || value < 0 || value > 4095) {
    pos[i] = -1;
    return false;
  }
  pos[i] = value;
  return true;
}

bool readAllPositions() {
  for (int i = 0; i < 3; ++i) {
    if (!found[i] || !readPosition(i)) return false;
  }
  return true;
}

bool feedbackAll() {
  bool good = true;
  for (int i = 0; i < 3; ++i) {
    if (!found[i] || servo.FeedBack(IDS[i]) < 0 || servo.getLastError()) {
      pos[i] = -1;
      good = false;
      continue;
    }
    int value = servo.ReadPos(-1);
    if (value < 0 || value > 4095) {
      pos[i] = -1;
      good = false;
      continue;
    }
    pos[i] = value;
    current[i] = servo.ReadCurrent(-1);
    voltage[i] = servo.ReadVoltage(-1);
    temperature[i] = servo.ReadTemper(-1);
  }
  return good;
}

int readAs12(uint8_t reg) {
  Wire.beginTransmission(AS_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission() != 0) return -1;
  Wire.requestFrom(AS_ADDR, (uint8_t)2);
  if (Wire.available() < 2) return -1;
  int hi = Wire.read(), lo = Wire.read();
  return ((hi << 8) | lo) & 0x0FFF;
}

int readAs8(uint8_t reg) {
  Wire.beginTransmission(AS_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission() != 0) return -1;
  Wire.requestFrom(AS_ADDR, (uint8_t)1);
  return Wire.available() ? Wire.read() : -1;
}

bool activeState();

bool manualSideAxisIsFree() {
  return state == MANUAL_HOLD && activeId == 3 && heldTarget[2] < 0;
}

void sampleAs() {
  int raw = readAs12(AS_RAW_HI);
  int status = readAs8(AS_STATUS);
  if (raw < 0 || status < 0) {
    asRaw = -1;
    asStatus = -1;
    manualAsCandidateRaw = -1;
    if (consecutiveAsErrors < 255) ++consecutiveAsErrors;
    return;
  }
  if (previousAsRaw >= 0) {
    int jump = raw - previousAsRaw;
    if (jump > 2048) jump -= 4096;
    if (jump < -2048) jump += 4096;
    if (abs(jump) > 256) {
      // 断扭矩时参与者可能快速手动移动侧摆。此时接受新位置并重新锚定，
      // 避免 previousAsRaw 停在旧值后让 asRaw 永久保持 -1。
      if (!activeState()) {
        asRaw = raw;
        asStatus = status;
        previousAsRaw = raw;
        manualAsCandidateRaw = -1;
        consecutiveAsErrors = 0;
        return;
      }
      // 手动测侧摆 ROM 时 ID3 是断扭矩主动轴，ID1/ID2 的保持不应让正常
      // 手动位移触发故障。为避免接受单帧磁传感器毛刺，只有两个连续的
      // 大跳变读数彼此接近时才在新位置重新锚定；第一帧暂时保留旧有效值。
      if (manualSideAxisIsFree()) {
        if (manualAsCandidateRaw >= 0) {
          int candidateJump = raw - manualAsCandidateRaw;
          if (candidateJump > 2048) candidateJump -= 4096;
          if (candidateJump < -2048) candidateJump += 4096;
          if (abs(candidateJump) <= 256) {
            asRaw = raw;
            asStatus = status;
            previousAsRaw = raw;
            manualAsCandidateRaw = -1;
            consecutiveAsErrors = 0;
            return;
          }
        }
        manualAsCandidateRaw = raw;
        asRaw = previousAsRaw;
        asStatus = status;
        if (consecutiveAsErrors < 255) ++consecutiveAsErrors;
        return;
      }
      asRaw = -1;
      if (consecutiveAsErrors < 255) ++consecutiveAsErrors;
      return;
    }
  }
  asRaw = raw;
  asStatus = status;
  previousAsRaw = raw;
  manualAsCandidateRaw = -1;
  consecutiveAsErrors = 0;
}

bool activeState() {
  return state == MANUAL_HOLD || state == ARMED || state == RUNNING ||
         state == SETTLING || state == DONE ||
         state == PREPARING_MANUAL || state == PREPARING_ARM ||
         state == POSE_RUNNING || state == POSE_SETTLING ||
         state == POSE_DONE || state == PREPARING_POSE;
}

void checkSafety(uint32_t nowMs, bool feedbackGood) {
  if (!activeState()) return;
  if (nowMs - lastHeartbeatMs > HEARTBEAT_TIMEOUT_MS) {
    enterFault(WATCHDOG, F("heartbeat_timeout"));
    return;
  }
  if (!feedbackGood) {
    for (int i = 0; i < 3; ++i) temperatureErrorCount[i] = 0;
    if (++consecutiveCommErrors >= 3) enterFault(COMM, F("feedback_lost"));
    return;
  }
  consecutiveCommErrors = 0;
  if (consecutiveAsErrors >= 3) {
    enterFault(AS5600_LOST, F("as5600_missing_or_jump"));
    return;
  }
  for (int i = 0; i < 3; ++i) {
    if (voltage[i] < MIN_VOLTAGE_RAW || voltage[i] > MAX_VOLTAGE_RAW) {
      if (voltageErrorCount[i] < 255) ++voltageErrorCount[i];
      if (voltageErrorCount[i] >= VOLTAGE_ERROR_LIMIT) {
        enterFault(VOLTAGE, F("voltage_feedback_outside_5.5_to_7.5V_3_frames"));
        return;
      }
    } else {
      voltageErrorCount[i] = 0;
    }
    if (temperature[i] >= MAX_TEMPERATURE_C) {
      if (temperatureErrorCount[i] < 255) ++temperatureErrorCount[i];
      if (temperatureErrorCount[i] >= TEMPERATURE_ERROR_LIMIT) {
        enterFault(OVERTEMP, F("temperature_limit_3_frames"));
        return;
      }
    } else {
      temperatureErrorCount[i] = 0;
    }
    if (abs(current[i]) > MAX_CURRENT_RAW) {
      if (!overcurrentSince[i]) overcurrentSince[i] = nowMs;
      if (nowMs - overcurrentSince[i] >= OVERCURRENT_HOLD_MS) {
        enterFault(OVERCURRENT, F("current_limit"));
        return;
      }
    } else {
      overcurrentSince[i] = 0;
    }
    if (heldTarget[i] >= 0 && abs(pos[i] - heldTarget[i]) > HOLD_DRIFT_LIMIT) {
      enterFault(HELD_DRIFT, F("held_axis_drift"));
      return;
    }
  }
  if (state == RUNNING || state == SETTLING || state == DONE) {
    int low = min(q0, qLimit), high = max(q0, qLimit);
    int value = pos[activeId - 1];
    if (value < low - MANUAL_POSE_TOLERANCE ||
        value > high + MANUAL_POSE_TOLERANCE) {
      enterFault(RANGE, F("active_feedback_outside_limit"));
    }
  }
  if (state == POSE_RUNNING || state == POSE_SETTLING || state == POSE_DONE) {
    for (int i = 0; i < 3; ++i) {
      if (pos[i] < poseLow[i] - POSITION_TOLERANCE ||
          pos[i] > poseHigh[i] + POSITION_TOLERANCE) {
        enterFault(RANGE, F("pose_feedback_outside_limit"));
        return;
      }
    }
  }
}

void printTelemetry(uint32_t nowMs) {
  int mask = 0;
  for (int i = 0; i < 3; ++i) {
    if (heldTarget[i] >= 0) mask |= 1 << i;
  }
  Serial.print(F("T ms=")); Serial.print(nowMs);
  Serial.print(F(" seq=")); Serial.print(sequence++);
  Serial.print(F(" st=")); Serial.print((int)state);
  Serial.print(F(" aid=")); Serial.print(activeId);
  for (int i = 0; i < 3; ++i) {
    Serial.print(F(" p")); Serial.print(i + 1); Serial.print(F("=")); Serial.print(pos[i]);
  }
  for (int i = 0; i < 3; ++i) {
    Serial.print(F(" c")); Serial.print(i + 1); Serial.print(F("=")); Serial.print(current[i]);
  }
  for (int i = 0; i < 3; ++i) {
    Serial.print(F(" v")); Serial.print(i + 1); Serial.print(F("=")); Serial.print(voltage[i]);
  }
  for (int i = 0; i < 3; ++i) {
    Serial.print(F(" t")); Serial.print(i + 1); Serial.print(F("=")); Serial.print(temperature[i]);
  }
  Serial.print(F(" as=")); Serial.print(asRaw);
  Serial.print(F(" ast=")); Serial.print(asStatus);
  Serial.print(F(" tgt=")); Serial.print(targetRaw);
  Serial.print(F(" mask=")); Serial.print(mask);
  Serial.print(F(" fault=")); Serial.println((int)faultCode);
}

bool setLimit(int i, uint16_t limit) {
  servo.writeWord(IDS[i], SMS_STS_TORQUE_LIMIT_L, limit);
  return !servo.getLastError();
}

bool writeCurrentGoal(int i, uint16_t speed) {
  servo.WritePosEx(IDS[i], pos[i], speed, 10);
  return !servo.getLastError();
}

bool writeGoal(int i, int goal, uint16_t speed) {
  servo.WritePosEx(IDS[i], goal, speed, 10);
  return !servo.getLastError();
}

bool beginAutoPose(const int goals[3], const int lows[3], const int highs[3],
                   int duration, const int torques[3], int speed) {
  if (state != IDLE || !readAllPositions() || asRaw < 0 ||
      duration < 2000 || duration > 60000 || speed < 1 || speed > 60) return false;
  for (int i = 0; i < 3; ++i) {
    if (goals[i] < 0 || goals[i] > 4095 || lows[i] < 0 || highs[i] > 4095 ||
        lows[i] >= highs[i] || highs[i] - lows[i] >= 2048 ||
        goals[i] < lows[i] || goals[i] > highs[i] ||
        pos[i] < lows[i] - POSITION_TOLERANCE ||
        pos[i] > highs[i] + POSITION_TOLERANCE ||
        torques[i] < 1 || torques[i] > 1000) return false;
    float peakSpeed = PI * abs(goals[i] - pos[i]) * 1000.0f /
                      (2.0f * duration);
    if (peakSpeed > speed) return false;
  }

  lastHeartbeatMs = millis();
  state = PREPARING_POSE;
  torqueOff();
  for (int i = 0; i < 3; ++i) {
    // 允许断扭矩后的反馈在 q0 边界外漂移最多 POSITION_TOLERANCE；
    // 轨迹命令本身从安全包络边界起算，避免生成包络外目标。
    poseStart[i] = constrain(pos[i], lows[i], highs[i]);
    poseGoal[i] = goals[i];
    poseLow[i] = lows[i];
    poseHigh[i] = highs[i];
    poseTorque[i] = (uint16_t)torques[i];
    heldTarget[i] = -1;
    if (!setLimit(i, poseTorque[i]) || !writeCurrentGoal(i, (uint16_t)speed)) {
      return false;
    }
  }
  for (int i = 0; i < 3; ++i) {
    servo.EnableTorque(IDS[i], 1);
    if (servo.getLastError()) return false;
  }
  activeId = 0;
  targetRaw = -1;
  durationMs = (uint32_t)duration;
  speedLimit = (uint16_t)speed;
  poseStartUs = micros();
  lastControlUs = poseStartUs;
  state = POSE_RUNNING;
  return true;
}

bool beginManualHold(int id, int first, int second, int limit) {
  if (state != IDLE || id < 1 || id > 3 || limit < 1 || limit > 1000 ||
      first < 0 || first > 4095 || second < 0 || second > 4095 ||
      !readAllPositions()) return false;
  int i1 = otherIndex(id, 0), i2 = otherIndex(id, 1);
  if (abs(pos[i1] - first) > MANUAL_POSE_TOLERANCE ||
      abs(pos[i2] - second) > MANUAL_POSE_TOLERANCE) return false;
  // WritePosEx 可能重新使能舵机，因此只在显式的准备状态、目标等于刚读取
  // 的当前位置且所有手动姿态核验完成后调用；失败路径由命令处理器断扭矩。
  activeId = id;
  lastHeartbeatMs = millis();
  state = PREPARING_MANUAL;
  torqueOff();
  if (!setLimit(i1, limit) || !setLimit(i2, limit) ||
      !writeCurrentGoal(i1, 20) || !writeCurrentGoal(i2, 20)) return false;
  servo.EnableTorque(IDS[i1], 1);
  if (servo.getLastError()) return false;
  servo.EnableTorque(IDS[i2], 1);
  if (servo.getLastError()) return false;
  servo.EnableTorque(IDS[id - 1], 0);
  if (servo.getLastError()) return false;
  heldTarget[i1] = pos[i1];
  heldTarget[i2] = pos[i2];
  heldTarget[id - 1] = -1;
  state = MANUAL_HOLD;
  return true;
}

bool configureTrial(int id, int start, int test, int limit, int first, int second,
                    int duration, int activeTorque, int holdTorque, int speed) {
  bool fromAutoPose = state == POSE_DONE;
  if ((!fromAutoPose && state != IDLE) || id < 1 || id > 3 ||
      !readAllPositions() || asRaw < 0 ||
      start < 0 || start > 4095 || limit < 0 || limit > 4095 ||
      test < 0 || test > 4095 || start == limit || abs(start - limit) >= 2048 ||
      test <= min(start, limit) || test >= max(start, limit) ||
      first < 0 || first > 4095 || second < 0 || second > 4095 ||
      duration < 5000 || duration > 60000 ||
      activeTorque < 1 || activeTorque > 1000 ||
      holdTorque < 1 || holdTorque > 1000 || speed < 1 || speed > 60) return false;
  float peakSpeed = PI * abs(test - start) * 1000.0f / (2.0f * duration);
  if (peakSpeed > speed) return false;
  int i1 = otherIndex(id, 0), i2 = otherIndex(id, 1);
  if (abs(pos[id - 1] - start) > MANUAL_POSE_TOLERANCE ||
      pos[id - 1] < min(start, limit) - MANUAL_POSE_TOLERANCE ||
      pos[id - 1] > max(start, limit) + MANUAL_POSE_TOLERANCE ||
      abs(pos[i1] - first) > MANUAL_POSE_TOLERANCE ||
      abs(pos[i2] - second) > MANUAL_POSE_TOLERANCE) return false;
  activeId = id;
  q0 = start; qTest = test; qLimit = limit;
  heldExpected[i1] = first; heldExpected[i2] = second;
  durationMs = (uint32_t)duration;
  activeLimit = (uint16_t)activeTorque;
  holdLimit = (uint16_t)holdTorque;
  speedLimit = (uint16_t)speed;
  targetRaw = start;
  if (!fromAutoPose) {
    state = CONFIGURED;  // 兼容旧流程：配置本身不会使能任何扭矩
    return true;
  }

  // 自动设姿结束时三轴已在目标位置保持。这里仅切换扭矩上限和状态，
  // 不断扭矩、不重新搜索位置，随后可由 g 启动主动轴的正式轨迹。
  state = PREPARING_ARM;
  for (int i = 0; i < 3; ++i) {
    uint16_t selectedLimit = (i == id - 1) ? activeLimit : holdLimit;
    int goal = (i == id - 1) ? start : heldExpected[i];
    if (!setLimit(i, selectedLimit) || !writeGoal(i, goal, speedLimit)) return false;
    heldTarget[i] = (i == id - 1) ? -1 : goal;
  }
  runStartRaw = pos[id - 1];
  state = ARMED;
  return true;
}

bool armTrial() {
  if (state != CONFIGURED || !readAllPositions()) return false;
  int active = activeId - 1;
  if (abs(pos[active] - q0) > MANUAL_POSE_TOLERANCE) return false;
  if (pos[active] < min(q0, qLimit) - MANUAL_POSE_TOLERANCE ||
      pos[active] > max(q0, qLimit) + MANUAL_POSE_TOLERANCE) return false;
  for (int i = 0; i < 3; ++i) {
    if (i != active &&
        abs(pos[i] - heldExpected[i]) > MANUAL_POSE_TOLERANCE) return false;
  }
  // 只有在明确 arm 后才允许写当前目标值。
  lastHeartbeatMs = millis();
  state = PREPARING_ARM;
  torqueOff();
  for (int i = 0; i < 3; ++i) {
    uint16_t limit = (i == active) ? activeLimit : holdLimit;
    if (!setLimit(i, limit) || !writeCurrentGoal(i, speedLimit)) return false;
  }
  for (int i = 0; i < 3; ++i) {
    servo.EnableTorque(IDS[i], 1);
    if (servo.getLastError()) return false;
  }
  runStartRaw = pos[active];
  targetRaw = runStartRaw;
  for (int i = 0; i < 3; ++i) heldTarget[i] = (i == active) ? -1 : pos[i];
  state = ARMED;
  return true;
}

void updateMotion(uint32_t nowUs, uint32_t nowMs) {
  if (state == POSE_RUNNING &&
      (uint32_t)(nowUs - lastControlUs) >= CONTROL_PERIOD_US) {
    lastControlUs = nowUs;
    uint32_t elapsedUs = (uint32_t)(nowUs - poseStartUs);
    uint32_t durationUs = durationMs * 1000UL;
    if (elapsedUs >= durationUs) {
      for (int i = 0; i < 3; ++i) {
        if (!writeGoal(i, poseGoal[i], speedLimit)) {
          enterFault(COMM, F("pose_goal_write_failed")); return;
        }
      }
      settleStartMs = nowMs;
      settleStableSince = 0;
      state = POSE_SETTLING;
      Serial.println(F("OK pose_settling"));
    } else {
      float fraction = (float)elapsedUs / (float)durationUs;
      float progress = 0.5f - 0.5f * cosf(PI * fraction);
      for (int i = 0; i < 3; ++i) {
        int goal = poseStart[i] +
                   (int)lroundf((poseGoal[i] - poseStart[i]) * progress);
        if (goal < poseLow[i] || goal > poseHigh[i]) {
          enterFault(RANGE, F("pose_goal_outside_limit")); return;
        }
        if (!writeGoal(i, goal, speedLimit)) {
          enterFault(COMM, F("pose_goal_write_failed")); return;
        }
      }
    }
  }
  if (state == POSE_SETTLING) {
    bool allStable = true;
    for (int i = 0; i < 3; ++i) {
      if (pos[i] < 0 || abs(pos[i] - poseGoal[i]) > POSITION_TOLERANCE) {
        allStable = false;
      }
    }
    if (allStable) {
      if (!settleStableSince) settleStableSince = nowMs;
      if (nowMs - settleStableSince >= 500) {
        for (int i = 0; i < 3; ++i) heldTarget[i] = poseGoal[i];
        state = POSE_DONE;
        Serial.println(F("OK pose_done"));
      }
    } else {
      settleStableSince = 0;
    }
    if (nowMs - settleStartMs > SETTLE_TIMEOUT_MS) {
      enterFault(SETTLE_TIMEOUT, F("pose_target_not_reached"));
    }
  }
  if (state == RUNNING && (uint32_t)(nowUs - lastControlUs) >= CONTROL_PERIOD_US) {
    lastControlUs = nowUs;
    uint32_t elapsedUs = (uint32_t)(nowUs - runStartUs);
    uint32_t durationUs = durationMs * 1000UL;
    if (elapsedUs >= durationUs) {
      targetRaw = qTest;
      servo.WritePosEx(activeId, targetRaw, speedLimit, 10);
      if (servo.getLastError()) { enterFault(COMM, F("goal_write_failed")); return; }
      settleStartMs = nowMs;
      settleStableSince = 0;
      state = SETTLING;
      Serial.println(F("OK settling"));
      return;
    }
    float fraction = (float)elapsedUs / (float)durationUs;
    float progress = 0.5f - 0.5f * cosf(PI * fraction);
    targetRaw = runStartRaw + (int)lroundf((qTest - runStartRaw) * progress);
    if (targetRaw < min(q0, qLimit) || targetRaw > max(q0, qLimit)) {
      enterFault(RANGE, F("goal_outside_limit")); return;
    }
    servo.WritePosEx(activeId, targetRaw, speedLimit, 10);
    if (servo.getLastError()) enterFault(COMM, F("goal_write_failed"));
  }
  if (state == SETTLING) {
    if (pos[activeId - 1] >= 0 && abs(pos[activeId - 1] - qTest) <= POSITION_TOLERANCE) {
      if (!settleStableSince) settleStableSince = nowMs;
      if (nowMs - settleStableSince >= 500) {
        state = DONE;
        Serial.println(F("OK done"));
      }
    } else {
      settleStableSince = 0;
    }
    if (nowMs - settleStartMs > SETTLE_TIMEOUT_MS) {
      enterFault(SETTLE_TIMEOUT, F("target_not_reached"));
    }
  }
}

void processCommand(char* line) {
  while (*line == ' ' || *line == '\t') ++line;
  if (!*line) return;
  if (line[0] == 'x' && line[1] == '\0') {
    enterIdle(); Serial.println(F("OK torque_off")); return;
  }
  if (line[0] == 'k' && line[1] == '\0') {
    lastHeartbeatMs = millis(); return;
  }
  if (line[0] == '?' && line[1] == '\0') {
    Serial.print(F("OK status st=")); Serial.print((int)state);
    Serial.print(F(" aid=")); Serial.print(activeId);
    Serial.print(F(" fault=")); Serial.println((int)faultCode); return;
  }
  if (line[0] == 'h' && line[1] == ' ') {
    int id, first, second, limit;
    if (sscanf(line + 2, "%d %d %d %d", &id, &first, &second, &limit) != 4 ||
        !beginManualHold(id, first, second, limit)) {
      enterIdle(); Serial.println(F("ERR h: invalid_or_not_at_manual_pose"));
    } else Serial.println(F("OK manual_hold"));
    return;
  }
  if (line[0] == 'p' && line[1] == ' ') {
    int goals[3], lows[3], highs[3], duration, torques[3], speed;
    int parsed = sscanf(
        line + 2, "%d %d %d %d %d %d %d %d %d %d %d %d %d %d",
        &goals[0], &goals[1], &goals[2],
        &lows[0], &highs[0], &lows[1], &highs[1], &lows[2], &highs[2],
        &duration, &torques[0], &torques[1], &torques[2], &speed);
    if (parsed != 14 ||
        !beginAutoPose(goals, lows, highs, duration, torques, speed)) {
      enterIdle(); Serial.println(F("ERR p: invalid_or_outside_safe_pose_range"));
    } else Serial.println(F("OK pose_running"));
    return;
  }
  if (line[0] == 'c' && line[1] == ' ') {
    int id, start, test, limit, first, second, duration, activeTorque, holdTorque, speed;
    if (sscanf(line + 2, "%d %d %d %d %d %d %d %d %d %d", &id, &start,
               &test, &limit, &first, &second, &duration, &activeTorque,
               &holdTorque, &speed) != 10 ||
        !configureTrial(id, start, test, limit, first, second, duration,
                        activeTorque, holdTorque, speed)) {
      enterIdle(); Serial.println(F("ERR c: invalid_or_not_at_manual_pose"));
    } else if (state == ARMED) Serial.println(F("OK configured_armed"));
    else Serial.println(F("OK configured"));
    return;
  }
  if (line[0] == 'a' && line[1] == '\0') {
    if (!armTrial()) { enterIdle(); Serial.println(F("ERR a: cannot_arm")); }
    else Serial.println(F("OK armed"));
    return;
  }
  if (line[0] == 'g' && line[1] == '\0') {
    if (state != ARMED || pos[activeId - 1] < 0 ||
        abs(pos[activeId - 1] - q0) > MANUAL_POSE_TOLERANCE) {
      enterIdle(); Serial.println(F("ERR g: cannot_start")); return;
    }
    // 人工起点允许存在小误差，但轨迹目标本身必须始终留在 q0..qLimit。
    // constrain 后首个位置命令会按 speedLimit 缓慢修正到安全边界，避免
    // “人工设姿通过、首帧目标却触发 goal_outside_limit”的矛盾。
    runStartRaw = constrain(pos[activeId - 1], min(q0, qLimit), max(q0, qLimit));
    runStartUs = micros();
    lastControlUs = runStartUs;
    state = RUNNING;
    Serial.println(F("OK running"));
    return;
  }
  Serial.println(F("ERR unknown_command"));
}

void handleSerial() {
  static char line[128];
  static uint8_t length = 0;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (length) { line[length] = '\0'; processCommand(line); length = 0; }
    } else if (length < sizeof(line) - 1) {
      line[length++] = c;
    } else {
      length = 0;
      enterIdle();
      Serial.println(F("ERR command_too_long"));
    }
  }
}

void setup() {
  Serial.begin(USB_BAUD);
  Serial1.begin(BUS_BAUD);
  Wire.begin();
  servo.pSerial = &Serial1;
  servo.IOTimeOut = 5;
  delay(300);
  Serial.println(F("Mglove three_dof_decoupling v8"));
  Serial.println(F("SAFE START: STS3032 nominal 7.4V; feedback 5.5-7.5V; all torque off"));
  for (int i = 0; i < 3; ++i) {
    found[i] = servo.Ping(IDS[i]) >= 0 && !servo.getLastError();
    if (found[i]) servo.EnableTorque(IDS[i], 0);
    Serial.print(F("INFO servo id=")); Serial.print(IDS[i]);
    Serial.print(F(" detected=")); Serial.println(found[i] ? 1 : 0);
  }
  torqueOff();
  sampleAs();
}

void loop() {
  handleSerial();
  uint32_t nowMs = millis();
  uint32_t nowUs = micros();
  if (activeState() && nowMs - lastHeartbeatMs > HEARTBEAT_TIMEOUT_MS) {
    enterFault(WATCHDOG, F("heartbeat_timeout"));
  }
  updateMotion(nowUs, nowMs);
  if (nowMs - lastTelemetryMs >= TELEMETRY_PERIOD_MS) {
    lastTelemetryMs = nowMs;
    bool good = feedbackAll();
    sampleAs();
    checkSafety(nowMs, good);
    printTelemetry(nowMs);
  }
  if (state == MANUAL_HOLD && nowMs - lastFreeRefreshMs >= 500) {
    lastFreeRefreshMs = nowMs;
    servo.EnableTorque(activeId, 0);
    if (servo.getLastError()) enterFault(COMM, F("manual_free_refresh_failed"));
  }
}
