/*
  RunControl.ino - MEBSTART Instant Drag-Launch + 8m Sprint + Speed-Adaptive 4-Stage Safe Brake
  + Zero-Latency Post-Run EEPROM Blackbox (Turquoise-Velox IZTECH v2.0)

  MEBSTART / Kumanda Behavior (optimized for simultaneous 2-robot drag launch):
    WAIT_IDLE (5V stable 50 ms) -> ARMED (LED0 blink, SW1/SW2 speed)
    -> Kumanda 1st press (0V stable 30 ms)
    -> IMMEDIATE RUN (ZERO 1s standstill pre-vacuum! All LEDs ON; wheels ramp 250 ms
       and suction turbine ramps 180 ms in parallel for instant drag-race reaction)
    -> AUTONOMOUS FINISH BRAKE (white zone confirmed after >= 180 ms; 5 frames past 900 ms
       or finish bar, 10 frames on short test strips; 1-sensor speck glitch tolerant):
         [Stage 0] Speed-adaptive clear coast (0 ms at >= 190 PWM; up to 60 ms at slow 2S speeds)
         [Stage 1] BRAKE_PRE_SHORT_MS (18 ms):  short-brake buffer (INH=1, 0 PWM) + 215 vacuum
         [Stage 2] Speed-scaled reverse brake:  soft ramp-in (15 ms) + plateau + taper + 215 vacuum
         [Stage 3] BRAKE_HOLD_TIME_MS (350 ms): coil short-brake (INH=1, 0 PWM) + 215 vacuum clamp
         [Stage 4] PERMANENT LOCKOUT (motors=0, turbine=0, INH=0, EEPROM blackbox flush)
    -> Referee Kumanda STOP (5V stable 80 ms, active in ALL phases including braking)
       or SW1+SW2 emergency -> active electromagnetic short-brake stop & permanent lockout.
*/

#if ENABLE_RUN_EEPROM_LOG
#ifdef __AVR__
#include <avr/eeprom.h>
#endif
extern byte maxSensorValues[TOTAL_SENSORS];
extern byte minSensorValues[TOTAL_SENSORS];
#endif

enum SprintPhase : byte {
  PHASE_SPRINT = 0,           // 8m straight-line sprint tracking
  PHASE_FINISH_CLEAR = 1,     // Stage 0: low-speed rear-bumper clearance coast (0 ms at >= 190 PWM)
  PHASE_FINISH_SHORT_PRE = 2, // Stage 1: electromagnetic short-brake buffer before reverse torque
  PHASE_FINISH_REV = 3,       // Stage 2: soft ramp-in + plateau + tapered reverse braking + max vacuum
  PHASE_FINISH_HOLD = 4,      // Stage 3: electromagnetic short-brake + max vacuum clamp
  PHASE_REMOTE_STOP = 5       // Active electromagnetic short-brake on referee STOP during sprint
};

// Run state
bool isRunning = false;
SprintPhase sprintPhase = PHASE_SPRINT;
uint8_t runStopReason = 0;    // 0=none, 1=remote, 2=buttons, 3=adc, 4=stall, 5=finishBrake, 6=noLineStart, 7=wideBar, 8=7sLimit, 9=remoteDuringBrake

// Timing (explicit 32-bit unsigned for identical wrap-around on AVR & 64-bit tests)
uint32_t previousLooptime_us = 0;
uint32_t startTime = 0;
uint32_t elapsedTime = 0;
uint32_t lastControlSampleUs = 0;
uint32_t controlDeltaUs = DERIVATIVE_REFERENCE_US;
uint32_t phaseStartTime = 0;
uint32_t stopHighSince = 0;
bool stopHighPending = false;
uint32_t wideBarStartMs = 0;
bool wideBarTimerActive = false;

// Sprint tracking & finish detection state
int previousError = 0;
int filteredDeltaError = 0;
int16_t derivErrHist[DERIV_WINDOW_FRAMES];
uint16_t derivDtHistUs[DERIV_WINDOW_FRAMES];
uint32_t derivDtSumUs = (uint32_t)DERIV_WINDOW_FRAMES * DERIVATIVE_REFERENCE_US;
byte derivHistIdx = 0;
byte centerCalmFrames = 0;
uint16_t lastLinePos = LINE_CENTER_POSITION;
bool hasSeenLine = false;
bool resetDerivativeNext = true;
bool wideBarHold = false;
byte wideBarEdgeFrames = 0;
bool sawFinishBarCandidate = false;
bool finishBarPreShortActive = false;
uint32_t finishBarPreShortStartMs = 0;
byte cleanNarrowFrames = 0;
byte allWhiteConfirmCount = 0;
int8_t edgeLostDir = 0;       // -1=lost left (S0..S2), +1=lost right (S13..S15), 0=none
uint32_t edgeLostStartMs = 0;

// Dynamic cruise vacuum & finish spool-up kick state (iztech-dinamik)
int dynImpellerPWM = 0;
bool dynLowVacActive = false;
uint32_t dynLowVacStartMs = 0;
int dynLowVacStartPWM = 0;
int brakeEntryImpPWM = IMPELLER_BRAKE_PWM;
bool brakeEntryImpCaptured = false;
bool brakeKickActive = false;
uint32_t brakeKickStartMs = 0;

// Speed-adaptive finish brake profile snapshot (computed at finish entry)
uint32_t brakeClearDelayMs = 0;
uint32_t brakePreShortMs = 0;
int brakeReverseStartPWM = 0;
int brakeReversePeakPWM = 0;
uint32_t brakeReverseRampInMs = 0;
uint32_t brakeReverseHoldMs = 0;
uint32_t brakeReverseTotalMs = 0;

// PWM
int velocityPWM = BASE_VELOCITY_PWM;
int velPWMDecrement = 0;
int impPWMDecrement = 0;
int outputPWML = 0;
int outputPWMR = 0;
int outputPWMImp = 0;

// Compile-time fixed-point PD gains (zero runtime float!)
static const int32_t KP_MILLI = (int32_t)(KP * 1000.0f + 0.5f);
static const int32_t KD_MILLI = (int32_t)(KD * 1000.0f + 0.5f);

#if ENABLE_RUN_EEPROM_LOG
// Compact 6-byte flight record stored in RAM ring during RUN (ZERO EEPROM writes during RUN!)
// and flushed chronologically to EEPROM inside disableRobot() once motors & turbine are OFF.
// EEPROM Layout (ATLS v1 Mode 5 - compatible with iztech/ReadLog.ps1 & velox-dashboard):
//   0..11   : ATLS v1 header (magic='ATLS', ver=1, mode=5, count, recLen=6, flags, periodMs=25, stopReason)
//   12..851 : chronological 6-byte records (up to RUN_LOG_CAPACITY = 140)
//   960..985: VLX1 trailer ('VLX1', velPWM, kp/10, kd/10, wrappedFlag, 16x cal contrast bytes, 0xA5, fwRev=210)
struct RunLogRecord {
  uint8_t dtMs;
  uint8_t maskLo;
  uint8_t maskHi;
  uint8_t stateByte;  // bits 0..2: sprintPhase, bits 3..5: subPat (0=BLK,1=LINE,2=WIDE,3=SPK,4=BRK), bits 6..7: flags
  int8_t pwmLDiv2;
  int8_t pwmRDiv2;
};

static RunLogRecord runLogRing[RUN_LOG_CAPACITY];
static uint8_t runLogHead = 0;
static uint8_t runLogCount = 0;
static bool runLogWrapped = false;
static uint32_t runLogLastMs = 0;
static uint8_t runLogLastPhase = 255;
static uint8_t runLogLastSub = 255;
static bool runLogFlushed = false;

// Power / driver-sense X-ray snapshots (ADC6 & ADC7 at IDLE, PRE_SH, REV_25, REV_PK, HOLD + brake min/max)
// Flushed into EEPROM bytes 986..1001 after lockout (ZERO overhead during PHASE_SPRINT!)
static uint8_t adc6Snap[5] = {0, 0, 0, 0, 0};
static uint8_t adc7Snap[5] = {0, 0, 0, 0, 0};
static uint8_t adc6BrkMin = 255;
static uint8_t adc6BrkMax = 0;
static uint8_t adc7BrkMin = 255;
static uint8_t adc7BrkMax = 0;
static uint8_t adcSnapCapturedMask = 0;
static uint32_t lastAdcBrkSampleMs = 0;

static inline void eePut(uint16_t addr, uint8_t val) {
  eeprom_update_byte((uint8_t *)(uintptr_t)addr, val);
}

static void resetRunFlightLog() {
  runLogHead = 0;
  runLogCount = 0;
  runLogWrapped = false;
  runLogLastMs = 0;
  runLogLastPhase = 255;
  runLogLastSub = 255;
  runLogFlushed = false;
  for (byte i = 0; i < 5; i++) {
    adc6Snap[i] = 0;
    adc7Snap[i] = 0;
  }
  adc6BrkMin = 255;
  adc6BrkMax = 0;
  adc7BrkMin = 255;
  adc7BrkMax = 0;
  adcSnapCapturedMask = 0;
  lastAdcBrkSampleMs = 0;
}

static void samplePowerAdcSnapshot(byte slot, bool updateBrakeMinMax) {
  if (sensorReadFault) return;
  readOtherADCs();
  if (sensorReadFault) return;
  if (slot < 5 && (adcSnapCapturedMask & (uint8_t)(1U << slot)) == 0U) {
    adc6Snap[slot] = ADC6_value;
    adc7Snap[slot] = ADC7_value;
    adcSnapCapturedMask |= (uint8_t)(1U << slot);
  }
  if (updateBrakeMinMax) {
    if (ADC6_value < adc6BrkMin) adc6BrkMin = ADC6_value;
    if (ADC6_value > adc6BrkMax) adc6BrkMax = ADC6_value;
    if (ADC7_value < adc7BrkMin) adc7BrkMin = ADC7_value;
    if (ADC7_value > adc7BrkMax) adc7BrkMax = ADC7_value;
  }
}

static uint16_t buildActiveSensorMask() {
  uint16_t mask = 0;
  for (byte i = 0; i < TOTAL_SENSORS; i++) {
    if (sensorValues[i] > 0) mask |= (uint16_t)(1U << i);
  }
  return mask;
}

static void recordRunFlightSample(uint16_t sensorMask, uint8_t phase, uint8_t subPat, uint8_t flags,
                                  int pwmL, int pwmR, bool forceRecord) {
  const uint32_t dt = (runLogCount == 0 && !runLogWrapped) ? 0UL : (uint32_t)(currentTime - runLogLastMs);
  const bool phaseChanged = (phase != runLogLastPhase);
  const bool subChanged = (subPat != runLogLastSub) && (dt >= RUN_LOG_MIN_EVENT_MS);
  const bool shouldLog = forceRecord ||
                         (runLogCount == 0 && !runLogWrapped) ||
                         phaseChanged ||
                         subChanged ||
                         (dt >= RUN_LOG_HEARTBEAT_MS);
  if (!shouldLog) return;

  RunLogRecord &rec = runLogRing[runLogHead];
  rec.dtMs = (dt > 255UL) ? 255 : (uint8_t)dt;
  rec.maskLo = (uint8_t)(sensorMask & 0xFFU);
  rec.maskHi = (uint8_t)((sensorMask >> 8) & 0xFFU);
  rec.stateByte = (uint8_t)((phase & 0x07U) | ((subPat & 0x07U) << 3) | ((flags & 0x03U) << 6));
  int l2 = pwmL / 2;
  int r2 = pwmR / 2;
  if (l2 > 127) l2 = 127; else if (l2 < -128) l2 = -128;
  if (r2 > 127) r2 = 127; else if (r2 < -128) r2 = -128;
  rec.pwmLDiv2 = (int8_t)l2;
  rec.pwmRDiv2 = (int8_t)r2;

  runLogHead++;
  if (runLogHead >= RUN_LOG_CAPACITY) {
    runLogHead = 0;
    runLogWrapped = true;
  }
  if (runLogCount < RUN_LOG_CAPACITY) runLogCount++;
  runLogLastMs = currentTime;
  runLogLastPhase = phase;
  runLogLastSub = subPat;
}

void flushRunFlightLogToEEPROM() {
  if (runLogFlushed || runLogCount == 0) return;
  runLogFlushed = true;

  // LED2 solid ON while saving flight log to EEPROM (motors & turbine are already OFF!)
  setLED_2(1);

  eePut(0, 'A');
  eePut(1, 'T');
  eePut(2, 'L');
  eePut(3, 'S');
  eePut(4, 1);
  eePut(5, 5);
  eePut(6, 0);
  eePut(7, (uint8_t)sizeof(RunLogRecord));
  eePut(8, (uint8_t)((invertSensorReads ? 1U : 0U) | ((runStopReason & 0x0FU) << 1)));
  eePut(9, (uint8_t)(RUN_LOG_HEARTBEAT_MS & 0xFFU));
  eePut(10, (uint8_t)((RUN_LOG_HEARTBEAT_MS >> 8) & 0xFFU));
  eePut(11, runStopReason);

  eePut(960, 'V');
  eePut(961, 'L');
  eePut(962, 'X');
  eePut(963, '1');
  eePut(964, (uint8_t)velocityPWM);
  eePut(965, (uint8_t)((KP_MILLI + 5L) / 10L));
  eePut(966, (uint8_t)((KD_MILLI + 5L) / 10L));
  eePut(967, runLogWrapped ? 1 : 0);
  for (uint8_t i = 0; i < TOTAL_SENSORS; i++) {
    const int c = (int)maxSensorValues[i] - (int)minSensorValues[i];
    eePut((uint16_t)(968U + i), (c > 0) ? (uint8_t)c : 0);
  }
  eePut(984, 0xA5);
  eePut(985, (uint8_t)VELOX_FW_REV);
  // Extended ADC6/ADC7 power & braking telemetry block (bytes 986..1001)
  eePut(986, 0x5A);
  for (uint8_t i = 0; i < 5; i++) {
    eePut((uint16_t)(987U + i), adc6Snap[i]);
    eePut((uint16_t)(992U + i), adc7Snap[i]);
  }
  eePut(997, (adc6BrkMin <= adc6BrkMax) ? adc6BrkMin : 0);
  eePut(998, adc6BrkMax);
  eePut(999, (adc7BrkMin <= adc7BrkMax) ? adc7BrkMin : 0);
  eePut(1000, adc7BrkMax);
  eePut(1001, (brakePreShortMs > 255UL) ? 255 : (uint8_t)brakePreShortMs);

  const uint8_t startIdx = runLogWrapped ? runLogHead : 0;
  for (uint8_t k = 0; k < runLogCount; k++) {
    uint8_t idx = (uint8_t)(startIdx + k);
    if (idx >= RUN_LOG_CAPACITY) idx = (uint8_t)(idx - RUN_LOG_CAPACITY);
    const RunLogRecord &r = runLogRing[idx];
    const uint16_t baseAddr = (uint16_t)(12U + (uint16_t)k * (uint16_t)sizeof(RunLogRecord));
    eePut((uint16_t)(baseAddr + 0U), r.dtMs);
    eePut((uint16_t)(baseAddr + 1U), r.maskLo);
    eePut((uint16_t)(baseAddr + 2U), r.maskHi);
    eePut((uint16_t)(baseAddr + 3U), r.stateByte);
    eePut((uint16_t)(baseAddr + 4U), (uint8_t)r.pwmLDiv2);
    eePut((uint16_t)(baseAddr + 5U), (uint8_t)r.pwmRDiv2);
    if (((k + 1U) & 0x0FU) == 0U) {
      eePut(6, (uint8_t)(k + 1U));
    }
  }
  eePut(6, runLogCount);
  setLED_2(0);
}
#endif

void writeControlOutputs() {
  if (outputPWML > CONTROL_MAX_PWM_FORWARD) outputPWML = CONTROL_MAX_PWM_FORWARD;
  else if (outputPWML < CONTROL_MAX_PWM_BACKWARD) outputPWML = CONTROL_MAX_PWM_BACKWARD;

  if (outputPWMR > CONTROL_MAX_PWM_FORWARD) outputPWMR = CONTROL_MAX_PWM_FORWARD;
  else if (outputPWMR < CONTROL_MAX_PWM_BACKWARD) outputPWMR = CONTROL_MAX_PWM_BACKWARD;

  setPWM_MotorL(outputPWML);
  setPWM_MotorR(outputPWMR);
  setPWM_Impeller(outputPWMImp);
}

void runInit() {
  if (velocityPWM < MIN_VELOCITY_PWM) velocityPWM = MIN_VELOCITY_PWM;
  else if (velocityPWM > MAX_VELOCITY_PWM) velocityPWM = MAX_VELOCITY_PWM;

  setPWM_MotorL(0);
  setPWM_MotorR(0);
  enableMotorDrivers();

  resetAmbientLightTracker();

  sprintPhase = PHASE_SPRINT;
  runStopReason = 0;
  previousError = 0;
  filteredDeltaError = 0;
  for (byte i = 0; i < DERIV_WINDOW_FRAMES; i++) {
    derivErrHist[i] = 0;
    derivDtHistUs[i] = (uint16_t)DERIVATIVE_REFERENCE_US;
  }
  derivDtSumUs = (uint32_t)DERIV_WINDOW_FRAMES * DERIVATIVE_REFERENCE_US;
  derivHistIdx = 0;
  centerCalmFrames = 0;
  lastLinePos = LINE_CENTER_POSITION;
  hasSeenLine = false;
  resetDerivativeNext = true;
  wideBarHold = false;
  wideBarEdgeFrames = 0;
  wideBarTimerActive = false;
  wideBarStartMs = 0;
  sawFinishBarCandidate = false;
  finishBarPreShortActive = false;
  finishBarPreShortStartMs = 0;
  cleanNarrowFrames = 0;
  allWhiteConfirmCount = 0;
  edgeLostDir = 0;
  edgeLostStartMs = 0;
  brakeClearDelayMs = 0;
  brakePreShortMs = 0;
  brakeReverseStartPWM = 0;
  brakeReversePeakPWM = 0;
  brakeReverseRampInMs = 0;
  brakeReverseHoldMs = 0;
  brakeReverseTotalMs = 0;

  outputPWML = 0;
  outputPWMR = 0;
  outputPWMImp = 0;
  const int launchFloor = (velocityPWM > RUN_LAUNCH_MIN_PWM) ? RUN_LAUNCH_MIN_PWM : velocityPWM;
  velPWMDecrement = velocityPWM - launchFloor;
  const int impFloor = (IMPELLER_RUN_PWM > IMPELLER_LAUNCH_MIN_PWM)
                           ? IMPELLER_LAUNCH_MIN_PWM
                           : IMPELLER_RUN_PWM;
  impPWMDecrement = IMPELLER_RUN_PWM - impFloor;
  dynImpellerPWM = impFloor;
  dynLowVacActive = false;
  dynLowVacStartMs = 0;
  dynLowVacStartPWM = IMPELLER_RUN_PWM;
  brakeEntryImpPWM = IMPELLER_BRAKE_PWM;
  brakeEntryImpCaptured = false;
  brakeKickActive = false;
  brakeKickStartMs = 0;

  stopHighPending = false;
  stopHighSince = 0;

  isRunning = true;
#if ENABLE_RUN_EEPROM_LOG
  resetRunFlightLog();
  samplePowerAdcSnapshot(0, false);  // Slot 0: IDLE baseline (motors=0, impeller=0)
#endif

  elapsedTime = 0;
  startTime = millis();
  currentTime = startTime;
  phaseStartTime = startTime;

  previousLooptime_us = micros();
  lastControlSampleUs = previousLooptime_us;
  controlDeltaUs = DERIVATIVE_REFERENCE_US;

  setPWM_Impeller(0);
}

void updateVelocityLaunchRamp() {
  if (sprintPhase == PHASE_SPRINT && velPWMDecrement > 0) {
    if (elapsedTime >= RUN_VELOCITY_RAMP_TIME_MS) {
      velPWMDecrement = 0;
    } else {
      const int launchFloor = (velocityPWM > RUN_LAUNCH_MIN_PWM) ? RUN_LAUNCH_MIN_PWM : velocityPWM;
      const int rampSpan = velocityPWM - launchFloor;
      velPWMDecrement = rampSpan -
                        (int)(((uint32_t)rampSpan * elapsedTime) / RUN_VELOCITY_RAMP_TIME_MS);
    }
  }

  if (sprintPhase == PHASE_SPRINT && impPWMDecrement > 0) {
    if (elapsedTime >= RUN_IMPELLER_RAMP_TIME_MS) {
      impPWMDecrement = 0;
    } else {
      const int impFloor = (IMPELLER_RUN_PWM > IMPELLER_LAUNCH_MIN_PWM)
                               ? IMPELLER_LAUNCH_MIN_PWM
                               : IMPELLER_RUN_PWM;
      const int impSpan = IMPELLER_RUN_PWM - impFloor;
      impPWMDecrement = impSpan -
                        (int)(((uint32_t)impSpan * elapsedTime) / RUN_IMPELLER_RAMP_TIME_MS);
    }
  }
}

// Returns current brake impeller PWM: brief high-authority spool-up kick (235 PWM for 45 ms on 2S)
// when snapping from low-drag cruise vacuum, then settles cleanly to sustained IMPELLER_BRAKE_PWM (215).
int currentBrakeImpellerPWM() {
  if (brakeKickActive) {
    if ((uint32_t)(currentTime - brakeKickStartMs) < IMPELLER_BRAKE_KICK_MS) {
      return IMPELLER_BRAKE_KICK_PWM;
    }
    brakeKickActive = false;
  }
  return IMPELLER_BRAKE_PWM;
}

void triggerBrakeImpellerSpoolUp() {
  if (!brakeEntryImpCaptured) {
    brakeEntryImpPWM = outputPWMImp;
    brakeEntryImpCaptured = true;
    const int impDeficit =
        (IMPELLER_BRAKE_PWM > brakeEntryImpPWM) ? (IMPELLER_BRAKE_PWM - brakeEntryImpPWM) : 0;
    if (impDeficit >= 30 && IMPELLER_BRAKE_KICK_MS > 0UL &&
        IMPELLER_BRAKE_KICK_PWM > IMPELLER_BRAKE_PWM) {
      brakeKickActive = true;
      brakeKickStartMs = currentTime;
    } else {
      brakeKickActive = false;
    }
  }
  dynLowVacActive = false;
  dynImpellerPWM = IMPELLER_BRAKE_PWM;
  outputPWMImp = currentBrakeImpellerPWM();
  setPWM_Impeller(outputPWMImp);
}

void requestStop(bool immediate) {
  if (immediate || outputPWML < 0 || outputPWMR < 0 || sprintPhase != PHASE_SPRINT) {
    isRunning = false;
    outputPWML = 0;
    outputPWMR = 0;
    outputPWMImp = 0;
    brakeKickActive = false;
    writeControlOutputs();
    disableMotorDrivers();
    setLEDS(0);
#if ENABLE_RUN_EEPROM_LOG
    recordRunFlightSample(0U, 6U, 4U, 0U, 0, 0, true);
#endif
    return;
  }

  sprintPhase = PHASE_REMOTE_STOP;
  phaseStartTime = currentTime;
  outputPWML = 0;
  outputPWMR = 0;
  triggerBrakeImpellerSpoolUp();
  engageShortBrake();
  setLED_0(0);
  setLED_1(0);
  setLED_2(1);
#if ENABLE_RUN_EEPROM_LOG
  recordRunFlightSample(0U, (uint8_t)sprintPhase, 4U, 0U, 0, 0, true);
#endif
}

void enterAutonomousFinishBrake() {
  // Capture entry vacuum level BEFORE spool-up kick (if not already captured at Finish Bar!)
  triggerBrakeImpellerSpoolUp();

  // Compute actual-speed-scaled clearance delay, reverse peak, and reverse duration so low-speed
  // 2S runs clear the finish bar with zero rollback while 230..250 PWM 3S sprints stop inside 1m.
  int currentBase = velocityPWM - velPWMDecrement;
  if (currentBase < 0) currentBase = 0;

  // Stage 0 rear-bumper clearance delay (battery-profile calibrated via BATTERY_CELLS):
  // On 3S (default): 40 ms @ 100 PWM -> 0 ms @ >= 150 PWM (ZERO wasted forward coast at 3S speeds!).
  const int32_t clearSpanPwm = (int32_t)(FINISH_CLEAR_AT_HIGH_PWM - FINISH_CLEAR_AT_LOW_PWM);
  int32_t clearMs = (int32_t)FINISH_CLEAR_AT_LOW_MS -
                    (((int32_t)(FINISH_CLEAR_AT_LOW_MS - FINISH_CLEAR_AT_HIGH_MS) *
                      (int32_t)(currentBase - FINISH_CLEAR_AT_LOW_PWM)) /
                     ((clearSpanPwm > 0L) ? clearSpanPwm : 1L));
  if (clearMs < 0L) clearMs = 0L;
  if (clearMs > (int32_t)FINISH_CLEAR_MAX_MS) clearMs = (int32_t)FINISH_CLEAR_MAX_MS;
  brakeClearDelayMs = (uint32_t)clearMs;

  // Speed-adaptive Stage 1 short-brake & Stage 2 Back-EMF-matched progressive reverse brake:
  const uint32_t baseU = (uint32_t)currentBase;
  const uint32_t refU = (uint32_t)BRAKE_REF_VELOCITY_PWM;
#if BATTERY_CELLS == 3
  // Motor-Safe Back-EMF-Matched Progressive 3S Brake with Dynamic-Vacuum Spool-Up Compensation:
  int32_t impDeficit = (IMPELLER_BRAKE_PWM > brakeEntryImpPWM)
                           ? (int32_t)(IMPELLER_BRAKE_PWM - brakeEntryImpPWM)
                           : 0L;
  const int32_t maxDeficit = (IMPELLER_BRAKE_PWM > IMPELLER_CRUISE_PWM)
                                 ? (int32_t)(IMPELLER_BRAKE_PWM - IMPELLER_CRUISE_PWM)
                                 : 1L;
  if (impDeficit > maxDeficit) impDeficit = maxDeficit;

  int32_t startScaled =
      ((int32_t)BRAKE_REVERSE_START_PWM * (int32_t)currentBase) / (int32_t)BRAKE_REF_VELOCITY_PWM;
  if (startScaled < 45L) startScaled = 45L;
  if (startScaled > BRAKE_REVERSE_START_MAX) startScaled = BRAKE_REVERSE_START_MAX;
  if (currentBase > BRAKE_START_DROP_ABOVE_PWM) {
    const int32_t drop =
        ((int32_t)(currentBase - BRAKE_START_DROP_ABOVE_PWM) * (int32_t)BRAKE_START_DROP_SLOPE_PCT) /
        100L;
    startScaled -= drop;
    if (startScaled < 95L) startScaled = 95L;
  }
  if (impDeficit > 0L) {
    const int32_t startTrim = ((int32_t)BRAKE_DYN_VAC_START_TRIM * impDeficit) / maxDeficit;
    startScaled -= startTrim;
    if (startScaled < 45L) startScaled = 45L;
  }
  if (startScaled > -CONTROL_MAX_PWM_BACKWARD) startScaled = -CONTROL_MAX_PWM_BACKWARD;
  brakeReverseStartPWM = (int)startScaled;

  int32_t endScaled =
      ((int32_t)BRAKE_REVERSE_PWM * (int32_t)currentBase) / (int32_t)BRAKE_REF_VELOCITY_PWM;
  if (endScaled < 55L) endScaled = 55L;
  if (endScaled > -CONTROL_MAX_PWM_BACKWARD) endScaled = -CONTROL_MAX_PWM_BACKWARD;
  if (endScaled < startScaled) endScaled = startScaled;
  brakeReversePeakPWM = (int)endScaled;

  brakePreShortMs = (baseU <= refU)
                        ? BRAKE_PRE_SHORT_MS
                        : (BRAKE_PRE_SHORT_MS + (((baseU - refU) * BRAKE_PRE_SHORT_SLOPE_PCT) / 100UL));
  // Credit electromagnetic short-brake time ALREADY completed across the Finish Bar + confirm frames!
  if (finishBarPreShortActive) {
    const uint32_t preDoneMs = (uint32_t)(currentTime - finishBarPreShortStartMs);
    if (brakePreShortMs > preDoneMs) {
      brakePreShortMs -= preDoneMs;
    } else {
      brakePreShortMs = 0UL;
    }
#if ENABLE_RUN_EEPROM_LOG
    if (brakePreShortMs == 0UL && (adcSnapCapturedMask & (1U << 1)) == 0U) {
      samplePowerAdcSnapshot(1, true);
      lastAdcBrkSampleMs = currentTime;
    }
#endif
  }
  finishBarPreShortActive = false;
  brakeReverseRampInMs = (baseU <= refU)
                             ? BRAKE_REVERSE_RAMP_IN_MS
                             : (BRAKE_REVERSE_RAMP_IN_MS + (((baseU - refU) * BRAKE_RAMP_IN_SLOPE_PCT) / 100UL));
  if (impDeficit > 0L) {
    brakeReverseRampInMs +=
        ((uint32_t)BRAKE_DYN_VAC_RAMP_ADD_MS * (uint32_t)impDeficit) / (uint32_t)maxDeficit;
  }
  uint32_t taperMs;
  if (baseU <= refU) {
    const uint32_t scalePct = (uint32_t)BRAKE_REVERSE_MIN_SCALE_PCT +
                              ((baseU * (100UL - (uint32_t)BRAKE_REVERSE_MIN_SCALE_PCT)) / refU);
    brakeReverseHoldMs = ((uint32_t)BRAKE_REVERSE_HOLD_MS * scalePct) / 100UL;
    taperMs = ((uint32_t)BRAKE_REVERSE_TAPER_MS * scalePct) / 100UL;
  } else {
    brakeReverseHoldMs =
        BRAKE_REVERSE_HOLD_MS + (((baseU - refU) * BRAKE_HOLD_SLOPE_PCT) / 100UL);
    taperMs =
        BRAKE_REVERSE_TAPER_MS + (((baseU - refU) * BRAKE_TAPER_SLOPE_PCT) / 100UL);
  }
  if (impDeficit > 0L) {
    const uint32_t holdFullDef =
        (baseU <= refU)
            ? (((uint32_t)BRAKE_DYN_VAC_HOLD_BASE_MS * baseU) / refU)
            : (BRAKE_DYN_VAC_HOLD_BASE_MS +
               (((baseU - refU) * BRAKE_DYN_VAC_HOLD_SLOPE_PCT) / 100UL));
    brakeReverseHoldMs += (holdFullDef * (uint32_t)impDeficit) / (uint32_t)maxDeficit;
  }
  if (brakeReverseHoldMs < 30UL) brakeReverseHoldMs = 30UL;
  if (taperMs < 12UL) taperMs = 12UL;
  brakeReverseTotalMs = brakeReverseRampInMs + brakeReverseHoldMs + taperMs;
#else
  // 6-log proven 2S kinetic-energy (v^2) duration scaling: (currentBase / 210)^2 * 100%
  int32_t scaled = ((int32_t)BRAKE_REVERSE_PWM * (int32_t)currentBase) / (int32_t)BRAKE_REF_VELOCITY_PWM;
  if (scaled < 45L) scaled = 45L;
  if (scaled > -CONTROL_MAX_PWM_BACKWARD) scaled = -CONTROL_MAX_PWM_BACKWARD;
  brakeReverseStartPWM = (int)scaled;
  brakeReversePeakPWM = (int)scaled;
  brakePreShortMs = BRAKE_PRE_SHORT_MS;
  brakeReverseRampInMs = BRAKE_REVERSE_RAMP_IN_MS;
  uint32_t scalePct = (baseU * baseU * 100UL) / (refU * refU);
  if (scalePct < BRAKE_REVERSE_MIN_SCALE_PCT) scalePct = BRAKE_REVERSE_MIN_SCALE_PCT;
  if (scalePct > BRAKE_REVERSE_MAX_SCALE_PCT) scalePct = BRAKE_REVERSE_MAX_SCALE_PCT;
  brakeReverseHoldMs = ((uint32_t)BRAKE_REVERSE_HOLD_MS * scalePct) / 100UL;
  const uint32_t taperMs = ((uint32_t)BRAKE_REVERSE_TAPER_MS * scalePct) / 100UL;
  brakeReverseTotalMs = brakeReverseRampInMs + brakeReverseHoldMs + taperMs;
#endif

  // Visual cue: LED2 ON during active braking
  setLED_0(0);
  setLED_1(0);
  setLED_2(1);

  phaseStartTime = currentTime;
  if (brakeClearDelayMs > 0UL) {
    sprintPhase = PHASE_FINISH_CLEAR;
  } else if (brakePreShortMs > 0UL) {
    sprintPhase = PHASE_FINISH_SHORT_PRE;
  } else if (brakeReverseTotalMs > 0UL) {
    sprintPhase = PHASE_FINISH_REV;
  } else {
    sprintPhase = PHASE_FINISH_HOLD;
  }
}

void updateFinishBrakeSequence() {
  const uint32_t phaseDt = currentTime - phaseStartTime;

  if (sprintPhase == PHASE_FINISH_CLEAR) {
    // Stage 0: Low-speed rear-bumper clearance coast (skipped automatically at >= 120 PWM on 3S!)
    if (phaseDt >= brakeClearDelayMs) {
      phaseStartTime = currentTime;
      if (brakePreShortMs > 0UL) sprintPhase = PHASE_FINISH_SHORT_PRE;
      else if (brakeReverseTotalMs > 0UL) sprintPhase = PHASE_FINISH_REV;
      else sprintPhase = PHASE_FINISH_HOLD;
    } else {
      int coastPWM = velocityPWM - velPWMDecrement;
      if (coastPWM < 0) coastPWM = 0;
      outputPWML = coastPWM;
      outputPWMR = coastPWM;
      outputPWMImp = currentBrakeImpellerPWM();
      writeControlOutputs();
#if ENABLE_RUN_EEPROM_LOG
      recordRunFlightSample(0U, (uint8_t)sprintPhase, 4U, 0U, outputPWML, outputPWMR, false);
#endif
      return;
    }
  }

  if (sprintPhase == PHASE_FINISH_SHORT_PRE) {
    // Stage 1: Speed-adaptive electromagnetic short-brake (INH=1, 0 PWM) + brake vacuum!
    const uint32_t preDt = currentTime - phaseStartTime;
    if (preDt >= brakePreShortMs) {
      phaseStartTime = currentTime;
      sprintPhase = (brakeReverseTotalMs > 0UL) ? PHASE_FINISH_REV : PHASE_FINISH_HOLD;
    } else {
      outputPWML = 0;
      outputPWMR = 0;
      outputPWMImp = currentBrakeImpellerPWM();
      engageShortBrake();
      setPWM_Impeller(outputPWMImp);
#if ENABLE_RUN_EEPROM_LOG
      if ((adcSnapCapturedMask & (1U << 1)) == 0U && preDt >= 1UL) {
        samplePowerAdcSnapshot(1, true);  // Slot 1: PRE_SH (short-brake, 0A battery motor draw)
        lastAdcBrkSampleMs = currentTime;
      }
      recordRunFlightSample(0U, (uint8_t)sprintPhase, 4U, 0U, 0, 0, false);
#endif
      return;
    }
  }

  if (sprintPhase == PHASE_FINISH_REV) {
    const uint32_t revDt = currentTime - phaseStartTime;
    if (revDt >= brakeReverseTotalMs) {
      phaseStartTime = currentTime;
      sprintPhase = PHASE_FINISH_HOLD;
    } else {
      // Stage 2 (Back-EMF-matched entry ramp + progressive rise + crisp zero-recoil taper):
      int revMag = 0;
      const uint32_t plateauEnd = brakeReverseRampInMs + brakeReverseHoldMs;
      if (brakeReverseRampInMs > 0UL && revDt < brakeReverseRampInMs) {
        revMag = (int)(((uint32_t)brakeReverseStartPWM * (revDt + 1UL)) / brakeReverseRampInMs);
      } else if (revDt < plateauEnd) {
        if (brakeReversePeakPWM > brakeReverseStartPWM && brakeReverseHoldMs > 0UL) {
          const uint32_t progDt = revDt - brakeReverseRampInMs;
          const uint32_t delta = (uint32_t)(brakeReversePeakPWM - brakeReverseStartPWM);
          revMag = brakeReverseStartPWM + (int)((delta * progDt) / brakeReverseHoldMs);
        } else {
          revMag = brakeReversePeakPWM;
        }
      } else {
        const uint32_t taperSpan =
            (brakeReverseTotalMs > plateauEnd) ? (brakeReverseTotalMs - plateauEnd) : 1UL;
        const uint32_t remain = brakeReverseTotalMs - revDt;
        revMag = (int)(((uint32_t)brakeReversePeakPWM * remain) / taperSpan);
      }
      if (revMag > brakeReversePeakPWM) revMag = brakeReversePeakPWM;
      const int revCmd = -revMag;
      outputPWML = revCmd;
      outputPWMR = revCmd;
      outputPWMImp = currentBrakeImpellerPWM();
      writeControlOutputs();
#if ENABLE_RUN_EEPROM_LOG
      if (revDt >= 25UL && (adcSnapCapturedMask & (1U << 2)) == 0U) {
        samplePowerAdcSnapshot(2, true);  // Slot 2: REV early (~25 ms into reverse plateau)
        lastAdcBrkSampleMs = currentTime;
      } else if (revDt >= 85UL && (adcSnapCapturedMask & (1U << 3)) == 0U) {
        samplePowerAdcSnapshot(3, true);  // Slot 3: REV late plateau (~85 ms)
        lastAdcBrkSampleMs = currentTime;
      } else if ((uint32_t)(currentTime - lastAdcBrkSampleMs) >= 25UL) {
        samplePowerAdcSnapshot(255, true);
        lastAdcBrkSampleMs = currentTime;
      }
      recordRunFlightSample(0U, (uint8_t)sprintPhase, 4U, 0U, outputPWML, outputPWMR, false);
#endif
      return;
    }
  }

  if (sprintPhase == PHASE_FINISH_HOLD) {
    // Stage 3: Electromagnetic coil short-brake (INH=1, L=0, R=0) + max vacuum clamp!
    const uint32_t holdDt = currentTime - phaseStartTime;
    if (holdDt >= BRAKE_HOLD_TIME_MS) {
      // Stage 4: Robot is dead stopped inside 1m zone -> cut power & permanent lockout!
      requestStop(true);
      return;
    }
    outputPWML = 0;
    outputPWMR = 0;
    outputPWMImp = currentBrakeImpellerPWM();
    engageShortBrake();
    setPWM_Impeller(outputPWMImp);
#if ENABLE_RUN_EEPROM_LOG
    if (holdDt >= 30UL && (adcSnapCapturedMask & (1U << 4)) == 0U) {
      samplePowerAdcSnapshot(4, true);  // Slot 4: HOLD steady short-brake + 215 vacuum
      lastAdcBrkSampleMs = currentTime;
    }
    recordRunFlightSample(0U, (uint8_t)sprintPhase, 4U, 0U, 0, 0, false);
#endif
    return;
  }
}

void updateRemoteStopOutputs() {
  const uint32_t dt = currentTime - phaseStartTime;
  if (!isRunning || dt >= STOP_BRAKE_TIME_MS) {
    requestStop(true);
    return;
  }
  outputPWML = 0;
  outputPWMR = 0;
  outputPWMImp = currentBrakeImpellerPWM();
  engageShortBrake();
  setPWM_Impeller(outputPWMImp);
#if ENABLE_RUN_EEPROM_LOG
  recordRunFlightSample(0U, (uint8_t)sprintPhase, 4U, 0U, 0, 0, false);
#endif
}

void updatePeriod() {
  if (!isRunning) return;

  // Hard thermal/runaway safety limit for 3S protection
  if (elapsedTime >= MAX_RUN_SAFETY_MS) {
    runStopReason = 8;
    requestStop(true);
    return;
  }

  if (sprintPhase == PHASE_REMOTE_STOP) {
    updateRemoteStopOutputs();
    return;
  }

  if (sprintPhase == PHASE_FINISH_CLEAR ||
      sprintPhase == PHASE_FINISH_SHORT_PRE ||
      sprintPhase == PHASE_FINISH_REV ||
      sprintPhase == PHASE_FINISH_HOLD) {
    updateFinishBrakeSequence();
    return;
  }

  // ==================== PHASE_SPRINT (8m Straight Drag) ====================
  updateVelocityLaunchRamp();

  readCalibratedSensors();
  if (sensorReadFault) {
    runStopReason = 3;
    requestStop(true);
    return;
  }

  const uint32_t sampleUs = micros();
  controlDeltaUs = sampleUs - lastControlSampleUs;
  lastControlSampleUs = sampleUs;
  if (controlDeltaUs == 0) controlDeltaUs = CONTROL_LOOP_PERIOD_US;
  if (controlDeltaUs >= CONTROL_STALL_STOP_US) {
    runStopReason = 4;
    requestStop(true);
    return;
  }

  int base = velocityPWM - velPWMDecrement;
  if (base < 0) base = 0;
  if (velPWMDecrement > 0 || impPWMDecrement > 0) {
    int impCmd = IMPELLER_RUN_PWM - impPWMDecrement;
    if (impCmd < 0) impCmd = 0;
    dynImpellerPWM = impCmd;
    dynLowVacActive = false;
    outputPWMImp = impCmd;
  } else {
    outputPWMImp = dynImpellerPWM;
  }

#if ENABLE_RUN_EEPROM_LOG
  const uint16_t sensorMask = buildActiveSensorMask();
  const uint8_t logFlags =
      (uint8_t)((wideBarHold ? 1U : 0U) | ((elapsedTime >= FINISH_ARM_MIN_RUN_MS) ? 2U : 0U));
#endif

  // 1) ALL 16 SENSORS WHITE -> Finish zone detection (or startup no-line failsafe!)
  if (activeSensorsCount == 0) {
    wideBarHold = false;
    wideBarEdgeFrames = 0;
    wideBarTimerActive = false;
    cleanNarrowFrames = 0;
    if (!hasSeenLine && elapsedTime >= NO_LINE_START_FAILSAFE_MS) {
      // Placed off-line at launch and never saw black within 500 ms -> abort safely!
      runStopReason = 6;
      requestStop(true);
      return;
    }
    if (hasSeenLine && elapsedTime >= FINISH_ARM_MIN_RUN_MS) {
      if (allWhiteConfirmCount < 255) allWhiteConfirmCount++;
      const byte reqFrames =
          sawFinishBarCandidate
              ? FINISH_BAR_WHITE_CONFIRM_FRAMES
              : ((elapsedTime >= FINISH_FAST_ARM_RUN_MS)
                     ? FINISH_WHITE_CONFIRM_FRAMES
                     : FINISH_EARLY_CONFIRM_FRAMES);
      if (allWhiteConfirmCount >= reqFrames) {
        runStopReason = 5;
#if ENABLE_RUN_EEPROM_LOG
        recordRunFlightSample(0U, (uint8_t)sprintPhase, 0U, logFlags, outputPWML, outputPWMR, true);
#endif
        enterAutonomousFinishBrake();
        updateFinishBrakeSequence();
        return;
      }
    }
    // Extreme-edge loss recovery (iztech v4):
    // If the line just slipped off S0..S2 or S13..S15 (and NOT right after a Finish Bar),
    // actively steer back toward the lost edge instead of sailing blindly straight into the
    // opposite border! Finish-zone braking still arms & triggers normally via allWhiteConfirmCount.
    if (hasSeenLine && !sawFinishBarCandidate &&
        (lastLinePos <= EDGE_LOSS_LEFT_POS || lastLinePos >= EDGE_LOSS_RIGHT_POS)) {
      const int8_t lostDir = (lastLinePos <= EDGE_LOSS_LEFT_POS) ? -1 : 1;
      if (edgeLostDir != lostDir) {
        edgeLostDir = lostDir;
        edgeLostStartMs = currentTime;
      }
      // Edge loss: immediately snap vacuum back to full 215 PWM for rescue grip!
      dynLowVacActive = false;
      dynImpellerPWM = IMPELLER_RUN_PWM;
      outputPWMImp = IMPELLER_RUN_PWM;
      const int rescueSteer = (lostDir < 0) ? -EDGE_RECOVERY_STEER_PWM : EDGE_RECOVERY_STEER_PWM;
      mixDifferentialMotorsAdaptive(base, rescueSteer, outputPWML, outputPWMR, 100);
    } else if (sawFinishBarCandidate && finishBarPreShortActive &&
               base >= FINISH_CLEAR_AT_HIGH_PWM) {
      // Finish-Bar Instant Pre-Short + Vacuum Spool-Up Kick (iztech-dinamik):
      edgeLostDir = 0;
      outputPWML = 0;
      outputPWMR = 0;
      previousError = 0;
      filteredDeltaError = 0;
      centerCalmFrames = 0;
      resetDerivativeNext = true;
      triggerBrakeImpellerSpoolUp();
      engageShortBrake();
#if ENABLE_RUN_EEPROM_LOG
      recordRunFlightSample(0U, (uint8_t)sprintPhase, 0U, logFlags, 0, 0, false);
#endif
      return;
    } else {
      edgeLostDir = 0;
      if (hasSeenLine && elapsedTime >= FINISH_ARM_MIN_RUN_MS && allWhiteConfirmCount >= 2) {
        // Early barless finish white confirmation: begin vacuum spool-up immediately!
        triggerBrakeImpellerSpoolUp();
      }
      outputPWML = base;
      outputPWMR = base;
    }
    previousError = 0;
    filteredDeltaError = 0;
    centerCalmFrames = 0;
    resetDerivativeNext = true;
    writeControlOutputs();
#if ENABLE_RUN_EEPROM_LOG
    recordRunFlightSample(0U, (uint8_t)sprintPhase, 0U, logFlags, outputPWML, outputPWMR, false);
#endif
    return;
  }

  // Black detected: full reset on >= 2 sensors; tolerate isolated 1-sensor 1-frame speck in white zone!
  if (activeSensorsCount >= 2) {
    allWhiteConfirmCount = 0;
  } else if (allWhiteConfirmCount > 0) {
    allWhiteConfirmCount--;
    if (allWhiteConfirmCount >= 2) {
      // Single-sensor blip while already inside all-white confirmation -> hold dead straight (no swerve!)
      if (brakeEntryImpCaptured) {
        outputPWMImp = currentBrakeImpellerPWM();
      }
      outputPWML = base;
      outputPWMR = base;
      previousError = 0;
      filteredDeltaError = 0;
      centerCalmFrames = 0;
      resetDerivativeNext = true;
      writeControlOutputs();
#if ENABLE_RUN_EEPROM_LOG
      recordRunFlightSample(sensorMask, (uint8_t)sprintPhase, 3U, logFlags, outputPWML, outputPWMR, false);
#endif
      return;
    }
  }
  hasSeenLine = true;

  // 2) CLUSTER-FIRST PERPENDICULAR BAR LOCK + SPLIT-WING EXTRACTION (iztech v4):
  //    Always scan contiguous clusters (separated by >= 2 white sensors) BEFORE deciding wideBarHold!
  //    - Solid perpendicular Start/Finish bar (single wide block >= 8 sensors, or multi-block with NO
  //      clean narrow inner line): engages wideBarHold and drives dead straight.
  //    - Split bar / intersection exit (e.g. [...###...#######] or [###..##....#####]) where a clean
  //      narrow inner line (2..5 sensors inside S2..S13) is already separated from the outer wing(s):
  //      immediately unlocks & tracks the inner straight line (recovers ~25 ms earlier on 3S!).
  byte cCount = 0;
  byte cStart[4];
  byte cEnd[4];
  byte cActive[4];
  uint16_t cPos[4];
  bool inCluster = false;
  byte whiteGap = 0;
  byte curStart = 0;
  byte curEnd = 0;
  byte curActive = 0;
  uint32_t curWtd = 0;
  uint16_t curSum = 0;

  for (byte i = 0; i < TOTAL_SENSORS; i++) {
    const byte v = sensorValues[i];
    if (v > 0) {
      if (!inCluster) {
        inCluster = true;
        curStart = i;
        curEnd = i;
        curActive = 1;
        curWtd = (uint32_t)v * (uint32_t)i * 1000UL;
        curSum = v;
      } else {
        curEnd = i;
        curActive++;
        curWtd += (uint32_t)v * (uint32_t)i * 1000UL;
        curSum += v;
      }
      whiteGap = 0;
    } else if (inCluster) {
      whiteGap++;
      if (whiteGap >= 2) {
        if (cCount < 4) {
          cStart[cCount] = curStart;
          cEnd[cCount] = curEnd;
          cActive[cCount] = curActive;
          cPos[cCount] = curSum ? (uint16_t)(curWtd / curSum) : LINE_CENTER_POSITION;
          cCount++;
        }
        inCluster = false;
      }
    }
  }
  if (inCluster && cCount < 4) {
    cStart[cCount] = curStart;
    cEnd[cCount] = curEnd;
    cActive[cCount] = curActive;
    cPos[cCount] = curSum ? (uint16_t)(curWtd / curSum) : LINE_CENTER_POSITION;
    cCount++;
  }

  const bool isWideTotal = (activeSensorsCount >= WIDE_BAR_MIN_SENSORS);
  if (isWideTotal && elapsedTime >= FINISH_BAR_ARM_MIN_RUN_MS) {
    sawFinishBarCandidate = true;
  }

  // Search for a clean narrow inner straight-line cluster (S2..S13, <= 5..6 sensors) closest to lastLinePos.
  // When total >= 8 (split bar with big outer wing), require >= 2 active sensors to reject 1-sensor specks.
  int8_t innerBest = -1;
  uint16_t innerBestDist = 65535U;
  const byte innerMinActive = isWideTotal ? 2 : 1;
  const byte innerMaxActive = isWideTotal ? 5 : 6;
  for (byte k = 0; k < cCount; k++) {
    const byte cSpan = (byte)(cEnd[k] - cStart[k] + 1);
    if (cActive[k] >= innerMinActive && cActive[k] <= innerMaxActive &&
        cSpan <= innerMaxActive && cStart[k] >= 2 && cEnd[k] <= 13) {
      const uint16_t d = (cPos[k] > lastLinePos) ? (uint16_t)(cPos[k] - lastLinePos)
                                                 : (uint16_t)(lastLinePos - cPos[k]);
      if (d < innerBestDist) {
        innerBestDist = d;
        innerBest = (int8_t)k;
      }
    }
  }

  uint16_t trackedPos = LINE_CENTER_POSITION;

  if (isWideTotal && (cCount <= 1 || innerBest < 0)) {
    // Solid wide bar or multi-wing bar with no separated inner line -> hold dead straight!
    wideBarHold = true;
    wideBarEdgeFrames = 0;
    cleanNarrowFrames = 0;
    edgeLostDir = 0;
  } else if (isWideTotal && innerBest >= 0) {
    // Split bar with clean separated inner line (e.g. [...###...#######]) -> track inner line immediately!
    if (wideBarHold) resetDerivativeNext = true;
    wideBarHold = false;
    wideBarEdgeFrames = 0;
    trackedPos = cPos[(byte)innerBest];
  } else if (wideBarHold) {
    if (innerBest >= 0) {
      wideBarHold = false;
      wideBarEdgeFrames = 0;
      trackedPos = cPos[(byte)innerBest];
      resetDerivativeNext = true;
    } else if (cCount == 1 && cActive[0] <= 5 && (byte)(cEnd[0] - cStart[0] + 1) <= 5) {
      if (++wideBarEdgeFrames >= 16) {
        wideBarHold = false;
        wideBarEdgeFrames = 0;
        trackedPos = cPos[0];
        resetDerivativeNext = true;
      }
    } else {
      wideBarEdgeFrames = 0;
    }
  } else if (cCount == 1) {
    trackedPos = cPos[0];
  } else if (cCount > 1) {
    // Multi-cluster frame outside wideBarHold: stay locked onto cluster closest to lastLinePos!
    byte bestK = 0;
    uint16_t bestDist = 65535U;
    for (byte k = 0; k < cCount; k++) {
      const uint16_t d = (cPos[k] > lastLinePos) ? (uint16_t)(cPos[k] - lastLinePos)
                                                 : (uint16_t)(lastLinePos - cPos[k]);
      if (d < bestDist) {
        bestDist = d;
        bestK = k;
      }
    }
    trackedPos = cPos[bestK];
  }

  if (wideBarHold) {
    if (!wideBarTimerActive) {
      wideBarTimerActive = true;
      wideBarStartMs = currentTime;
    } else if ((uint32_t)(currentTime - wideBarStartMs) >= WIDE_BAR_FAILSAFE_MS) {
      runStopReason = 7;
#if ENABLE_RUN_EEPROM_LOG
      recordRunFlightSample(sensorMask, (uint8_t)sprintPhase, 2U, logFlags, 0, 0, true);
#endif
      requestStop(true);
      return;
    }
    if (sawFinishBarCandidate && base >= FINISH_CLEAR_AT_HIGH_PWM) {
      // Finish-Bar Instant Pre-Short + Vacuum Spool-Up Kick (iztech-dinamik):
      // Immediately kicks vacuum (85 -> 235 PWM for 45 ms -> 215 PWM) AND engages 0-amp short-brake
      // the VERY FIRST millisecond sensors touch the 20 mm Finish Bar!
      if (!finishBarPreShortActive) {
        finishBarPreShortActive = true;
        finishBarPreShortStartMs = currentTime;
      }
      outputPWML = 0;
      outputPWMR = 0;
      previousError = 0;
      filteredDeltaError = 0;
      centerCalmFrames = 0;
      resetDerivativeNext = true;
      triggerBrakeImpellerSpoolUp();
      engageShortBrake();
#if ENABLE_RUN_EEPROM_LOG
      recordRunFlightSample(sensorMask, (uint8_t)sprintPhase, 2U, logFlags, 0, 0, false);
#endif
      return;
    }
    // Start Bar (t < 300 ms): keep full launch vacuum!
    dynLowVacActive = false;
    if (velPWMDecrement == 0 && impPWMDecrement == 0) {
      dynImpellerPWM = IMPELLER_RUN_PWM;
      outputPWMImp = IMPELLER_RUN_PWM;
    }
    outputPWML = base;
    outputPWMR = base;
    previousError = 0;
    filteredDeltaError = 0;
    centerCalmFrames = 0;
    resetDerivativeNext = true;
    writeControlOutputs();
#if ENABLE_RUN_EEPROM_LOG
    recordRunFlightSample(sensorMask, (uint8_t)sprintPhase, 2U, logFlags, outputPWML, outputPWMR, false);
#endif
    return;
  }
  wideBarTimerActive = false;
  finishBarPreShortActive = false;
  brakeEntryImpCaptured = false;
  brakeKickActive = false;

  // Opposite-edge border/floor jump rejection (iztech v4):
  // After losing the line off S0..S2 (or on a direct 1-frame S0 -> S12..S15 teleport), reject
  // foreign black marks appearing ONLY on the far opposite edge for EDGE_LOSS_GUARD_MS (60 ms)
  // and keep turning back toward the real line instead of diving off-track into the opposite border!
  if (edgeLostDir == 0) {
    if (lastLinePos <= EDGE_LOSS_LEFT_POS && trackedPos >= 11500U) {
      edgeLostDir = -1;
      edgeLostStartMs = currentTime;
    } else if (lastLinePos >= EDGE_LOSS_RIGHT_POS && trackedPos <= 3500U) {
      edgeLostDir = 1;
      edgeLostStartMs = currentTime;
    }
  }
  if (edgeLostDir != 0) {
    const bool stillOpposite = (edgeLostDir < 0) ? (trackedPos >= 10000U) : (trackedPos <= 5000U);
    if (stillOpposite && (uint32_t)(currentTime - edgeLostStartMs) <= EDGE_LOSS_GUARD_MS) {
      dynLowVacActive = false;
      dynImpellerPWM = IMPELLER_RUN_PWM;
      outputPWMImp = IMPELLER_RUN_PWM;
      const int rescueSteer = (edgeLostDir < 0) ? -EDGE_RECOVERY_STEER_PWM : EDGE_RECOVERY_STEER_PWM;
      mixDifferentialMotorsAdaptive(base, rescueSteer, outputPWML, outputPWMR, 100);
      previousError = 0;
      filteredDeltaError = 0;
      centerCalmFrames = 0;
      resetDerivativeNext = true;
      writeControlOutputs();
#if ENABLE_RUN_EEPROM_LOG
      recordRunFlightSample(sensorMask, (uint8_t)sprintPhase, 1U, logFlags, outputPWML, outputPWMR, false);
#endif
      return;
    }
    edgeLostDir = 0;
    resetDerivativeNext = true;
  }

  if (sawFinishBarCandidate && activeSensorsCount <= 5) {
    if (++cleanNarrowFrames >= 20) {
      sawFinishBarCandidate = false;
      cleanNarrowFrames = 0;
    }
  } else {
    cleanNarrowFrames = 0;
  }

  lastLinePos = trackedPos;

  // 3) LASER-STRAIGHT 3S-NATIVE MULTI-FRAME VELOCITY PROGRESSIVE INTEGER PD (iztech v4.2)
  const int error = (int)trackedPos - (int)LINE_CENTER_POSITION;
  const int absErr = (error < 0) ? -error : error;

  const uint32_t dtUs = (controlDeltaUs < CONTROL_LOOP_PERIOD_US)
                            ? CONTROL_LOOP_PERIOD_US
                            : controlDeltaUs;
  const uint16_t dtClamped = (dtUs > 65535UL) ? 65535U : (uint16_t)dtUs;

  if (resetDerivativeNext) {
    for (byte i = 0; i < DERIV_WINDOW_FRAMES; i++) {
      derivErrHist[i] = (int16_t)error;
      derivDtHistUs[i] = (uint16_t)DERIVATIVE_REFERENCE_US;
    }
    derivDtSumUs = (uint32_t)DERIV_WINDOW_FRAMES * DERIVATIVE_REFERENCE_US;
    derivHistIdx = 0;
    filteredDeltaError = 0;
    resetDerivativeNext = false;
  } else {
    // 10-frame (7.5 ms) ring-buffer velocity estimator:
    //   - Bridges the 3..4 mm saturated (255,255) flat plateau of a 20 mm black line on 8 mm sensors,
    //     so D-term damping NEVER drops out during high-speed center crossings!
    //   - Attenuates 1-frame 4 mm quantization steps by 10x for whisper-quiet dead-center cruise!
    const int16_t oldestErr = derivErrHist[derivHistIdx];
    derivDtSumUs -= derivDtHistUs[derivHistIdx];
    derivErrHist[derivHistIdx] = (int16_t)error;
    derivDtHistUs[derivHistIdx] = dtClamped;
    derivDtSumUs += dtClamped;
    derivHistIdx++;
    if (derivHistIdx >= DERIV_WINDOW_FRAMES) derivHistIdx = 0;

    const uint32_t denomUs = (derivDtSumUs > 0UL) ? derivDtSumUs : DERIVATIVE_REFERENCE_US;
    const int32_t windowRate =
        (((int32_t)error - (int32_t)oldestErr) * (int32_t)DERIVATIVE_REFERENCE_US) / (int32_t)denomUs;
    filteredDeltaError = (filteredDeltaError + (int)windowRate) / 2;
  }
  previousError = error;

  if (absErr <= 1200) {
    if (centerCalmFrames < 255) centerCalmFrames++;
  } else {
    centerCalmFrames = 0;
  }

  // Progressive KP & KD:
  //   - Inside center corridor (|err| <= 1000): crisp, high-damping straight PD.
  //   - Off-center recovery (|err| 1000..3500): ramps KP & KD smoothly -> critically damped!
  int32_t effKpMilli = KP_MILLI;
  int32_t effKdMilli = KD_MILLI;
  if (absErr > CENTER_CORRIDOR_ERR) {
    const int32_t errOver = (int32_t)(absErr - CENTER_CORRIDOR_ERR);
    if (KP_OUTER_MAX_MILLI > KP_MILLI) {
      int32_t kpAdd = (errOver * (KP_OUTER_MAX_MILLI - KP_MILLI)) / 2500L;
      if (kpAdd > (KP_OUTER_MAX_MILLI - KP_MILLI)) kpAdd = (KP_OUTER_MAX_MILLI - KP_MILLI);
      effKpMilli += kpAdd;
    }
    if (KD_OUTER_MAX_MILLI > KD_MILLI) {
      int32_t kdAdd = (errOver * (KD_OUTER_MAX_MILLI - KD_MILLI)) / 2500L;
      if (kdAdd > (KD_OUTER_MAX_MILLI - KD_MILLI)) kdAdd = (KD_OUTER_MAX_MILLI - KD_MILLI);
      effKdMilli += kdAdd;
    }
  }

  int32_t steerPWM = ((int32_t)error * effKpMilli + (int32_t)filteredDeltaError * effKdMilli) / 1000L;

  // Calm-gated center ceiling & outer/edge emergency steering authority (iztech v4.2):
  //   - Steady calm center cruise (|err| <= 1000 for >= 25 frames / ~19 ms): caps micro-noise at CENTER_MAX_STEER_PWM.
  //   - Active recovery & high-speed center crossings (centerCalmFrames < 25): UNCLIPPED SPRINT_MAX_STEER_PWM
  //     so D-term counter-steering arrests yaw completely BEFORE crossing center (kills 115734.bin fishtail!).
  //   - Extreme edge rescue (|err| >= 5000, S0..S2 / S13..S15): ramps to SPRINT_EDGE_MAX_STEER_PWM!
  int32_t maxSteer = SPRINT_MAX_STEER_PWM;
  if (absErr <= CENTER_CORRIDOR_ERR && centerCalmFrames >= CENTER_CALM_CONFIRM_FRAMES) {
    maxSteer = CENTER_MAX_STEER_PWM;
  } else if (absErr >= 5000) {
    maxSteer = SPRINT_MAX_STEER_PWM +
               (((int32_t)(absErr - 5000) *
                 (SPRINT_EDGE_MAX_STEER_PWM - SPRINT_MAX_STEER_PWM)) / 2500L);
    if (maxSteer > SPRINT_EDGE_MAX_STEER_PWM) maxSteer = SPRINT_EDGE_MAX_STEER_PWM;
  }
  if (velPWMDecrement > 0 && absErr <= 2500) {
    int32_t launchCap = ((int32_t)base * 65L) / 100L;
    if (launchCap < 50L) launchCap = 50L;
    if (maxSteer > launchCap) maxSteer = launchCap;
  }
  if (steerPWM > maxSteer) steerPWM = maxSteer;
  else if (steerPWM < -maxSteer) steerPWM = -maxSteer;

  // Adaptive saturation transfer: 15% inside center corridor (|err| <= 1200 -> ~99.8% cruise PWM!) ->
  // ramps smoothly to 100% by |err| >= 3500 for full off-center recovery authority.
  int transferPct = STRAIGHT_TRANSFER_MIN_PCT;
  if (absErr > 1200) {
    int add = (int)(((int32_t)(absErr - 1200) * (100 - STRAIGHT_TRANSFER_MIN_PCT)) / 2300L);
    if (add > (100 - STRAIGHT_TRANSFER_MIN_PCT)) add = (100 - STRAIGHT_TRANSFER_MIN_PCT);
    transferPct += add;
  }

  // Dynamic Straightaway Vacuum Control (iztech-dinamik):
  //   - Launch ramp (velPWMDecrement > 0) or Start Bar: holds full 215 PWM traction vacuum.
  //   - Off-center disturbance (|err| > IMPELLER_REBOOST_ERR = 1600) or Finish Bar candidate:
  //     snaps INSTANTLY back to 215 PWM to stabilize the chassis with zero spinout risk.
  //   - Calm dead-center straight (centerCalmFrames >= 25 after launch ramp): smoothly ramps
  //     vacuum 215 -> IMPELLER_CRUISE_PWM (85 PWM) over 55 ms (~84% less suction drag!).
  //   - Hysteresis between 1000 (calm) and 1600 (re-boost) keeps vacuum locked low across
  //     normal 1-sensor center chatter with zero fan flapping!
  if (velPWMDecrement == 0 && impPWMDecrement == 0) {
    if (absErr > IMPELLER_REBOOST_ERR || sawFinishBarCandidate) {
      dynLowVacActive = false;
      dynImpellerPWM = IMPELLER_RUN_PWM;
    } else if (centerCalmFrames >= IMPELLER_DROP_CALM_FRAMES) {
      if (!dynLowVacActive) {
        dynLowVacActive = true;
        dynLowVacStartMs = currentTime;
        dynLowVacStartPWM = dynImpellerPWM;
      }
      if (dynLowVacStartPWM > IMPELLER_CRUISE_PWM && IMPELLER_DROP_RAMP_MS > 0UL) {
        const uint32_t dropDt = currentTime - dynLowVacStartMs;
        if (dropDt >= IMPELLER_DROP_RAMP_MS) {
          dynImpellerPWM = IMPELLER_CRUISE_PWM;
        } else {
          const int span = dynLowVacStartPWM - IMPELLER_CRUISE_PWM;
          dynImpellerPWM = dynLowVacStartPWM -
                           (int)(((uint32_t)span * dropDt) / IMPELLER_DROP_RAMP_MS);
        }
      } else {
        dynImpellerPWM = IMPELLER_CRUISE_PWM;
      }
    }
    outputPWMImp = dynImpellerPWM;
  }

  mixDifferentialMotorsAdaptive(base, (int)steerPWM, outputPWML, outputPWMR, transferPct);
  writeControlOutputs();
#if ENABLE_RUN_EEPROM_LOG
  const uint8_t lineSubPat =
      (dynLowVacActive && outputPWMImp <= (IMPELLER_RUN_PWM - 30)) ? 5U : 1U;
  recordRunFlightSample(sensorMask, (uint8_t)sprintPhase, lineSubPat, logFlags, outputPWML, outputPWMR, false);
#endif
}

void serviceRunControl() {
  if (!isRunning) return;

  currentTime = millis();

  // Emergency manual stop: SW1 + SW2 simultaneously
  if (readButton_1() && readButton_2()) {
    runStopReason = 2;
    requestStop(true);
    return;
  }

  // MEBSTART STOP: D4 HIGH (5V) sustained for STOP_SIGNAL_CONFIRM_MS (80 ms)
  // Active across ALL phases (including autonomous finish braking!) for full safety compliance.
  if (sprintPhase != PHASE_REMOTE_STOP) {
    if (readStartIdle()) {
      if (!stopHighPending) {
        stopHighPending = true;
        stopHighSince = currentTime;
      }
      if ((uint32_t)(currentTime - stopHighSince) >= STOP_SIGNAL_CONFIRM_MS) {
        runStopReason = (sprintPhase == PHASE_SPRINT) ? 1 : 9;
        requestStop(sprintPhase != PHASE_SPRINT);
      }
    } else {
      stopHighPending = false;
    }
  }

  if (!isRunning) return;

  const uint32_t nowUs = micros();
  const uint32_t dt = nowUs - previousLooptime_us;
  if (dt < CONTROL_LOOP_PERIOD_US) return;

  if (dt >= CONTROL_STALL_STOP_US) {
    runStopReason = 4;
    requestStop(true);
    return;
  }

  previousLooptime_us = nowUs;
  elapsedTime = currentTime - startTime;
  updatePeriod();
}

// =====================================================================
//  MEBSTART Main State Machine (Instant Drag-Race Launch, Zero 1s Wait!)
// =====================================================================
void run() {
  // 1) WAIT_IDLE: require stable 5V HIGH before arming (blocks stuck-LOW power-on)
  //    If MEBSTART stays latched LOW > 300 ms, blink LED1 slowly so the operator sees it waits for IDLE.
  setLEDS(0);
  uint32_t highCount = 0;
  uint32_t lowStuckMs = 0;
  bool idleWarnLed = false;
  while (highCount < START_IDLE_CONFIRM_MS) {
    if (readStartIdle()) {
      highCount++;
      if (idleWarnLed) {
        idleWarnLed = false;
        setLED_1(0);
      }
      lowStuckMs = 0;
    } else {
      highCount = 0;
      if (lowStuckMs < 60000UL) lowStuckMs++;
      if (lowStuckMs >= 300UL) {
        const bool warn = (((lowStuckMs - 300UL) / 400UL) % 2UL) == 0;
        if (warn != idleWarnLed) {
          idleWarnLed = warn;
          setLED_1(warn);
        }
      }
    }
    delay(1);
  }
  setLEDS(0);

  // 2) ARMED: LED0 slow blink (ON immediately for clear visual cue), SW1/SW2 speed, await LOW START
  uint32_t lowSince = 0;
  bool lowPending = false;
  bool armedBlink = true;
  setLED_0(true);
  uint32_t lastBlink = millis();

  while (true) {
    if (startSignalLow()) {
      if (!lowPending) {
        lowPending = true;
        lowSince = millis();
      }
      if ((uint32_t)(millis() - lowSince) >= START_SIGNAL_CONFIRM_MS) break;
    } else {
      lowPending = false;
    }

    if ((uint32_t)(millis() - lastBlink) >= 500UL) {
      lastBlink = millis();
      armedBlink = !armedBlink;
      setLED_0(armedBlink);
    }

    if (readButton_1()) {
      if (velocityPWM >= MIN_VELOCITY_PWM + VELOCITY_PWM_STEP) {
        setLED_1(1);
        velocityPWM -= VELOCITY_PWM_STEP;
        while (readButton_1()) delay(10);
        delay(100);
        setLED_1(0);
      } else {
        setLED_0(1);
        setLED_1(1);
        while (readButton_1()) delay(10);
        delay(100);
        setLED_1(0);
        setLED_0(armedBlink);
      }
      lowPending = false;
    } else if (readButton_2()) {
      if (velocityPWM <= MAX_VELOCITY_PWM - VELOCITY_PWM_STEP) {
        setLED_1(1);
        velocityPWM += VELOCITY_PWM_STEP;
        while (readButton_2()) delay(10);
        delay(100);
        setLED_1(0);
      } else {
        setLED_0(1);
        setLED_1(1);
        while (readButton_2()) delay(10);
        delay(100);
        setLED_1(0);
        setLED_0(armedBlink);
      }
      lowPending = false;
    }
  }

  // 3) IMMEDIATE RUN: 8m sprint + parallel wheel/turbine launch ramp (ZERO 1s standstill!)
  setLEDS(1);
  runInit();

  while (isRunning) {
    serviceRunControl();
  }

  // 4) PERMANENT LOCKOUT (robot sits completely motionless in 1m finish box)
  disableRobot();
}

void disableRobot() {
  setPWM_MotorL(0);
  setPWM_MotorR(0);
  setPWM_Impeller(0);
  disableMotorDrivers();

#if ENABLE_RUN_EEPROM_LOG
  flushRunFlightLogToEEPROM();
#endif

  delay(500);

  while (true) {
    setLED_0(1);
    setLED_1(1);
    delay(50);
    setLED_0(0);
    setLED_1(0);
    delay(950);
  }
}
