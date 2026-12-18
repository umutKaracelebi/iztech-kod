#include "firmware_harness.h"
#include <cmath>
#include <cstdio>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static int g_pass = 0;
static int g_fail = 0;

#define CHECK(cond, msg)                                     \
  do {                                                       \
    if (cond) {                                              \
      ++g_pass;                                              \
    } else {                                                 \
      ++g_fail;                                              \
      printf("FAIL [%s:%d]: %s\n", __FILE__, __LINE__, msg); \
    }                                                        \
  } while (0)

static void setupCal() {
  TestBoard::reset();
  UIInit();
  sensorsInit();
  motorsInit();
  invertSensorReads = true;  // SW2 black line on white vinyl
  resetCalibrationValues();
  for (int i = 0; i < TOTAL_SENSORS; i++) {
    minSensorValues[i] = 11;
    maxSensorValues[i] = 211;
  }
  computeSensorCalibrationTables();
}

static void setPat(const char *pat, uint8_t bg = 11, uint8_t ln = 211) {
  for (int i = 0; i < TOTAL_SENSORS; i++) {
    const uint8_t o = (pat[i] == '#') ? ln : bg;
    TestBoard::adcRaw[i] = (uint8_t)(255 - o);
  }
}

static void stepOnce() {
  TestBoard::nowUs += CONTROL_LOOP_PERIOD_US;
  currentTime = millis();
  elapsedTime = currentTime - startTime;
  updatePeriod();
}

// ============================================================================
// TEST 1: 8-METER STRAIGHT SPRINT + 1-METER BRAKE ZONE PHYSICS (3S & 2S!)
// ============================================================================
// Models Turquoise-Velox (length 245 mm, sensor bar 220 mm ahead of rear bumper,
// wheelbase 115 mm, sensor bar 105 mm ahead of axle):
//   - x = 0..8000 mm: 20 mm black straight line on white vinyl
//   - x = 0 mm: perpendicular Start Line bar (20 mm wide)
//   - x = 8000 mm: perpendicular Finish Line bar (20 mm wide)
//   - x = 8000..9000 mm: ALL-WHITE 1.00 m brake box!
//   - Realistic 3S motor physics + vacuum-assisted braking drag + vinyl glare!
struct DragResult {
  bool stoppedAutonomously;
  double sprintTimeSec;
  double totalTimeSec;
  double finalNoseMm;      // front of robot (must be < 9000 mm)
  double finalRearMm;      // rear bumper (must be > 8000 mm!)
  double maxSprintLatMm;   // max lateral offset during 8m sprint (< 25 mm!)
  double finalBrakeLatMm;  // lateral position inside 1m brake box (< 150 mm = well inside 500mm lane!)
  bool reversedOverFinish;
  double recoilCm;         // max forward position minus final position (must be ~0 cm = zero recoil!)
};

static DragResult runIztechDragSim(int pwm, double vmaxAt250MmS, bool vinylGlare, bool motorSkew,
                                   bool shadowedBrakeZone = false, double trackLenMm = 8000.0,
                                   double gripScale = 1.0, uint8_t shadowDelta = 65,
                                   int shadowSensors = 8, double tauDriveSec = 0.045,
                                   double initYmm = 10.0, double initThDeg = 3.0) {
  setupCal();
  velocityPWM = pwm;
  runInit();

  const double wheelbase = 115.0;
  const double sensorFwdFromAxle = 105.0;
  const double noseFromAxle = 120.0;      // front tip of sensor bar PCB
  const double rearFromAxle = 125.0;      // rear bumper (total length = 245 mm!)
  const double sensorPitch = 8.0;
  const double dt = (double)CONTROL_LOOP_PERIOD_US * 1e-6;

  // Start slightly crooked behind start bar!
  double x = -150.0, y = initYmm, th = initThDeg * M_PI / 180.0;
  double vL = 0.0, vR = 0.0;
  double maxLat = 0.0;
  double maxBrakeX = -1e9;
  double sprintT = 0.0;
  bool crossedFinish = false;
  bool revPastFinish = false;
  uint64_t nextTickUs = TestBoard::nowUs;

  DragResult r = {false, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, false, 0.0};

  for (int step = 0; step < (int)(7.0 / dt); step++) {
    const double tSec = step * dt;
    const double cx = x + sensorFwdFromAxle * cos(th);
    const double cy = y + sensorFwdFromAxle * sin(th);
    const double rx = sin(th);
    const double ry = -cos(th);

    if (!crossedFinish && fabs(y) > maxLat) maxLat = fabs(y);

    // Simulate glossy overhead spotlight glare at 3.5m..4.5m (55% contrast drop!)
    uint8_t bgO = 11, lineO = 211;
    if (vinylGlare && cx >= 3500.0 && cx <= 4500.0 && trackLenMm >= 6000.0) {
      bgO = 12;
      lineO = 100;  // severe glare on black line!
    }

    for (int i = 0; i < TOTAL_SENSORS; i++) {
      const double lat = ((double)i - 7.5) * sensorPitch;
      const double sx = cx + lat * rx;
      const double sy = cy + lat * ry;

      // Track geometry:
      // 1) Start bar at x=0 (width 20mm)
      // 2) Finish bar at x=trackLenMm (width 20mm)
      // 3) Straight sprint line y=0 for x in [-250..trackLenMm] (width 20mm)
      double d = 1e9;
      if (sx >= -250.0 && sx <= trackLenMm + 10.0) {
        d = fabs(sy);
      }
      const double dStartBar = fabs(sx - 0.0);
      if (dStartBar < d) d = dStartBar;
      const double dFinBar = fabs(sx - trackLenMm);
      if (dFinBar < d) d = dFinBar;

      const double edge = d - 10.0;
      double cov = (edge <= -3.5) ? 1.0 : (edge >= 3.5 ? 0.0 : 0.5 - edge / 7.0);
      // Optional harsh shadow inside the 1m white brake zone (x > trackLenMm + 15)
      uint8_t localBg = bgO;
      if (shadowedBrakeZone && sx > trackLenMm + 15.0 && i < shadowSensors) {
        localBg = (uint8_t)(bgO + shadowDelta);
      }
      const uint8_t oriented = (uint8_t)(localBg + cov * (double)(lineO - localBg));
      TestBoard::adcRaw[i] = (uint8_t)(255 - oriented);
    }

    // Exact 750 us real-time control loop cadence (no double-counting ADC read delay!)
    nextTickUs += CONTROL_LOOP_PERIOD_US;
    TestBoard::nowUs = nextTickUs;
    currentTime = millis();
    elapsedTime = currentTime - startTime;
    updatePeriod();

    const double noseX = x + noseFromAxle * cos(th);
    const double rearX = x - rearFromAxle * cos(th);
    if (!crossedFinish && noseX >= trackLenMm) {
      crossedFinish = true;
      sprintT = tSec;
    }

    // Log-calibrated full-vacuum physical wheel dynamics (anchored to 091232.bin 2S 5 cm AND
    // 131537.bin 3S full-vacuum recoil!):
    //   - Full 2S-tap suction + silicone tires -> ~35 m/s^2 (3.5 G) static grip on 2S (/ 1.12 on 3S)
    //   - tauBrake = 0.16 * 1.12 = 0.179 s -> matches 091232 (~4.7 cm, 0 recoil) & 131537 v4.2 heavy recoil!
    const double gainL = motorSkew ? 0.96 : 1.00;
    const double vacFactor = (double)OCR2A / 215.0;  // 0..1.0 normalized to 215 PWM 2S-tap vacuum
    const double maxGripDecel = ((6500.0 + 28500.0 * vacFactor) / 1.12) * gripScale;
    const double tauBrakeSec = 0.16 * 1.12;

    auto stepWheel = [&](double &vw, int cmdPWM, double gain) {
      if (!TestBoard::motorDriverEnabled) {
        // Free coast drag
        const double dec = 1500.0 * dt;
        if (fabs(vw) <= dec) vw = 0.0;
        else vw -= (vw > 0 ? dec : -dec);
        return;
      }
      if (cmdPWM == 0) {
        // Electromagnetic short-brake (INH=1, PWM=0): realistic back-EMF minus brush drop (~250 mm/s)
        // + rolling/gear drag (1200 mm/s^2); opposes velocity, NEVER reverses!
        const double absV = fabs(vw);
        const double effV = (absV > 250.0) ? (absV - 250.0) : 0.0;
        double dec = (effV / tauBrakeSec + 1200.0 * gripScale) * dt;
        if (dec > maxGripDecel * dt) dec = maxGripDecel * dt;
        if (absV <= dec) vw = 0.0;
        else vw -= (vw > 0 ? dec : -dec);
        return;
      }
      const double targetV = ((double)cmdPWM / 250.0) * vmaxAt250MmS * gain;
      const bool isReverseBraking = (cmdPWM < 0 && vw > 0.0) || (cmdPWM > 0 && vw < 0.0) ||
                                    (sprintPhase == PHASE_FINISH_REV);
      const double tau = isReverseBraking ? tauBrakeSec : tauDriveSec;
      double dv = (targetV - vw) * (dt / (tau + dt));
      const double maxDv = maxGripDecel * dt;
      if (dv > maxDv) dv = maxDv;
      else if (dv < -maxDv) dv = -maxDv;
      vw += dv;
    };

    stepWheel(vL, outputPWML, gainL);
    stepWheel(vR, outputPWMR, 1.00);

    const double v = 0.5 * (vL + vR);
    const double omega = (vR - vL) / wheelbase;
    x += v * cos(th) * dt;
    y += v * sin(th) * dt;
    th += omega * dt;
    if (crossedFinish && x > maxBrakeX) maxBrakeX = x;

    if (crossedFinish && v < -150.0 && rearX < trackLenMm) {
      revPastFinish = true;
    }

    if (!isRunning) {
      for (int c = 0; c < 400 && (fabs(vL) > 1.0 || fabs(vR) > 1.0); c++) {
        stepWheel(vL, 0, 1.0);
        stepWheel(vR, 0, 1.0);
        x += 0.5 * (vL + vR) * cos(th) * dt;
        y += 0.5 * (vL + vR) * sin(th) * dt;
        if (x > maxBrakeX) maxBrakeX = x;
      }
      r.stoppedAutonomously = true;
      r.sprintTimeSec = sprintT;
      r.totalTimeSec = tSec;
      r.finalNoseMm = x + noseFromAxle * cos(th);
      r.finalRearMm = x - rearFromAxle * cos(th);
      r.maxSprintLatMm = maxLat;
      r.finalBrakeLatMm = fabs(y);
      r.reversedOverFinish = revPastFinish;
      r.recoilCm = (maxBrakeX > x) ? ((maxBrakeX - x) / 10.0) : 0.0;
      break;
    }
  }
  return r;
}

static void testDragRacePhysics() {
  printf("--- Suite 1: IZTECH 8m Sprint + 1m Motor-Safe Back-EMF-Tracked Brake (3S v5: 150..250 PWM) ---\n");
  // Full-vacuum 3S model (~5.1 m/s @ 250 PWM, anchored to 091232.bin 2S = 5 cm & 131537.bin 3S):
  const int speeds3S[] = {150, 180, 200, 210, 230, 250};
  for (int i = 0; i < 6; i++) {
    DragResult r = runIztechDragSim(speeds3S[i], 5100.0, true, true, false, 8000.0, 1.00);
    printf("  [3S PWM=%3d (1.00x FULL VAC) + glare] sprint=%.2fs  rear=+%.1fcm  nose=+%.1fcm  recoil=%.1fcm  sprintLat=%.1fmm\n",
           speeds3S[i], r.sprintTimeSec,
           (r.finalRearMm - 8000.0) / 10.0,
           (r.finalNoseMm - 8000.0) / 10.0,
           r.recoilCm, r.maxSprintLatMm);
    CHECK(r.stoppedAutonomously, "3S sprint stopped autonomously inside brake box");
    CHECK(r.finalRearMm > 8000.0, "3S rear bumper completely cleared 8.00m finish line (>0 cm)");
    CHECK(r.finalNoseMm < 9000.0, "3S front nose stopped cleanly before 9.00m far wall (<100 cm)");
    CHECK(!r.reversedOverFinish && r.recoilCm < 1.0, "3S braking has ZERO backward recoil (<1.0 cm!)");
    CHECK(r.maxSprintLatMm < 25.0, "3S 8m sprint tracked arrow-straight (<25 mm max lateral error)");
    CHECK(r.finalBrakeLatMm < 150.0, "3S stopped cleanly inside its 500 mm lane (<150 mm lateral drift)");
    if (speeds3S[i] == 150) {
      CHECK((r.finalRearMm - 8000.0) <= 90.0,
            "3S @ 150 PWM matches proven 2S ~5 cm tight stop (<= 9 cm rear margin, zero recoil!)");
    }

    // Slick vinyl check (0.70x grip) across 150..250 PWM: still stops well inside 1m box with zero recoil!
    DragResult rAlt = runIztechDragSim(speeds3S[i], 5100.0, true, true, false, 8000.0, 0.70);
    printf("  [3S PWM=%3d (0.70x SLICK MAT)]        sprint=%.2fs  rear=+%.1fcm  nose=+%.1fcm  recoil=%.1fcm\n",
           speeds3S[i], rAlt.sprintTimeSec,
           (rAlt.finalRearMm - 8000.0) / 10.0,
           (rAlt.finalNoseMm - 8000.0) / 10.0,
           rAlt.recoilCm);
    CHECK(rAlt.stoppedAutonomously && rAlt.finalRearMm > 8000.0 && rAlt.finalNoseMm < 9000.0 &&
          !rAlt.reversedOverFinish && rAlt.recoilCm < 1.0,
          "3S @ 150..250 PWM on slick floor clears rear cleanly and stops well inside 1m zone");
  }

  // Short school/corridor test strips (< 900 ms run time at 150, 180, 210, 230 PWM on 3S!): MUST stop cleanly!
  {
    const int shortSpeeds[] = {150, 180, 210};
    for (int i = 0; i < 3; i++) {
      DragResult rShort = runIztechDragSim(shortSpeeds[i], 4850.0, false, true, false, 1500.0, 1.00);
      printf("  [3S PWM=%3d + 1.5m SHORT 1.00]        sprint=%.2fs  rear=+%.1fcm  nose=+%.1fcm  recoil=%.1fcm\n",
             shortSpeeds[i], rShort.sprintTimeSec, (rShort.finalRearMm - 1500.0) / 10.0,
             (rShort.finalNoseMm - 1500.0) / 10.0, rShort.recoilCm);
      CHECK(rShort.stoppedAutonomously && rShort.finalRearMm > 1500.0 && rShort.finalNoseMm < 2500.0 &&
            !rShort.reversedOverFinish && rShort.recoilCm < 1.0,
            "3S @ 150..210 PWM on 1.5m short test track (<900 ms!) clears rear with ZERO recoil inside 1m box");
    }

    DragResult rShort3S = runIztechDragSim(230, 4850.0, false, true, false, 2500.0, 1.00);
    printf("  [3S PWM=230 + 2.5m SHORT 1.00]        sprint=%.2fs  rear=+%.1fcm  nose=+%.1fcm\n",
           rShort3S.sprintTimeSec, (rShort3S.finalRearMm - 2500.0) / 10.0,
           (rShort3S.finalNoseMm - 2500.0) / 10.0);
    CHECK(rShort3S.stoppedAutonomously && rShort3S.finalRearMm > 2500.0 && rShort3S.finalNoseMm < 3500.0,
          "3S @ 230 PWM on 2.5m short test track (<900 ms!) stops autonomously inside 1m white zone");
  }

  // Suite 1B: 115734.bin High-Yaw-Lag 3S Start-Bar Exit Oscillation Regression!
  // Reproduces exact 3S yaw lag (tauDrive = 75 ms & 100 ms) + severe crooked Start Bar launch
  // (+18 mm offset, +5 deg yaw, 4% motor skew): v4.1 oscillated +-4 sensors for 326 ms / crashed at 210 PWM;
  // v4.2 10-frame velocity D + calm-gated center cap MUST settle cleanly with zero wild fishtail!
  {
    const int oscSpeeds[] = {150, 180, 210, 240};
    for (int i = 0; i < 4; i++) {
      DragResult rLag = runIztechDragSim(oscSpeeds[i], 4850.0, false, true, false, 3000.0, 1.00, 65, 8, 0.075, 18.0, 5.0);
      printf("  [3S YAW-LAG 75ms PWM=%3d CROOKED]     sprint=%.2fs  rear=+%.1fcm  sprintLat=%.1fmm  brakeLat=%.1fmm\n",
             oscSpeeds[i], rLag.sprintTimeSec, (rLag.finalRearMm - 3000.0) / 10.0,
             rLag.maxSprintLatMm, rLag.finalBrakeLatMm);
      CHECK(rLag.stoppedAutonomously && rLag.maxSprintLatMm < 35.0 && rLag.finalBrakeLatMm < 60.0 &&
            rLag.finalRearMm > 3000.0 && rLag.finalNoseMm < 4000.0,
            "115734.bin 3S yaw-lag (75 ms) crooked launch settles cleanly with zero sustained fishtail");
    }
    DragResult rSevere = runIztechDragSim(210, 4850.0, false, true, false, 3000.0, 1.00, 65, 8, 0.100, 18.0, 5.0);
    printf("  [3S YAW-LAG 100ms PWM=210 EXTREME]    sprint=%.2fs  rear=+%.1fcm  sprintLat=%.1fmm  brakeLat=%.1fmm\n",
           rSevere.sprintTimeSec, (rSevere.finalRearMm - 3000.0) / 10.0,
           rSevere.maxSprintLatMm, rSevere.finalBrakeLatMm);
    CHECK(rSevere.stoppedAutonomously && rSevere.maxSprintLatMm < 42.0 && rSevere.finalBrakeLatMm < 80.0,
          "Extreme 100 ms 3S yaw-lag at 210 PWM stays locked on line and stops cleanly (v4.1 crashed!)");
  }

  // Adversarial white brake box attacks: +95 half-bar shadow (norm ~121!) AND +82 single weak edge sensor (norm ~105)!
  {
    DragResult rSh = runIztechDragSim(230, 4850.0, true, true, true, 8000.0, 1.00, 95, 8);
    printf("  [3S PWM=230 + +95 HALF SHADOW]        sprint=%.2fs  rear=+%.1fcm  nose=+%.1fcm  brakeLat=%.1fmm\n",
           rSh.sprintTimeSec, (rSh.finalRearMm - 8000.0) / 10.0,
           (rSh.finalNoseMm - 8000.0) / 10.0, rSh.finalBrakeLatMm);
    CHECK(rSh.stoppedAutonomously && rSh.finalRearMm > 8000.0 && rSh.finalNoseMm < 9000.0 && rSh.finalBrakeLatMm < 150.0,
          "3S @ 230 PWM triggers finish braking cleanly even under harsh +95 half-bar shadow in white box");

    DragResult rEdge = runIztechDragSim(210, 4850.0, true, true, true, 8000.0, 1.00, 82, 1);
    printf("  [3S PWM=210 + WEAK S0 = 105]          sprint=%.2fs  rear=+%.1fcm  nose=+%.1fcm  brakeLat=%.1fmm\n",
           rEdge.sprintTimeSec, (rEdge.finalRearMm - 8000.0) / 10.0,
           (rEdge.finalNoseMm - 8000.0) / 10.0, rEdge.finalBrakeLatMm);
    CHECK(rEdge.stoppedAutonomously && rEdge.finalRearMm > 8000.0 && rEdge.finalNoseMm < 9000.0 && rEdge.finalBrakeLatMm < 150.0,
          "3S @ 210 PWM triggers finish braking cleanly even with miscalibrated/shaded edge sensor S0=105");
  }
}

static void testFinishTriggerAndStages() {
  printf("--- Suite 2: Finish Detection, 4-Stage Safe Brake & Shadow/Glare Rejection ---\n");
  setupCal();
  velocityPWM = 210;
  runInit();

  // Verify anti-stiction launch kick (>= 60 PWM on frame 1!) & parallel impeller lead ramp (120 ms)
  setPat(".......##.......");
  stepOnce();
  CHECK(outputPWML >= RUN_LAUNCH_MIN_PWM && outputPWMR >= RUN_LAUNCH_MIN_PWM,
        "Anti-stiction launch floor starts wheels cleanly at >= 60 PWM on tick 1");
  for (int k = 0; k < 50; k++) stepOnce();
  CHECK(outputPWMImp > 0 && outputPWMImp < IMPELLER_RUN_PWM,
        "Parallel launch ramp spins turbine smoothly ahead of wheels (120 ms vs 145 ms)");

  // Early vinyl white bounce BEFORE FINISH_ARM_MIN_RUN_MS (180 ms): even 10 frames MUST NOT trigger finish brake!
  setPat("................");
  for (int k = 0; k < 10; k++) stepOnce();
  CHECK(sprintPhase == PHASE_SPRINT && outputPWML == outputPWMR,
        "10-frame white vinyl bounce before FINISH_ARM_MIN_RUN_MS (180 ms) ignored safely");
  setPat(".......##.......");
  // Advance to 350 ms (inside early 180..900 ms short-track window): 7-frame bounce rejected, 10-frame white stops!
  for (int k = 0; k < 320; k++) stepOnce();
  setPat("................");
  for (int k = 0; k < 7; k++) stepOnce();
  CHECK(sprintPhase == PHASE_SPRINT && outputPWML == outputPWMR,
        "7-frame white bounce in early window (< 10 frames) ignored safely");
  setPat(".......##.......");
  // Warm up past FINISH_FAST_ARM_RUN_MS (900 ms) on centered line
  for (int k = 0; k < 900; k++) stepOnce();
  CHECK(sprintPhase == PHASE_SPRINT && outputPWMImp == IMPELLER_RUN_PWM,
        "In sprint phase past 900 ms with full run impeller PWM");

  // 3-frame white bounce mid-sprint (< FINISH_WHITE_CONFIRM_FRAMES = 4) -> MUST NOT trigger finish brake!
  setPat("................");
  for (int k = 0; k < 3; k++) stepOnce();
  CHECK(sprintPhase == PHASE_SPRINT && outputPWML == outputPWMR,
        "3-frame white glitch ignored (< 4 frames), stays straight");
  // Line return resets white confirm counter & suppresses derivative kick after brief white bounce!
  setPat("..........##....");  // off-center return (+3000 error)
  stepOnce();
  CHECK(allWhiteConfirmCount == 0 && sprintPhase == PHASE_SPRINT && filteredDeltaError == 0,
        "Line return after brief white bounce suppresses derivative kick (filteredDeltaError==0)");
  setPat(".......##.......");
  stepOnce();
  CHECK(filteredDeltaError != 0, "Subsequent frame after reacquire resumes normal D-term tracking");

  // Also verify off-center launch (frame 1 after runInit) has zero derivative kick!
  {
    setupCal();
    velocityPWM = 210;
    runInit();
    setPat("......##........");  // off-center at launch
    stepOnce();
    CHECK(filteredDeltaError == 0, "Off-center launch frame 1 has zero derivative kick");
  }

  // Verify harsh +95 half-bar shadow AND +82 single edge sensor AND post-glare dim white floor all read 0 active!
  {
    setupCal();
    for (int i = 0; i < TOTAL_SENSORS; i++) {
      const uint8_t o = (i < 8) ? 106 : 11;  // norm ~121 on half the bar!
      TestBoard::adcRaw[i] = (uint8_t)(255 - o);
    }
    readCalibratedSensors();
    CHECK(activeSensorsCount == 0, "IZTECH: +95 shadow half-bar on white brake zone produces 0 active sensors");

    for (int i = 0; i < TOTAL_SENSORS; i++) {
      const uint8_t o = (i == 0) ? 93 : 11;  // single edge sensor S0 norm ~105!
      TestBoard::adcRaw[i] = (uint8_t)(255 - o);
    }
    readCalibratedSensors();
    CHECK(activeSensorsCount == 0, "IZTECH: single weak edge sensor (norm=105) on white produces 0 active sensors");

    // Post-glare uniform slightly shaded white (all 16 sensors norm=80)
    ambientPeakQ4 = AMBIENT_PEAK_TRACK_MIN * 16;
    ambientFloorQ4 = 0;
    for (int i = 0; i < TOTAL_SENSORS; i++) {
      TestBoard::adcRaw[i] = (uint8_t)(255 - 73);  // norm = 79
    }
    readCalibratedSensors();
    CHECK(activeSensorsCount == 0, "IZTECH: post-glare uniform dim white floor (norm=79) produces 0 active sensors");
  }

  // Verify 1-frame 1-sensor dust speck inside white zone does NOT abort finish brake or kick sideways!
  {
    setupCal();
    velocityPWM = 230;
    runInit();
    setPat(".......##.......");
    for (int k = 0; k < 1250; k++) stepOnce();
    setPat("................");
    for (int k = 0; k < 3; k++) stepOnce();  // 3 white frames
    setPat("...............#");              // 1-frame 1-sensor speck on S15!
    stepOnce();
    CHECK(sprintPhase == PHASE_SPRINT && outputPWML == outputPWMR && allWhiteConfirmCount == 2,
          "1-sensor 1-frame speck in white zone holds straight and decrements counter gently (3->2)");
    setPat("................");
    stepOnce();
    stepOnce();
    CHECK((sprintPhase == PHASE_FINISH_SHORT_PRE || sprintPhase == PHASE_FINISH_CLEAR) &&
          outputPWMImp == IMPELLER_BRAKE_PWM,
          "Finish braking still engages cleanly right after 1-frame speck glitch");
  }

  // Verify wide-bar / dark-floor failsafe cuts power after WIDE_BAR_FAILSAFE_MS (200 ms)
  {
    setupCal();
    velocityPWM = 230;
    runInit();
    setPat(".......##.......");
    for (int k = 0; k < 50; k++) stepOnce();
    setPat("################");
    for (int k = 0; k < 350 && isRunning; k++) stepOnce();
    CHECK(!isRunning && runStopReason == 7 && !TestBoard::motorDriverEnabled && OCR2A == 0,
          "Wide-bar / dark-floor failsafe cuts power cleanly after 200 ms (stopReason=7)");
  }

  setupCal();
  velocityPWM = 210;
  runInit();
  setPat(".......##.......");
  for (int k = 0; k < 1250; k++) stepOnce();

  // Perpendicular finish bar (all 16 black, t >= 300ms) + tilted trailing-edge exit (S0..S5 -> S0..S1 -> all-white):
  // Finish-Bar Instant Pre-Short (v5.3) immediately engages 0-amp straight short-brake (L == R == 0)
  // across BOTH bar and trailing wing with ZERO sideways steering kick and ZERO wasted forward push!
  setPat("################");
  stepOnce();
  CHECK(sprintPhase == PHASE_SPRINT && outputPWML == 0 && outputPWMR == 0 && finishBarPreShortActive,
        "Finish bar engages instant dead-straight 0-PWM short-brake pre-buffer (v5.3)");

  setPat("######..........");  // tilted finish bar trailing edge (6 sensors on left wing)
  stepOnce();
  CHECK(sprintPhase == PHASE_SPRINT && outputPWML == 0 && outputPWMR == 0 && finishBarPreShortActive,
        "Tilted finish bar trailing wing (S0..S5) holds straight short-brake (zero steering kick)");
  setPat("##..............");  // final 2-sensor trailing tip before all-white
  stepOnce();
  CHECK(sprintPhase == PHASE_SPRINT && outputPWML == 0 && outputPWMR == 0 && finishBarPreShortActive,
        "Tilted finish bar trailing tip (S0..S1) holds straight short-brake into brake zone");

  // Also verify Start Bar (t < 300ms) wide-bar lock drives FULL FORWARD & releases onto inner line!
  {
    setupCal();
    velocityPWM = 210;
    runInit();
    setPat(".......##.......");
    for (int k = 0; k < 260; k++) stepOnce();  // 195 ms: past 180ms launch ramp, inside <300ms Start Bar window!
    setPat("################");
    stepOnce();
    CHECK(wideBarHold && !finishBarPreShortActive && outputPWML == 210 && outputPWMR == 210,
          "Full Start Bar (t < 300ms) engages wideBarHold full-forward straight lock");
    setPat("####...##.......");  // Start Bar exit: outer wing (S0..S3) + clean inner line (S7..S8) -> tracks S7..S8!
    stepOnce();
    CHECK(!wideBarHold && outputPWML == 210 && outputPWMR == 210,
          "Start Bar exit with clean inner outgoing line ignores trailing wing and tracks center smoothly");
    setPat("........##......");  // off-center inner line (S8..S9) -> resumes normal PD!
    stepOnce();
    CHECK(!wideBarHold && outputPWML > outputPWMR,
          "Off-center outgoing line after Start Bar resumes normal PD tracking immediately");

    // Exact regression from iztech_log_20261215_084849.bin (#3 -> #4 -> #5):
    // Solid Start Bar [...#########....] holds straight; split wing exits [###..##....#####]
    // and [#....##.....####] IMMEDIATELY unlock onto inner S5..S6 (L < R, ZERO right kick)!
    setupCal();
    velocityPWM = 240;
    runInit();
    setPat(".......##.......");
    for (int k = 0; k < 250; k++) stepOnce();
    setPat("...#########....");  // solid Start Bar (9 contiguous active)
    stepOnce();
    CHECK(wideBarHold && outputPWML == outputPWMR, "Solid Start Bar engages wideBarHold straight lock");
    setPat("###..##....#####");  // split exit (10 total, clean inner S5..S6) -> unlocks IMMEDIATELY!
    stepOnce();
    CHECK(!wideBarHold && outputPWML < outputPWMR,
          "v4 split Start Bar [###..##....#####] unlocks immediately onto inner S5..S6 (L < R)");
    setPat("#....##.....####");  // frame 2: wings STILL visible -> MUST STILL filter S12..S15 (NO right kick!)
    stepOnce();
    CHECK(outputPWML < outputPWMR,
          "Start Bar wing exit frame 2 STILL ignores outer S12..S15 wing (ZERO 242/22 right kick!)");

    // Exact regression from 3S log iztech_log_20261215_104354.bin (#3 -> #4 -> #5 -> #6 -> #7 -> #8):
    // 1) Split intersection [...###...#######] unlocks wideBarHold immediately onto inner S3..S5!
    // 2) At velocityPWM=150 (3S), outer S3..S4 and extreme S0 get FULL steering (NOT choked by launchCap)!
    // 3) After losing line off S0 into WHITE (#7), robot steers LEFT (NOT straight!) and REJECTS
    //    foreign opposite-edge mark [............#..#] (#8) instead of diving hard right!
    setupCal();
    velocityPWM = 150;
    runInit();
    setPat(".....####.......");  // #2
    for (int k = 0; k < 55; k++) stepOnce();
    setPat("..########......");  // #3 solid wide bar
    stepOnce();
    CHECK(wideBarHold && outputPWML == outputPWMR,
          "3S regression #3: solid Start Bar [..########......] holds straight");
    setPat("...###...#######");  // #4 split bar (10 total, inner S3..S5 + right wing S9..S15)
    stepOnce();
    CHECK(!wideBarHold && outputPWML < outputPWMR && (outputPWMR - outputPWML) >= 120,
          "3S regression #4: split [...###...#######] unlocks IMMEDIATELY onto S3..S5 with full left steer");
    setPat("#...............");  // #6 extreme S0 at velocityPWM=150 (base ~ 100..120)
    stepOnce();
    CHECK(outputPWML <= 15 && outputPWMR >= 170,
          "3S regression #6: S0 extreme edge at 150 PWM gets full rescue pivot (not choked to 58/182!)");
    setPat("................");  // #7 all-white right after S0 loss (t < 180 ms)
    stepOnce();
    CHECK(sprintPhase == PHASE_SPRINT && outputPWML < outputPWMR && (outputPWMR - outputPWML) >= 140,
          "3S regression #7: white frame after S0 loss keeps steering LEFT (not dead straight!)");
    setPat("............#..#");  // #8 opposite-edge right border 3 ms later!
    stepOnce();
    CHECK(outputPWML < outputPWMR,
          "3S regression #8: rejects opposite-edge S12..S15 jump and keeps steering LEFT (zero right dive!)");
    setPat("...##...........");  // real straight line re-acquired on left!
    stepOnce();
    CHECK(edgeLostDir == 0 && outputPWML < outputPWMR,
          "3S regression: re-acquiring real line on S3..S4 clears edgeLostDir and resumes smooth PD");
  }

  // Test v3 center-corridor quantization immunity (exact #13 regression from iztech_log_20261215_090508.bin):
  // Single-frame [.......##.......] -> [........#.......] (+500 err) at 240 PWM MUST NOT drop inner wheel to 100!
  {
    setupCal();
    velocityPWM = 240;
    runInit();
    setPat(".......##.......");
    for (int k = 0; k < 300; k++) stepOnce();
    setPat("........#.......");  // 4 mm 1-sensor quantization jump!
    stepOnce();
    CHECK(outputPWML >= 240 && outputPWMR >= 200 && ((outputPWML + outputPWMR) / 2) >= 227,
          "v3 center-corridor PD + 15% transfer prevents 254/100 D-spike on 4mm S8 quantization step");
  }

  // Test adaptive straight saturation mixer directly
  {
    int outL = 0, outR = 0;
    mixDifferentialMotorsAdaptive(240, 35, outL, outR, STRAIGHT_TRANSFER_MIN_PCT);
    CHECK(outL == 255 && outR >= 200,
          "Adaptive straight saturation transfer (15%) preserves >=227 avg PWM on 240 PWM center micro-corrections");
  }

  setupCal();
  velocityPWM = 240;
  runInit();
  setPat(".......##.......");
  for (int k = 0; k < 1250; k++) stepOnce();
  setPat("################");
  stepOnce();
  setPat("######..........");
  stepOnce();

  // All-white brake zone right after Finish Bar at 240 PWM:
  // Finish-Bar Instant Pre-Short already ran ~2 ms on the Finish Bar, so 2 white confirm frames
  // (1.5 ms) leave only ~3-4 ms of remaining PRE_SH (or 0 ms at <= 210 PWM after 5ms bar)!
  setPat("................");
  for (int k = 0; k < FINISH_BAR_WHITE_CONFIRM_FRAMES; k++) stepOnce();
  CHECK((sprintPhase == PHASE_FINISH_SHORT_PRE || sprintPhase == PHASE_FINISH_REV) &&
        TestBoard::motorDriverEnabled && outputPWMImp == IMPELLER_BRAKE_PWM,
        "Post-Finish-Bar 240 PWM triggers in 2 frames (1.5 ms) seamlessly from Finish-Bar Pre-Short");

  // Advance past any remaining Stage 1 PRE_SH -> enters Stage 2 back-EMF-tracked gentle ramp-in!
  for (int k = 0; k < 200 && sprintPhase == PHASE_FINISH_SHORT_PRE; k++) stepOnce();
  CHECK(sprintPhase == PHASE_FINISH_REV && outputPWML < 0 && outputPWML >= -25 &&
        outputPWMR == outputPWML && outputPWMImp == IMPELLER_BRAKE_PWM,
        "Stage 2 starts back-EMF-tracked reverse ramp ultra-gently (>= -25 PWM on tick 1, zero brush shock)");

  // Advance mid Stage 2 -> reaches stronger reverse braking plateau, then tapers toward Stage 3
  int minRevSeen = 0;
  for (int k = 0; k < 500 && sprintPhase == PHASE_FINISH_REV; k++) {
    stepOnce();
    if (outputPWML < minRevSeen) minRevSeen = outputPWML;
  }
  CHECK(minRevSeen <= -120 && minRevSeen >= CONTROL_MAX_PWM_BACKWARD,
        "Stage 2 reaches full scaled reverse peak within safe CONTROL_MAX_PWM_BACKWARD cap");

  // Stage 3 electromagnetic short-brake hold (INH=1, PWM=0, vacuum=215)!
  CHECK(sprintPhase == PHASE_FINISH_HOLD && TestBoard::motorDriverEnabled &&
        OCR1A == 0 && OCR1B == 0 && outputPWMImp == IMPELLER_BRAKE_PWM,
        "Stage 3 holds active coil short-brake (INH=1, 0 PWM) + 215 PWM vacuum clamp");

  // ZERO EEPROM writes during RUN/braking!
  CHECK(TestBoard::eepromWriteCount == 0, "Zero EEPROM writes occur during RUN or active braking");

  // Advance past Stage 3 (400 ms @ 750 us -> ~534 ticks) -> Stage 4 complete shutdown (INH=0, impeller=0)!
  for (int k = 0; k < 800 && isRunning; k++) stepOnce();
  CHECK(!isRunning && !TestBoard::motorDriverEnabled && OCR2A == 0 && runStopReason == 5,
        "Stage 4 cuts drivers & impeller cleanly once dead stopped (stopReason=5)");

  // Post-run EEPROM flush writes valid ATLS Mode 5 + VLX1 trailer + ADC6/7 X-ray block (0x5A)!
  flushRunFlightLogToEEPROM();
  CHECK(TestBoard::eeprom[0] == 'A' && TestBoard::eeprom[1] == 'T' &&
        TestBoard::eeprom[2] == 'L' && TestBoard::eeprom[3] == 'S' &&
        TestBoard::eeprom[5] == 5 && TestBoard::eeprom[6] > 10 &&
        TestBoard::eeprom[11] == 5 &&
        TestBoard::eeprom[960] == 'V' && TestBoard::eeprom[964] == 240 &&
        TestBoard::eeprom[984] == 0xA5 && TestBoard::eeprom[985] == VELOX_FW_REV &&
        TestBoard::eeprom[986] == 0x5A && TestBoard::eeprom[1001] == brakePreShortMs,
        "Post-run EEPROM blackbox flushes valid ATLS v1 Mode 5 + VLX1 + 0x5A ADC6/7 brake telemetry");
}

static void testMebstartAndSafety() {
  printf("--- Suite 3: MEBSTART Instant Drag-Launch & Safety Interlocks ---\n");
  setupCal();
  velocityPWM = BASE_VELOCITY_PWM;  // 150

  static bool sawFastLaunch = false, sawParallelRamp = false, sawLockout = false, sawFalseGlitchStart = false;
  static int armedSpeed = 0;
  static uint64_t launchMs = 0;
  sawFastLaunch = sawParallelRamp = sawLockout = sawFalseGlitchStart = false;
  armedSpeed = 0;
  launchMs = 0;

  TestBoard::setMebstartActive(true);  // stuck LOW at power-on!
  TestBoard::stopAtUs = 4000000ULL;
  TestBoard::pollAdvanceUs = 100;

  TestBoard::clockPollHook = []() {
    const uint64_t ms = TestBoard::nowUs / 1000ULL;
    setPat(".......##.......");
    // 0..80ms: stuck LOW -> WAIT_IDLE must block!
    if (ms < 80) { TestBoard::setMebstartActive(true); return; }
    // 80..180ms: 5V idle -> enters ARMED
    if (ms < 180) { TestBoard::setMebstartActive(false); return; }
    // 180..210ms: press SW2 once -> 150 -> 160
    if (ms < 210) { TestBoard::setSW2(true); return; }
    if (ms < 350) { TestBoard::setSW2(false); armedSpeed = velocityPWM; return; }
    // 350..365ms: 15ms EMI LOW glitch (< 30ms) -> MUST NOT start!
    if (ms < 365) { TestBoard::setMebstartActive(true); return; }
    if (ms < 400) {
      TestBoard::setMebstartActive(false);
      if (isRunning) sawFalseGlitchStart = true;
      return;
    }
    // 400..900ms: real START -> MUST launch immediately (~430ms, ZERO 1000ms standstill!)
    if (ms < 900) {
      TestBoard::setMebstartActive(true);
      if (isRunning && launchMs == 0) launchMs = ms;
      if (ms >= 460 && ms <= 520 && isRunning && TestBoard::motorDriverEnabled && OCR2A > 0 && OCR2A < IMPELLER_RUN_PWM) {
        sawParallelRamp = true;
      }
      if (ms >= 480 && isRunning && TestBoard::motorDriverEnabled && outputPWML > 0) {
        sawFastLaunch = true;
      }
      return;
    }
    // 900..1500ms: referee STOP -> 80ms confirm + 300ms brake -> permanent lockout!
    if (ms < 1500) { TestBoard::setMebstartActive(false); return; }
    // 1500..2100ms: 3rd press during lockout MUST be ignored!
    if (ms < 2100) {
      TestBoard::setMebstartActive(true);
      if (!isRunning && !TestBoard::motorDriverEnabled && OCR2A == 0) sawLockout = true;
      return;
    }
    throw SimStopException{};
  };

  try { run(); } catch (const SimStopException &) {}
  TestBoard::clockPollHook = 0;

  CHECK(armedSpeed == BASE_VELOCITY_PWM + VELOCITY_PWM_STEP, "ARMED SW2 increments speed cleanly (+10 PWM)");
  CHECK(!sawFalseGlitchStart, "15ms EMI LOW glitch rejected (< 30ms confirm)");
  CHECK(launchMs > 0 && launchMs < 460 && sawFastLaunch,
        "IZTECH START launches IMMEDIATELY (<60 ms total, ZERO 1000 ms standstill pre-vacuum!)");
  CHECK(sawParallelRamp, "Impeller ramps in parallel during launch (no standstill wait)");
  CHECK(sawLockout, "Referee STOP locks robot permanently (ignores 3rd press)");

  // Referee STOP DURING autonomous finish braking (Stage 2 reverse) MUST cut power immediately!
  {
    setupCal();
    velocityPWM = 210;
    runInit();
    TestBoard::setMebstartActive(true);  // START held LOW
    setPat(".......##.......");
    for (int k = 0; k < 1250; k++) stepOnce();
    // Trigger finish braking and enter PHASE_FINISH_REV (Stage 1 PRE_SH is ~67 ms @ 210 PWM -> ~90 steps)
    setPat("................");
    for (int k = 0; k < FINISH_WHITE_CONFIRM_FRAMES; k++) stepOnce();
    for (int k = 0; k < 160 && sprintPhase != PHASE_FINISH_REV; k++) stepOnce();
    CHECK(sprintPhase == PHASE_FINISH_REV, "Entered PHASE_FINISH_REV before remote STOP test");

    // Referee presses STOP (5V HIGH) during Stage 2 reverse braking!
    TestBoard::setMebstartActive(false);
    for (int k = 0; k < 140 && isRunning; k++) {
      TestBoard::nowUs += CONTROL_LOOP_PERIOD_US;
      serviceRunControl();
    }
    CHECK(!isRunning && !TestBoard::motorDriverEnabled && OCR2A == 0,
          "Referee STOP during autonomous finish braking cuts reverse motors & turbine immediately!");
  }

  // 3S thermal/runaway safety guard (MAX_RUN_SAFETY_MS = 7000 ms <= 8s thermal limit!)
  setupCal();
  velocityPWM = 150;
  runInit();
  setPat(".......##.......");
  int thermalSteps = 0;
  for (int k = 0; k < 11000 && isRunning; k++) {
    stepOnce();
    thermalSteps++;
  }
  CHECK(!isRunning && !TestBoard::motorDriverEnabled && OCR2A == 0 && thermalSteps < 10000,
        "7s runaway/3S thermal guard cuts motors and turbine strictly inside 8s thermal limit");

  // Startup no-line failsafe (NO_LINE_START_FAILSAFE_MS = 500 ms): placed off-line on white -> aborts at ~500 ms!
  {
    setupCal();
    velocityPWM = 210;
    runInit();
    setPat("................");  // NEVER sees black line!
    for (int k = 0; k < 2000 && isRunning; k++) {
      stepOnce();
    }
    CHECK(!isRunning && !TestBoard::motorDriverEnabled && OCR2A == 0 &&
          elapsedTime >= NO_LINE_START_FAILSAFE_MS && elapsedTime <= NO_LINE_START_FAILSAFE_MS + 5UL,
          "Startup no-line failsafe aborts cleanly at 500 ms instead of running blind for 7s");
  }

  // Mid-ramp finish brake speed scaling & 3S v5.2 Back-EMF-matched progressive zero-recoil scaling!
  {
    setupCal();
    velocityPWM = 150;
    runInit();
    velPWMDecrement = 70;  // mid-ramp actual speed = 80 PWM
    enterAutonomousFinishBrake();
    CHECK(brakeReverseStartPWM >= 55 && brakeReverseStartPWM <= 64 &&
          brakeReversePeakPWM >= 74 && brakeReversePeakPWM <= 82,
          "Mid-ramp finish brake scales progressive start/end PWM cleanly by actual ramped speed");

#if BATTERY_CELLS == 3
    // Verify 3S v5.3 motor-safe Finish-Bar Instant Pre-Short + Back-EMF progressive profile:
    //   150 PWM: PRE=4ms (0ms post-bar), R=7ms,  -110 -> -144 (H=86ms),  T=20ms -> REV=113ms
    //   180 PWM: PRE=4ms (0ms post-bar), R=8ms,  -128 -> -172 (H=102ms), T=21ms -> REV=131ms
    //   210 PWM: PRE=5ms (0ms post-bar), R=10ms, -128 -> -201 (H=119ms), T=22ms -> REV=151ms
    //   250 PWM: PRE=7ms (2ms post-bar), R=13ms, -106 -> -204 (H=142ms), T=24ms -> REV=179ms
    setupCal(); velocityPWM = 150; runInit(); velPWMDecrement = 0; enterAutonomousFinishBrake();
    CHECK(brakeClearDelayMs == 0 && brakePreShortMs == 4UL && brakeReverseRampInMs == 7UL &&
          brakeReverseStartPWM == 110 && brakeReversePeakPWM == 144 && brakeReverseTotalMs == 113UL,
          "3S @ 150 PWM: PRE=4ms (barless), R=7ms, progressive -110->-144, REV=113ms");

    setupCal(); velocityPWM = 180; runInit(); velPWMDecrement = 0; enterAutonomousFinishBrake();
    CHECK(brakeClearDelayMs == 0 && brakePreShortMs == 4UL &&
          brakeReverseRampInMs == 8UL && brakeReverseStartPWM == 128 &&
          brakeReversePeakPWM == 172 && brakeReverseTotalMs == 131UL,
          "3S @ 180 PWM: PRE=4ms, R=8ms, progressive -128->-172, REV=131ms");

    setupCal(); velocityPWM = 210; runInit(); velPWMDecrement = 0;
    // Simulate 5 ms of Finish-Bar Instant Pre-Short already completed on the bar!
    finishBarPreShortActive = true;
    finishBarPreShortStartMs = currentTime;
    currentTime += 5UL;
    enterAutonomousFinishBrake();
    CHECK(brakeClearDelayMs == 0 && brakePreShortMs == 0UL && sprintPhase == PHASE_FINISH_REV &&
          brakeReverseRampInMs == 10UL && brakeReverseStartPWM == 128 &&
          brakeReversePeakPWM == 201 && brakeReverseTotalMs == 151UL,
          "3S @ 210 PWM after 5ms Finish-Bar Pre-Short: remPRE=0ms -> INSTANT Stage 2 (-128->-201, 151ms)!");

    setupCal(); velocityPWM = 250; runInit(); velPWMDecrement = 0; enterAutonomousFinishBrake();
    CHECK(brakePreShortMs == 7UL && brakeReverseRampInMs == 13UL &&
          brakeReverseStartPWM == 106 && brakeReversePeakPWM == 204 &&
          brakeReverseTotalMs == 179UL,
          "3S @ 250 PWM: drops high-speed entry to -106 (V_net <= 14.4V!), ramps to -204, REV=179ms");
#endif
  }

  // Verify calm-gated center corridor + 10-frame velocity D DOES NOT clip active recovery crossings
  // (exact 115734.bin #7/#12 regression: crossing S6..S7 at 60 units/frame gets unclipped D-braking!)
  {
    setupCal();
    velocityPWM = 150;
    runInit();
    velPWMDecrement = 0;
    // Start off-center at S3..S4 (-4000) and sweep rapidly across center to S6..S7 (-1000)
    setPat("...##...........");
    stepOnce();
    setPat("....##..........");
    for (int k = 0; k < 4; k++) stepOnce();
    setPat(".....##.........");
    for (int k = 0; k < 4; k++) stepOnce();
    setPat("......##........");  // S6..S7 (err=-1000), moving fast rightward!
    stepOnce();
    CHECK(centerCalmFrames < CENTER_CALM_CONFIRM_FRAMES && outputPWML > outputPWMR,
          "115734.bin #7 regression: fast rightward return across S6..S7 counter-steers RIGHT (L > R, unclipped D!)");
  }

  // Defense-in-depth: disableMotorDrivers() must also zero OCR2A directly!
  {
    setupCal();
    setPWM_Impeller(215);
    disableMotorDrivers();
    CHECK(OCR2A == 0 && !TestBoard::motorDriverEnabled, "IZTECH disableMotorDrivers() zeroes OCR2A and INH");
  }

  // 32-bit micros() unsigned wrap-around safety test
  {
    setupCal();
    TestBoard::nowUs = 0xFFFFFF00ULL;
    velocityPWM = 180;
    runInit();
    setPat(".......##.......");
    for (int k = 0; k < 25; k++) stepOnce();
    CHECK(isRunning && !sensorReadFault, "IZTECH micros() 32-bit unsigned rollover handled with zero fault");
  }

  // ADC fault cutoff
  setupCal();
  runInit();
  TestBoard::adcStuck = true;
  stepOnce();
  CHECK(sensorReadFault && !isRunning && !TestBoard::motorDriverEnabled, "ADC fault cuts motors immediately");

  // Calibration gate regression: weaker outer sensor (contrast 50 vs median 200) MUST pass,
  // missed/dead sensor (contrast 20) MUST fail, dim uniform vinyl (contrast 35) MUST pass.
  {
    setupCal();
    maxSensorValues[0] = 61;  // contrast 50 vs median 200
    computeSensorCalibrationTables();
    CHECK(calibrationValid(), "IZTECH: weaker edge sensor (contrast 50 vs median 200) accepted");
    maxSensorValues[0] = 31;  // contrast 20 < CAL_MIN_CONTRAST(30)
    computeSensorCalibrationTables();
    CHECK(!calibrationValid(), "IZTECH: missed/dead sensor (contrast 20 < 30) rejected");
    for (int i = 0; i < TOTAL_SENSORS; i++) {
      minSensorValues[i] = 30;
      maxSensorValues[i] = 65;
    }
    computeSensorCalibrationTables();
    CHECK(calibrationValid(), "IZTECH: dim uniform vinyl (contrast 35 on all 16) accepted");
  }

  // WAIT_IDLE stuck-LOW diagnostic (>300 ms): LED1 blinks slowly while D4 stays LOW,
  // then clears immediately and enters ARMED once D4 returns HIGH.
  {
    setupCal();
    isRunning = false;
    velocityPWM = BASE_VELOCITY_PWM;
    static bool sawIdleWarnLed1 = false;
    static bool sawArmedAfterRelease = false;
    sawIdleWarnLed1 = false;
    sawArmedAfterRelease = false;

    TestBoard::setMebstartActive(true);
    TestBoard::stopAtUs = 1200000ULL;
    TestBoard::pollAdvanceUs = 100;
    TestBoard::clockPollHook = []() {
      const uint64_t ms = TestBoard::nowUs / 1000ULL;
      setPat(".......##.......");
      if (ms < 450) {
        TestBoard::setMebstartActive(true);
        if (ms >= 350 && (PORTB & (1 << PORTB0)) != 0) sawIdleWarnLed1 = true;
        return;
      }
      if (ms < 600) {
        TestBoard::setMebstartActive(false);
        if (ms >= 520 && (PORTD & (1 << PORTD2)) != 0 && (PORTB & (1 << PORTB0)) == 0) {
          sawArmedAfterRelease = true;
        }
        return;
      }
      throw SimStopException{};
    };
    try { run(); } catch (const SimStopException &) {}
    TestBoard::clockPollHook = 0;
    CHECK(sawIdleWarnLed1 && sawArmedAfterRelease,
          "IZTECH: WAIT_IDLE blinks LED1 warning after 300ms stuck-LOW and clears cleanly into ARMED");
  }
}

int main() {
  testDragRacePhysics();
  testFinishTriggerAndStages();
  testMebstartAndSafety();

  printf("\n========================================\n");
  printf("IZTECH TOTAL: %d passed, %d failed\n", g_pass, g_fail);
  printf("========================================\n");
  return g_fail == 0 ? 0 : 1;
}
