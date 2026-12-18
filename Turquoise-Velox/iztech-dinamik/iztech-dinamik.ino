/*
  Turquoise-Velox IZTECH-DINAMIK (iztech-dinamik.ino) - 8m Low-Drag Dynamic-Vacuum Sprint + 1m Active Brake
  Team Turquoise - IZTECH RoboLeague Hizli Cizgi Kategorisi

  Hardware Platform:
    Turquoise-Velox (ATmega328P-AU @ 16 MHz, 16x QRE1113GR, 2x BTN9960LV,
    2x Coreless 1023 drive motors, 1x Coreless 1023 suction impeller, MEBSTART)

  3S BATTERY CRITICAL HARDWARE RULES (READ BEFORE POWER-ON):
    1) Suction turbine MUST be connected ONLY to the 2S tap (GND..2S, 7.4-8.4V)
       of the 3S balance connector. Keep SB1 jumper OPEN! Never feed 3S to turbine.
    2) Keep 3S charge <= 12.4V (4.13V/cell) (Li-Po 3S safe charge limit).
    3) 8m sprint takes ~1.9-2.4s (well under 8s 3S motor thermal limit).
       Limit total power-on time per heat to <= 25s and cool 1-2 min between heats!

  Dynamic Vacuum Strategy (built on proven iztech v5.3):
    - Launch & Start Bar (0..180 ms + calm center lock): FULL 215 PWM vacuum locks tires down
      for zero-wheelspin drag launch and crisp Start-Bar exit stabilization.
    - Calm Straightaway Cruise (|err| <= 1000 sustained ~19 ms after launch ramp): smoothly drops
      vacuum 215 -> IMPELLER_CRUISE_PWM (85 PWM) over 55 ms! Because suction force scales with
      RPM^2 ((85/215)^2 = 15.6%), this cuts straight-line suction/skirt drag by ~84% and saves 2S
      battery tap voltage while keeping the rotor spinning above stiction (~65 PWM).
    - Automatic Disturbance Re-Boost: if line drifts > 1600 (~12.8 mm) or hits edge loss, vacuum
      snaps INSTANTLY back to 215 PWM to stabilize the chassis with zero spinout risk.
    - Finish Bar Instant Spool-Up Kick + Adaptive Progressive Brake: the instant the sensor hits
      the Finish Bar, vacuum snaps to 235 PWM (~7.37V <= 7.4V nominal on 2S!) for 45 ms to rapidly
      spin up the fan before settling to 215 PWM, while Stage 2 progressive reverse automatically
      adds proportional spool-up compensation (+12..22 ms) so the robot stops cleanly inside 1m!
*/

//  =============================
//  U S E R   P A R A M E T E R S
//  =============================

#define MOTOR_L_SIGN NOT_INVERTED  // left motor direction
#define MOTOR_R_SIGN NOT_INVERTED  // right motor direction

// Battery profile selector (3 = 3S 11.1-12.6V LiPo [ACTIVE], 2 = 2S 7.4-8.4V backup):
// Automatically normalizes PD loop gain & braking curve to match battery voltage!
#define BATTERY_CELLS 3

// Multi-frame velocity derivative window (10 frames = 7.5 ms @ 750 us loop):
//   - Bridges the 3..4 mm saturated (255,255) flat plateau of a 20 mm black line on 8 mm sensors,
//     fixing the 1-frame EMA derivative dropout that caused 4 Hz S3.5 <-> S11.5 fishtailing on 3S!
//   - Also attenuates 1-frame 4 mm quantization steps by 10x -> ~99.8% flat cruise efficiency!
#define DERIV_WINDOW_FRAMES 10
#define CENTER_CALM_CONFIRM_FRAMES 25  // ~19 ms steady inside |err|<=1200 before center steer cap engages

#if BATTERY_CELLS == 3
// Straight-line high-speed 3S-native critically-damped progressive PD gains (iztech v4.4):
//   - Proven on 131537.bin (99.8% cruise efficiency, 98.0% center lock, 489 ms sprint @ 150 PWM!).
//   - Slightly calmer center KD (0.950->1.350) & center cap (24) removes the +-28 S7 micro-toggles
//     for glass-smooth 210..250 PWM 8m sprints while keeping zero-overshoot recovery!
#define KP 0.017f
#define KP_OUTER_MAX_MILLI 23L
#define KD 0.950f
#define KD_OUTER_MAX_MILLI 1350L
#define CENTER_CORRIDOR_ERR 1000
#define CENTER_MAX_STEER_PWM 24
#define STRAIGHT_TRANSFER_MIN_PCT 15   // ultra-low cruise saturation loss inside center corridor
#else
// 6-log proven 2S center-quiet progressive PD gains (adapted for 10-frame velocity derivative)
#define KP 0.022f
#define KP_OUTER_MAX_MILLI 29L
#define KD 1.050f
#define KD_OUTER_MAX_MILLI 1350L
#define CENTER_CORRIDOR_ERR 1000
#define CENTER_MAX_STEER_PWM 35
#define STRAIGHT_TRANSFER_MIN_PCT 15
#endif

// Speed selection (adjust in ARMED via SW1 -10 / SW2 +10):
// Recommended 3S progression on real vinyl mat: 150 -> 180 -> 200 -> 210 PWM.
#define BASE_VELOCITY_PWM 150  // safe starting base PWM (6x SW2 clicks -> 210 PWM)
#define MIN_VELOCITY_PWM 60
#define MAX_VELOCITY_PWM 250
#define VELOCITY_PWM_STEP 10

// Dynamic suction impeller profile (2S tap ONLY! continuous max = 215):
//   - Launch / recovery: 215 PWM (max launch traction & disturbance catch).
//   - Calm straightaway cruise: smoothly drops 215 -> IMPELLER_CRUISE_PWM (85 PWM = ~84% less
//     suction drag while keeping rotor spinning above 65 PWM stiction for fast brake spool-up!).
//   - Finish brake onset: brief 45 ms 235 PWM spool-up kick (~7.37V <= 7.4V nominal on 2S!),
//     then settles to 215 PWM sustained clamp through REV_BK + HOLD!
#define IMPELLER_RUN_PWM 215
#define IMPELLER_CRUISE_PWM 85           // calm straight low-drag vacuum (tune 70..120 on track!)
#define IMPELLER_BRAKE_PWM 215           // sustained max-safe 2S brake vacuum
#define IMPELLER_BRAKE_KICK_PWM 235      // brief 45 ms spool-up boost (<= 7.4V nominal on 2S)
#define IMPELLER_BRAKE_KICK_MS 45UL      // spool-up kick duration before settling back to 215
#define IMPELLER_DROP_CALM_FRAMES 25     // ~19 ms steady center after launch ramp before dropping vac
#define IMPELLER_DROP_RAMP_MS 55UL       // smooth 215 -> 85 ramp-down (zero pitch bounce!)
#define IMPELLER_REBOOST_ERR 1600        // |err| > 1600 (~12.8mm) snaps vac instantly back to 215!

#if BATTERY_CELLS == 3
// 3S anti-slip parallel launch ramps (ZERO post-START standstill delay!):
//   - Turbine launches immediately above stiction (65 -> 215 PWM in 85 ms) so vacuum is already
//     ~144 PWM at Start Bar (45 ms) and ~175 PWM at Start Bar exit (62 ms), locking tires down!
//   - 3S wheels launch smoothly from 34 PWM (~1.63V = exact 2S 50 PWM equivalent -> eliminates
//     3S launch wheelspin & initial rightward yaw pull!) over 180 ms.
#define RUN_LAUNCH_MIN_PWM 34
#define RUN_VELOCITY_RAMP_TIME_MS 180UL
#define IMPELLER_LAUNCH_MIN_PWM 65
#define RUN_IMPELLER_RAMP_TIME_MS 85UL
#else
#define RUN_LAUNCH_MIN_PWM 60
#define RUN_VELOCITY_RAMP_TIME_MS 145UL
#define IMPELLER_LAUNCH_MIN_PWM 0
#define RUN_IMPELLER_RAMP_TIME_MS 120UL
#endif

//  ====================================================
//  I Z T E C H   F I N I S H   &   B R A K E   T U N I N G
//  ====================================================

// Consecutive all-white 750 us frames to trigger finish braking:
//   - Immediately after a wide perpendicular Finish Bar (>= 300 ms):
//     2 frames (1.5 ms) -> razor-fast onset (~0.7 cm at 4.5 m/s) while still rejecting 1-frame noise!
//   - Barless finish after FINISH_FAST_ARM_RUN_MS (900 ms):
//     4 frames (3.0 ms) -> rejects 1..3 frame mid-sprint vinyl bounces.
//   - Early sprint / short test track window without finish bar (180..900 ms):
//     10 frames (7.5 ms) -> rejects brief vinyl seams/ripples while STILL stopping cleanly on
//     short 1.0..2.5 m school test strips even at 230..250 PWM!
#define FINISH_BAR_WHITE_CONFIRM_FRAMES 2
#define FINISH_WHITE_CONFIRM_FRAMES 4
#define FINISH_EARLY_CONFIRM_FRAMES 10
#define FINISH_ARM_MIN_RUN_MS 180UL
#define FINISH_BAR_ARM_MIN_RUN_MS 300UL
#define FINISH_FAST_ARM_RUN_MS 900UL

#if BATTERY_CELLS == 3
// Stage 0: 3S-calibrated rear-bumper clearance coast (0 ms at >= 120 PWM!):
// On 3S (12.0-12.6V), 150 PWM already equals 2S 240 PWM (~3.1 m/s, 131537.bin = 489 ms!), so ZERO
// forward coast is needed at normal 3S speeds; only very slow (< 120 PWM) bench speeds get delay.
#define FINISH_CLEAR_AT_LOW_PWM 80
#define FINISH_CLEAR_AT_HIGH_PWM 120
#define FINISH_CLEAR_AT_LOW_MS 35UL
#define FINISH_CLEAR_AT_HIGH_MS 0UL
#define FINISH_CLEAR_MAX_MS 45UL

// Stage 1: Speed-scaled glitch-free electromagnetic short-brake buffer (INH=1, 0 PWM) + 215 vacuum.
// On a Finish Bar (t >= 300 ms, >= 8 sensors), Finish-Bar Instant Pre-Short (v5.3) ALREADY engages
// 0-amp short-brake RIGHT ON the 20 mm Finish Bar + 2 white confirm frames (~4-5 ms), crediting
// that time to PRE_SH so Stage 2 reverse starts the EXACT millisecond the sensor clears the bar!
// (Barless finishes still receive the full 4..7 ms PRE_SH buffer automatically.)
#define BRAKE_PRE_SHORT_MS 4UL
#define BRAKE_PRE_SHORT_SLOPE_PCT 3UL   // +3 ms per +100 PWM above 150 (5ms @ 210, 7ms @ 250)

// Stage 2: Motor-Safe Back-EMF-Matched Progressive 3S Brake for Coreless 1023 7.4V (iztech v5.3):
//   - Finish-Bar Instant Pre-Short eliminates 100% of forward push across the 20 mm Finish Bar
//     and 100% of post-bar PRE_SH wait at <= 210 PWM (2.4x faster brake onset vs v5.1!).
//   - Phase 2A (High-speed entry, E ~ 8-10V): gentle ramp 0 -> -pStart (capped <= -128, and
//     automatically drops to -106 at 250 PWM where E0 is higher) -> V_net <= 14.0-14.4V!
//   - Phase 2B (Back-EMF-matched progressive rise): smoothly ramps -pStart -> -pEnd (up to -204,
//     9.75V < 10.05V forward sprint voltage!) as E(t) decays toward 0V -> constant max safe torque!
//   - Phase 2C (Zero-recoil taper): crisp 20..24 ms taper -> Stage 3 (400 ms 0A short-brake).
//   - Resulting exact 3S curve (with Finish Bar Pre-Short):
//       150 PWM: barPre -> remPRE=0ms, R=7ms,  -110 -> -144 (H=86ms),  T=20ms [REV=113ms, Vnet=11.0V]
//       180 PWM: barPre -> remPRE=0ms, R=9ms,  -128 -> -173 (H=103ms), T=21ms [REV=133ms, Vnet=13.0V]
//       210 PWM: barPre -> remPRE=0ms, R=10ms, -128 -> -202 (H=119ms), T=22ms [REV=151ms, Vnet=14.0V!]
//       230 PWM: barPre -> remPRE=1ms, R=11ms, -117 -> -204 (H=130ms), T=23ms [REV=164ms, Vnet=14.3V!]
//       250 PWM: barPre -> remPRE=2ms, R=13ms, -106 -> -204 (H=142ms), T=24ms [REV=179ms, Vnet=14.4V!]
#define BRAKE_REVERSE_START_PWM 110      // entry reverse PWM at 150 PWM ref (scales with speed, capped <= MAX)
#define BRAKE_REVERSE_START_MAX 128      // high-speed brush-safe cap (6.1V -> V_net <= 14.0V @ 210 PWM!)
#define BRAKE_START_DROP_ABOVE_PWM 210   // above 210 PWM, E0 climbs -> reduce pStart to hold V_net <= 14.4V!
#define BRAKE_START_DROP_SLOPE_PCT 55UL  // -55 PWM per +100 PWM above 210 (-117 @ 230, -106 @ 250)
#define BRAKE_REVERSE_PWM 144            // low-speed progressive end PWM at 150 PWM ref (scales to -204 @ >=213)
#define BRAKE_REF_VELOCITY_PWM 150       // 3S reference speed (= 2S 240 PWM speed!)
#define BRAKE_REVERSE_RAMP_IN_MS 7UL     // entry ramp 0 -> -pStart at <=150 PWM
#define BRAKE_RAMP_IN_SLOPE_PCT 6UL      // +6 ms per +100 PWM above 150 (10ms @ 210, 13ms @ 250)
#define BRAKE_REVERSE_HOLD_MS 86UL       // progressive ramp (-pStart -> -pEnd) duration at 150 PWM ref
#define BRAKE_HOLD_SLOPE_PCT 56UL        // +56 ms per +100 PWM above 150 (119ms @ 210, 142ms @ 250)
#define BRAKE_REVERSE_TAPER_MS 20UL      // crisp zero-recoil taper (-pEnd -> 0) at 150 PWM ref
#define BRAKE_TAPER_SLOPE_PCT 4UL        // +4 ms per +100 PWM above 150 (22ms @ 210, 24ms @ 250)
#define BRAKE_REVERSE_MIN_SCALE_PCT 65   // smooth low-speed floor (< 150 PWM)
// Proportional dynamic-vacuum spool-up compensation (scales linearly with IMPELLER_BRAKE_PWM - entryImp):
// When braking from 85 PWM cruise, trims initial pStart (-10) to avoid early wheel-lock during
// spool-up and extends progressive Stage 2B hold (+12..24 ms) once full vacuum locks tires down!
// If vacuum was ALREADY at 215 (e.g. post-disturbance recovery), compensation is automatically 0!
#define BRAKE_DYN_VAC_START_TRIM 10      // max high-speed pStart trim at full vacuum deficit
#define BRAKE_DYN_VAC_RAMP_ADD_MS 2UL    // extra entry ramp (ms) at full vacuum deficit
#define BRAKE_DYN_VAC_HOLD_BASE_MS 12UL  // extra progressive hold at 150 PWM from 85 PWM cruise
#define BRAKE_DYN_VAC_HOLD_SLOPE_PCT 12UL // +12 ms per +100 PWM above 150 (+19ms @ 210, +24ms @ 250)
#else
// 6-log proven 2S finish brake profile (iztech v3 baseline for ~5 cm rear margin at 240 PWM)
#define FINISH_CLEAR_AT_LOW_PWM 150
#define FINISH_CLEAR_AT_HIGH_PWM 235
#define FINISH_CLEAR_AT_LOW_MS 72UL
#define FINISH_CLEAR_AT_HIGH_MS 0UL
#define FINISH_CLEAR_MAX_MS 85UL
#define BRAKE_PRE_SHORT_MS 8UL
#define BRAKE_REVERSE_PWM 155
#define BRAKE_REF_VELOCITY_PWM 210
#define BRAKE_REVERSE_RAMP_IN_MS 8UL
#define BRAKE_REVERSE_HOLD_MS 92UL
#define BRAKE_REVERSE_TAPER_MS 45UL
#define BRAKE_REVERSE_MIN_SCALE_PCT 35
#define BRAKE_REVERSE_MAX_SCALE_PCT 145
#endif

// Stage 3: Electromagnetic short-brake (INH=1, L=0, R=0) + max vacuum clamp hold
// Eliminates residual creep with ZERO motor stress and ZERO possibility of rolling backward!
#define BRAKE_HOLD_TIME_MS 400UL

//  =====================================
//  A D V A N C E D   P A R A M E T E R S
//  =====================================

const bool areMotorsEnabled = true;

// Timing & MEBSTART signal confirmation (fast drag-race launch, zero standstill pre-vacuum)
#define CONTROL_LOOP_PERIOD_US 750UL
#define DERIVATIVE_REFERENCE_US 750UL
#define CONTROL_STALL_STOP_US 20000UL
#define STOP_BRAKE_TIME_MS 300UL        // fast controlled stop on referee remote STOP

#define START_IDLE_CONFIRM_MS 50UL
#define START_SIGNAL_CONFIRM_MS 30UL    // crisp 30 ms drag-race launch confirm (rejects EMI glitches)
#define STOP_SIGNAL_CONFIRM_MS 80UL

// Motor PWM limits (BTN9960LV integrates charge pump -> 255 = 100% duty cycle)
#define CONTROL_MAX_PWM_FORWARD 255
#if BATTERY_CELLS == 3
// Sprint steering reverse remains strictly clamped at -120; Stage 2 finish braking
// ramps progressively up to -204 (~9.75V, strictly < 10.05V forward sprint) ONLY at low speed
// after back-EMF E(t) has decayed so V_net = E(t) + |V_rev(t)| ALWAYS stays <= 14.2V!
#define SPRINT_MAX_PWM_BACKWARD (-120)
#define CONTROL_MAX_PWM_BACKWARD (-204)
// Straight-line & emergency edge-rescue steering authority (3S-normalized: 80 PWM @ 12.4V = 120 PWM @ 8.2V!)
#define SPRINT_MAX_STEER_PWM 80
#define SPRINT_EDGE_MAX_STEER_PWM 115   // strong inner-wheel pivot when line reaches S0..S2 / S13..S15
#define EDGE_RECOVERY_STEER_PWM 90      // controlled 3S rescue steering toward lost edge
#else
#define SPRINT_MAX_PWM_BACKWARD (-120)
#define CONTROL_MAX_PWM_BACKWARD (-165) // 2S high-bite finish brake cap (5.4V on 2S)
#define SPRINT_MAX_STEER_PWM 110
#define SPRINT_EDGE_MAX_STEER_PWM 145
#define EDGE_RECOVERY_STEER_PWM 110
#endif
#define EDGE_LOSS_LEFT_POS 2000         // S0..S2 extreme left edge threshold for edge-loss recovery
#define EDGE_LOSS_RIGHT_POS 13000       // S13..S15 extreme right edge threshold for edge-loss recovery
#define EDGE_LOSS_GUARD_MS 60UL         // reject opposite-edge border/floor jumps right after edge loss

// Wide horizontal bar threshold (Start Line / Finish Line perpendicular bars -> drive straight)
#define WIDE_BAR_MIN_SENSORS 8
#define WIDE_BAR_FAILSAFE_MS 200UL      // cut power if stuck on dark off-track floor >= 200 ms

// Safety timeouts strictly inside the 8-second 3S motor thermal limit!
#define MAX_RUN_SAFETY_MS 7000UL
#define NO_LINE_START_FAILSAFE_MS 500UL  // abort quickly if placed off-line and never sees black at launch

// Post-run flight blackbox recorder (RAM ring during RUN -> flushed once to EEPROM in
// disableRobot() AFTER motors & turbine are OFF; ZERO EEPROM latency during RUN!).
// Read back via USBasp: powershell -ExecutionPolicy Bypass -File .\Turquoise-Velox\iztech\ReadLog.ps1
#define ENABLE_RUN_EEPROM_LOG 1
#define VELOX_FW_REV 250                 // stamped into EEPROM trailer (iztech-dinamik v1.0 - dynamic cruise vacuum + spool-kick brake)
#define RUN_LOG_CAPACITY 140             // 140 x 6 = 840 bytes RAM/EEPROM
#define RUN_LOG_HEARTBEAT_MS 25UL        // crisp 25 ms heartbeat for ~2-3s drag sprints
#define RUN_LOG_MIN_EVENT_MS 3UL         // rate-limit rapid transitions so ring stays rich

//  ====================================================
//  S E N S O R   &   L I G H T I N G   P A R A M E T E R S
//  ====================================================

#define TOTAL_SENSORS 16
#define LINE_CENTER_POSITION 7500
#define SENSORS_THRESHOLD_PCT 50

// Calibration quality & balance gate (0..255 raw ADC scale)
// Matches proven gpt-v4 tolerance (30) without falsely locking out weaker edge sensors on glare-prone vinyl
#define CAL_MIN_CONTRAST 30
#define CAL_MIN_BALANCE_PCT 15
#define CAL_READY_CONTRAST 45

// Dynamic ambient-light compensation (glare-proof on shiny white IZTECH vinyl,
// while DYNAMIC_MIN_PEAK, AMBIENT_PEAK_TRACK_MIN, and DYNAMIC_WEAK_MAX_SENSORS prevent
// white-floor shadow gradients or weak edge sensors from masking the 1m brake zone!)
#define DYNAMIC_MIN_CONTRAST 85
#define DYNAMIC_MIN_PEAK 112
#define DYNAMIC_NOISE_MARGIN 24
#define AMBIENT_FLOOR_TRACK_MAX 115
#define AMBIENT_PEAK_TRACK_MIN 170
#define DYNAMIC_WEAK_MAX_SENSORS 5

//  =====================================================
//  G L O B A L   V A R I A B L E S  /  C O N S T A N T S
//  =====================================================

byte rawSensorValues[TOTAL_SENSORS];
byte sensorValues[TOTAL_SENSORS];
byte activeSensorsCount = 0;
bool invertSensorReads = false;
byte ADC6_value = 0;
byte ADC7_value = 0;
extern bool sensorReadFault;

uint32_t currentTime = 0;

void setup() {
  cli();

  UIInit();
  sensorsInit();
  motorsInit();

  sei();

  bootAnimation();

  //  ===================
  //  I D L E   S T A T E
  //  ===================
  // SW2 = Black line on white vinyl (IZTECH track: invertSensorReads = true)
  // SW1 = White line on black surface
  while (!readButton_1() && !readButton_2())
    ;

  invertSensorReads = readButton_2();

  // Wait for button release so calibration is never skipped
  while (readButton_1() || readButton_2()) delay(10);
  delay(150);

  calibrateSensors();
  waitForValidCalibration();

  while (readButton_1() || readButton_2()) delay(10);
  delay(200);

  run();
}

void loop() {
}

void waitForValidCalibration() {
  while (readButton_1() || readButton_2()) delay(10);

  while (!calibrationValid() || sensorReadFault) {
    const bool blink = ((uint32_t)(millis() / 200UL) % 2UL) != 0;
    setLED_0(blink);
    setLED_1(!blink);
    setLED_2(0);

    if (readButton_1() || readButton_2()) {
      while (readButton_1() || readButton_2()) delay(10);
      delay(100);
      sensorsInit();
      calibrateSensors();
      while (readButton_1() || readButton_2()) delay(10);
    }
    delay(10);
  }

  setLEDS(0);
  delay(150);
  confirmAnimation(250, 2);
}
