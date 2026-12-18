/*
  Motors.ino - Motor & Impeller Driver Module (Turquoise-Velox IZTECH)
  Hardware: 2x Infineon BTN9960LV (Timer1 ~20.05 kHz), 1x Impeller MOSFET (Timer2 ~31.37 kHz)
*/

#define INH 12
#define INL1 6
#define INL2 9
#define INR1 5
#define INR2 10
#define PWMC 11

#define T_WAKEUP_US 5
#define T_STBY_US 300

#define NOT_INVERTED 1
#define INVERTED (-1)

#define MOTORS_PWM_PULSE_MAX (400 - 1)
#define MOTORS_PWM_RESOLUTION 255

#define IMP_PWM_PULSE_MAX 0xFF
#define IMP_PWM_RESOLUTION 0xFF

// Track current direction pin states so polarity flips NEVER create a 50 us 100%-duty plug spike
// due to Timer1 double-buffered OCR1A/OCR1B updates!
static byte curInL1 = 0;
static byte curInR1 = 0;

void motorsInit() {
  pinMode(INH, OUTPUT);

  pinMode(INL1, OUTPUT);
  pinMode(INL2, OUTPUT);

  pinMode(INR1, OUTPUT);
  pinMode(INR2, OUTPUT);

  pinMode(PWMC, OUTPUT);

  digitalWrite(INH, 0);
  digitalWrite(INL1, 0);
  digitalWrite(INR1, 0);
  curInL1 = 0;
  curInR1 = 0;

  // Timer 1: Phase & Frequency Correct PWM, ICR1 = 399 (~20.05 kHz @ 16 MHz)
  TCCR1A = _BV(COM1A1) | _BV(COM1B1) | _BV(WGM11);
  TCCR1B = _BV(WGM13) | _BV(CS10);

  ICR1 = MOTORS_PWM_PULSE_MAX;
  OCR1A = 0;
  OCR1B = 0;

  // Timer 2: Phase Correct PWM (~31.37 kHz @ 16 MHz)
  TCCR2A = _BV(COM2A1) | _BV(WGM20);
  TCCR2B = _BV(CS20);

  OCR2A = 0;
}

void enableMotorDrivers() {
  digitalWrite(INH, 1);
  delayMicroseconds(T_WAKEUP_US);
}

void disableMotorDrivers() {
  digitalWrite(INH, 0);
  digitalWrite(INL1, 0);
  digitalWrite(INR1, 0);
  OCR1A = 0;
  OCR1B = 0;
  OCR2A = 0;
  curInL1 = 0;
  curInR1 = 0;
  delayMicroseconds(T_STBY_US);
}

// Active electromagnetic short-brake: keep BTN9960LV drivers enabled (INH=1)
// while tying both motor terminals LOW (0 PWM) atomically with ZERO 50 us polarity-flip glitch!
void engageShortBrake() {
  if (!areMotorsEnabled) return;
  digitalWrite(INH, 1);
#ifdef __AVR__
  uint8_t sreg = SREG;
  cli();
  // Pre-zero PORTB1/PB2 (INL2/INR2), then disconnect OC1A/OC1B & clear PD5/PD6 (INR1/INL1) atomically
  // so Motor R (INR1=1 during forward) NEVER gets a 50 us 100%-duty reverse spike on entry!
  PORTB &= (uint8_t)~(_BV(PB1) | _BV(PB2));
  TCCR1A &= (uint8_t)~(_BV(COM1A1) | _BV(COM1B1));
  PORTD &= (uint8_t)~(_BV(PD6) | _BV(PD5));
  OCR1A = 0;
  OCR1B = 0;
  TCNT1 = 0;
  TCCR1A |= (uint8_t)(_BV(COM1A1) | _BV(COM1B1));
  SREG = sreg;
#else
  digitalWrite(INL1, 0);
  digitalWrite(INR1, 0);
  OCR1A = 0;
  OCR1B = 0;
#endif
  curInL1 = 0;
  curInR1 = 0;
}

void setPWM_Impeller(int val) {
  if (!areMotorsEnabled) return;

  if (val < 0) val = 0;
  if (val > IMP_PWM_PULSE_MAX) val = IMP_PWM_PULSE_MAX;

  OCR2A = (uint8_t)val;
}

static inline void writeMotorLGlitchFree(byte newInL1, uint16_t newOcr) {
#ifdef __AVR__
  if (newInL1 != curInL1) {
    // Safe polarity flip: hold both terminals at matching rail (0V short-brake) for 1 Timer1 cycle
    // (55 us) so double-buffered OCR1A latches cleanly before OC1A re-attaches -> ZERO 50 us 42A spike!
    uint8_t sreg = SREG;
    cli();
    if (newInL1) {
      PORTB |= _BV(PB1);
      TCCR1A &= (uint8_t)~_BV(COM1A1);
      PORTD |= _BV(PD6);
    } else {
      PORTB &= (uint8_t)~_BV(PB1);
      TCCR1A &= (uint8_t)~_BV(COM1A1);
      PORTD &= (uint8_t)~_BV(PD6);
    }
    OCR1A = newOcr;
    SREG = sreg;
    delayMicroseconds(55);
    sreg = SREG;
    cli();
    TCCR1A |= _BV(COM1A1);
    SREG = sreg;
    curInL1 = newInL1;
    return;
  }
  OCR1A = newOcr;
#else
  digitalWrite(INL1, newInL1);
  OCR1A = newOcr;
  curInL1 = newInL1;
#endif
}

static inline void writeMotorRGlitchFree(byte newInR1, uint16_t newOcr) {
#ifdef __AVR__
  if (newInR1 != curInR1) {
    uint8_t sreg = SREG;
    cli();
    if (newInR1) {
      PORTB |= _BV(PB2);
      TCCR1A &= (uint8_t)~_BV(COM1B1);
      PORTD |= _BV(PD5);
    } else {
      PORTB &= (uint8_t)~_BV(PB2);
      TCCR1A &= (uint8_t)~_BV(COM1B1);
      PORTD &= (uint8_t)~_BV(PD5);
    }
    OCR1B = newOcr;
    SREG = sreg;
    delayMicroseconds(55);
    sreg = SREG;
    cli();
    TCCR1A |= _BV(COM1B1);
    SREG = sreg;
    curInR1 = newInR1;
    return;
  }
  OCR1B = newOcr;
#else
  digitalWrite(INR1, newInR1);
  OCR1B = newOcr;
  curInR1 = newInR1;
#endif
}

void setPWM_MotorL(int val) {
  if (!areMotorsEnabled) return;

  const int mag = val < 0 ? -val : val;
  uint16_t pulse = ((uint32_t)mag * MOTORS_PWM_PULSE_MAX) / MOTORS_PWM_RESOLUTION;
  if (pulse > MOTORS_PWM_PULSE_MAX) pulse = MOTORS_PWM_PULSE_MAX;

  const int signedVal = val * MOTOR_L_SIGN;
  if (signedVal > 0) {
    writeMotorLGlitchFree(0, pulse);
  } else if (signedVal < 0) {
    writeMotorLGlitchFree(1, MOTORS_PWM_PULSE_MAX - pulse);
  } else {
    writeMotorLGlitchFree(0, 0);
  }
}

void setPWM_MotorR(int val) {
  if (!areMotorsEnabled) return;

  const int mag = val < 0 ? -val : val;
  uint16_t pulse = ((uint32_t)mag * MOTORS_PWM_PULSE_MAX) / MOTORS_PWM_RESOLUTION;
  if (pulse > MOTORS_PWM_PULSE_MAX) pulse = MOTORS_PWM_PULSE_MAX;

  const int signedVal = val * MOTOR_R_SIGN;
  if (signedVal > 0) {
    writeMotorRGlitchFree(1, MOTORS_PWM_PULSE_MAX - pulse);
  } else if (signedVal < 0) {
    writeMotorRGlitchFree(0, pulse);
  } else {
    writeMotorRGlitchFree(0, 0);
  }
}

// Adaptive differential motor mixer (proven on Turquoise-Velox v4):
// When base + |steer| exceeds CONTROL_MAX_PWM_FORWARD (255), transfers `transferPct`%
// of the excess to the inner wheel:
//   - Dead-center straights (transferPct = 35): avoids dumping 240..250 PWM cruise speed on micro-corrections!
//   - Larger off-center recovery (transferPct = 100): preserves full differential yaw authority!
void mixDifferentialMotorsAdaptive(int basePWM, int steerPWM, int &outL, int &outR, int transferPct) {
  int left = basePWM + steerPWM;
  int right = basePWM - steerPWM;

  if (transferPct < 0) transferPct = 0;
  else if (transferPct > 100) transferPct = 100;

  if (left > CONTROL_MAX_PWM_FORWARD) {
    const int excess = left - CONTROL_MAX_PWM_FORWARD;
    right -= (excess * transferPct) / 100;
    left = CONTROL_MAX_PWM_FORWARD;
  } else if (right > CONTROL_MAX_PWM_FORWARD) {
    const int excess = right - CONTROL_MAX_PWM_FORWARD;
    left -= (excess * transferPct) / 100;
    right = CONTROL_MAX_PWM_FORWARD;
  }

  if (left < SPRINT_MAX_PWM_BACKWARD) left = SPRINT_MAX_PWM_BACKWARD;
  if (right < SPRINT_MAX_PWM_BACKWARD) right = SPRINT_MAX_PWM_BACKWARD;

  outL = left;
  outR = right;
}

void mixDifferentialMotors(int basePWM, int steerPWM, int &outL, int &outR) {
  mixDifferentialMotorsAdaptive(basePWM, steerPWM, outL, outR, 100);
}
