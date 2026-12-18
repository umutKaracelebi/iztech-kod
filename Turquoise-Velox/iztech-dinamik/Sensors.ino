/*
  Sensors.ino - Fast Pipelined 16-Channel ADC, Sweeping Calibration &
  Glare-Proof Ambient-Light Normalization (Turquoise-Velox IZTECH)
  Hardware: 16x Vishay QRE1113GR via analog MUX (PORTC 0..3 -> ADC4, ADLAR=1 8-bit)

  Why dynamic light compensation is essential on the IZTECH vinyl mat:
    White vinyl (musamba) under sports-hall spotlights creates glossy glare that
    weakens black-line contrast mid-sprint. Static thresholds can falsely read
    all-white and trigger premature braking halfway down the 8m straight.
    Instantaneous per-frame dynamic thresholding keeps the line locked even under
    >55% glare contrast drop while cleanly detecting the true all-white brake zone.
*/

#define ADC_CHANNEL_4 0b0100
#define ADC_CHANNEL_6 0b0110
#define ADC_CHANNEL_7 0b0111
#define LINE_SENSORS_ADC_CHANNEL ADC_CHANNEL_4

#define MUX_SWITCH_MASK 0x0F
#define ADC_CHANNEL_MASK 0x0F
#define ADC_MAX_VALUE 0xFF

#define ADC_WAIT_MAX_ITERS 600U
// Conservative MUX settling pad (~11-12 us total with loop + 1.5 us S/H -> prevents crosstalk)
#define MUX_SETTLE_US 8

byte maxSensorValues[TOTAL_SENSORS];
byte minSensorValues[TOTAL_SENSORS];
uint16_t sensorInvSpanQ8[TOTAL_SENSORS];
byte sensorNormValues[TOTAL_SENSORS];

int16_t ambientFloorQ4 = 0;
int16_t ambientPeakQ4 = 255 * 16;

bool sensorReadFault = false;

void sensorsInit() {
  DDRC |= MUX_SWITCH_MASK;

  ADCSRA = 0;
  ADCSRB = 0;
  ADMUX = (1 << REFS0) | (1 << ADLAR) | LINE_SENSORS_ADC_CHANNEL;
  ADCSRA = (1 << ADIF) | (1 << ADEN) | (1 << ADPS2);
  sensorReadFault = false;

  // Discard first warm-up conversion
  readADC();
}

void setADCChannel(byte channel) {
  ADMUX = (ADMUX & ~ADC_CHANNEL_MASK) | (channel & ADC_CHANNEL_MASK);
}

byte readADC() {
  if (sensorReadFault) return 0;

  ADCSRA |= (1 << ADSC);
  uint16_t guard = ADC_WAIT_MAX_ITERS;
  while (bit_is_set(ADCSRA, ADSC)) {
    if (--guard == 0) {
      sensorReadFault = true;
      ADCSRA &= ~(1 << ADEN);
      return 0;
    }
  }

  return ADCH;
}

void readRawSensors() {
  if (sensorReadFault) {
    for (byte i = 0; i < TOTAL_SENSORS; i++) {
      rawSensorValues[i] = 0;
      sensorValues[i] = 0;
    }
    activeSensorsCount = 0;
    return;
  }

  // Extra +2 us on S0 matches loop store settling overhead of S1..S15
  PORTC = (PORTC & ~MUX_SWITCH_MASK);
  delayMicroseconds(MUX_SETTLE_US + 2);

  for (byte i = 0; i < TOTAL_SENSORS; i++) {
    const byte adcVal = readADC();
    if (sensorReadFault) break;

    if (i + 1 < TOTAL_SENSORS) {
      PORTC = (PORTC & ~MUX_SWITCH_MASK) | (i + 1);
    }

    const byte oriented = invertSensorReads ? (byte)(ADC_MAX_VALUE - adcVal) : adcVal;
    rawSensorValues[i] = oriented;
    sensorValues[i] = oriented;

    if (i + 1 < TOTAL_SENSORS) {
      delayMicroseconds(MUX_SETTLE_US);
    }
  }

  if (sensorReadFault) {
    for (byte i = 0; i < TOTAL_SENSORS; i++) {
      rawSensorValues[i] = 0;
      sensorValues[i] = 0;
    }
    activeSensorsCount = 0;
  }
}

static inline byte median3Byte(byte a, byte b, byte c) {
  if (a > b) { byte t = a; a = b; b = t; }
  if (b > c) { byte t = b; b = c; c = t; }
  if (a > b) { b = a; }
  return b;
}

byte computeMedianContrast() {
  byte contrasts[TOTAL_SENSORS];
  for (byte i = 0; i < TOTAL_SENSORS; i++) {
    const int c = (int)maxSensorValues[i] - (int)minSensorValues[i];
    contrasts[i] = (c > 0) ? (byte)c : 0;
  }
  for (byte i = 1; i < TOTAL_SENSORS; i++) {
    const byte key = contrasts[i];
    int8_t j = (int8_t)i - 1;
    while (j >= 0 && contrasts[j] > key) {
      contrasts[j + 1] = contrasts[j];
      j--;
    }
    contrasts[j + 1] = key;
  }
  return (byte)(((uint16_t)contrasts[7] + (uint16_t)contrasts[8]) >> 1);
}

void resetAmbientLightTracker() {
  ambientFloorQ4 = 0;
  ambientPeakQ4 = 255 * 16;
}

void resetCalibrationValues() {
  for (byte i = 0; i < TOTAL_SENSORS; i++) {
    maxSensorValues[i] = 0;
    minSensorValues[i] = ADC_MAX_VALUE;
    sensorInvSpanQ8[i] = 0;
  }
  resetAmbientLightTracker();
}

void computeSensorCalibrationTables() {
  for (byte i = 0; i < TOTAL_SENSORS; i++) {
    const int contrast = (int)maxSensorValues[i] - (int)minSensorValues[i];
    if (contrast < CAL_MIN_CONTRAST) {
      sensorInvSpanQ8[i] = 0;
      continue;
    }
    const uint16_t span = (uint16_t)contrast;
    sensorInvSpanQ8[i] = (uint16_t)((((uint32_t)ADC_MAX_VALUE << 8) + (span >> 1)) / span);
  }
  resetAmbientLightTracker();
}

bool calibrationValid() {
  if (sensorReadFault) return false;
  const byte medContrast = computeMedianContrast();
  if (medContrast < CAL_MIN_CONTRAST) return false;

  const uint16_t minBalanced = ((uint16_t)medContrast * (uint16_t)CAL_MIN_BALANCE_PCT) / 100U;
  const byte requiredMin = (minBalanced > CAL_MIN_CONTRAST) ? (byte)minBalanced : (byte)CAL_MIN_CONTRAST;

  for (byte i = 0; i < TOTAL_SENSORS; i++) {
    const int contrast = (int)maxSensorValues[i] - (int)minSensorValues[i];
    if (contrast < (int)requiredMin) return false;
  }
  return true;
}

static bool calibrationAllReadyForLED() {
  if (!calibrationValid()) return false;
  for (byte i = 0; i < TOTAL_SENSORS; i++) {
    if ((int)maxSensorValues[i] - (int)minSensorValues[i] < CAL_READY_CONTRAST) {
      return false;
    }
  }
  return true;
}

void calibrateSensors() {
  setLED_2(1);
  delay(250);
  setLED_2(0);
  delay(250);

  resetCalibrationValues();

  byte s0[TOTAL_SENSORS];
  byte s1[TOTAL_SENSORS];
  byte s2[TOTAL_SENSORS];
  byte prevMed[TOTAL_SENSORS];
  bool havePrev = false;

  bool ledState = true;
  setLED_0(invertSensorReads);
  setLED_1(invertSensorReads);
  setLED_2(!invertSensorReads);
  uint32_t lastBlinkMs = millis();

  while (!readButton_1() && !readButton_2()) {
    readRawSensors();
    if (sensorReadFault) { setLEDS(0); return; }
    for (byte i = 0; i < TOTAL_SENSORS; i++) s0[i] = rawSensorValues[i];

    readRawSensors();
    if (sensorReadFault) { setLEDS(0); return; }
    for (byte i = 0; i < TOTAL_SENSORS; i++) s1[i] = rawSensorValues[i];

    readRawSensors();
    if (sensorReadFault) { setLEDS(0); return; }
    for (byte i = 0; i < TOTAL_SENSORS; i++) s2[i] = rawSensorValues[i];

    for (byte i = 0; i < TOTAL_SENSORS; i++) {
      const byte med = median3Byte(s0[i], s1[i], s2[i]);
      if (havePrev) {
        const byte confirmHigh = (med < prevMed[i]) ? med : prevMed[i];
        const byte confirmLow  = (med > prevMed[i]) ? med : prevMed[i];
        if (confirmHigh > maxSensorValues[i]) maxSensorValues[i] = confirmHigh;
        if (confirmLow  < minSensorValues[i]) minSensorValues[i] = confirmLow;
      }
      prevMed[i] = med;
    }
    havePrev = true;

    const uint32_t blinkPeriod = calibrationAllReadyForLED() ? 70UL : 200UL;
    const uint32_t now = millis();
    if ((uint32_t)(now - lastBlinkMs) >= blinkPeriod) {
      lastBlinkMs = now;
      ledState = !ledState;
      setLED_0(invertSensorReads ? ledState : false);
      setLED_1(invertSensorReads ? ledState : false);
      setLED_2(invertSensorReads ? false : ledState);
    }
  }

  computeSensorCalibrationTables();
  setLEDS(0);
  delay(150);
}

void processCalibratedSensors() {
  byte frameMin = 255;
  byte frameMax = 0;

  for (byte i = 0; i < TOTAL_SENSORS; i++) {
    const uint16_t invSpan = sensorInvSpanQ8[i];
    if (invSpan == 0) {
      sensorNormValues[i] = 0;
      continue;
    }

    const byte raw = rawSensorValues[i];
    byte norm;
    if (raw <= minSensorValues[i]) {
      norm = 0;
    } else if (raw >= maxSensorValues[i]) {
      norm = 255;
    } else {
      const uint32_t scaled = ((uint32_t)(raw - minSensorValues[i]) * (uint32_t)invSpan) >> 8;
      norm = (scaled > 255UL) ? 255 : (byte)scaled;
    }

    sensorNormValues[i] = norm;
    if (norm < frameMin) frameMin = norm;
    if (norm > frameMax) frameMax = norm;
  }

  const byte frameContrast = (frameMax > frameMin) ? (byte)(frameMax - frameMin) : 0;
  const int16_t trackedFloor = ambientFloorQ4 >> 4;
  const int16_t trackedPeak  = ambientPeakQ4 >> 4;
  const byte trackedSpan = (trackedPeak > trackedFloor) ? (byte)(trackedPeak - trackedFloor) : 128;
  const byte trackedThresh = (byte)(trackedFloor + (((uint16_t)trackedSpan * (uint16_t)SENSORS_THRESHOLD_PCT) / 100U));

  byte activeThresh;
  byte activeTop;
  bool allowDetection = true;

  if (frameContrast >= DYNAMIC_MIN_CONTRAST &&
      frameMin <= AMBIENT_FLOOR_TRACK_MAX &&
      frameMax >= DYNAMIC_MIN_PEAK) {
    uint16_t dynT = (uint16_t)frameMin + (((uint16_t)frameContrast * (uint16_t)SENSORS_THRESHOLD_PCT) / 100U);
    if (dynT < (uint16_t)frameMin + DYNAMIC_NOISE_MARGIN) {
      dynT = (uint16_t)frameMin + DYNAMIC_NOISE_MARGIN;
    }
    if (dynT >= frameMax) dynT = (frameMax > 0) ? (frameMax - 1) : 0;

    // Guard against broad low-contrast shadow gradients inside the 1m white brake zone:
    // A glare-weakened 20mm black line (frameMax <= trackedThresh) is narrow (<= 5 sensors),
    // whereas a broad floor/half-bar shadow lights up >= 6 sensors at weak gray intensity.
    byte dynAbove = 0;
    for (byte i = 0; i < TOTAL_SENSORS; i++) {
      if (sensorNormValues[i] > (byte)dynT) dynAbove++;
    }

    if (frameMax <= trackedThresh && dynAbove > DYNAMIC_WEAK_MAX_SENSORS) {
      activeThresh = trackedThresh;
      activeTop = (trackedPeak > activeThresh) ? (byte)trackedPeak : 255;
      allowDetection = false;
    } else {
      activeThresh = (byte)dynT;
      activeTop = frameMax;

      byte bgCount = 0;
      const byte bgLimit = (frameMin <= 230) ? (byte)(frameMin + 25) : 255;
      for (byte i = 0; i < TOTAL_SENSORS; i++) {
        if (sensorNormValues[i] <= bgLimit) bgCount++;
      }

      if (bgCount >= 5) {
        int16_t targetFloorQ4 = (int16_t)frameMin << 4;
        const int16_t maxFloorQ4 = (int16_t)AMBIENT_FLOOR_TRACK_MAX << 4;
        if (targetFloorQ4 > maxFloorQ4) targetFloorQ4 = maxFloorQ4;
        ambientFloorQ4 += (targetFloorQ4 - ambientFloorQ4) >> 4;
      }
      if (frameMax >= AMBIENT_PEAK_TRACK_MIN) {
        int16_t targetPeakQ4 = (int16_t)frameMax << 4;
        ambientPeakQ4 += (targetPeakQ4 - ambientPeakQ4) >> 4;
      }
    }
  } else {
    activeThresh = trackedThresh;
    activeTop = (trackedPeak > activeThresh) ? (byte)trackedPeak : 255;
    if (frameMax <= activeThresh) {
      allowDetection = false;
    }
  }

  activeSensorsCount = 0;
  if (!allowDetection || activeTop <= activeThresh) {
    for (byte i = 0; i < TOTAL_SENSORS; i++) sensorValues[i] = 0;
    return;
  }

  const uint16_t activeRange = (uint16_t)(activeTop - activeThresh);
  const uint16_t activeInvQ8 =
      (activeRange >= 255U) ? 256U : (uint16_t)((65280UL + (activeRange >> 1)) / activeRange);

  for (byte i = 0; i < TOTAL_SENSORS; i++) {
    const byte v = sensorNormValues[i];
    if (v > activeThresh) {
      if (v >= activeTop) {
        sensorValues[i] = 255;
      } else {
        uint16_t scaled = (uint16_t)(((uint32_t)(v - activeThresh) * (uint32_t)activeInvQ8) >> 8);
        if (scaled == 0) scaled = 1;
        if (scaled > 255) scaled = 255;
        sensorValues[i] = (byte)scaled;
      }
      activeSensorsCount++;
    } else {
      sensorValues[i] = 0;
    }
  }
}

void readCalibratedSensors() {
  readRawSensors();
  if (sensorReadFault) return;
  processCalibratedSensors();
}

unsigned int getLinePosition() {
  readCalibratedSensors();
  if (sensorReadFault) return LINE_CENTER_POSITION;

  uint32_t wtd = 0;
  uint16_t sum = 0;
  for (byte i = 0; i < TOTAL_SENSORS; i++) {
    if (sensorValues[i] > 0) {
      wtd += (uint32_t)sensorValues[i] * (uint32_t)i * 1000UL;
      sum += sensorValues[i];
    }
  }
  return sum ? (unsigned int)(wtd / sum) : LINE_CENTER_POSITION;
}

void readOtherADCs() {
  ADC6_value = 0;
  ADC7_value = 0;
  if (sensorReadFault) return;

  setADCChannel(ADC_CHANNEL_6);
  delayMicroseconds(MUX_SETTLE_US);
  readADC();
  if (!sensorReadFault) ADC6_value = readADC();

  if (!sensorReadFault) {
    setADCChannel(ADC_CHANNEL_7);
    delayMicroseconds(MUX_SETTLE_US);
    readADC();
    if (!sensorReadFault) ADC7_value = readADC();
  }

  setADCChannel(LINE_SENSORS_ADC_CHANNEL);
  delayMicroseconds(MUX_SETTLE_US);
  if (sensorReadFault) {
    ADC6_value = 0;
    ADC7_value = 0;
  }
}
