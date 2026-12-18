#ifndef VELOX_IZTECH_TEST_ARDUINO_H
#define VELOX_IZTECH_TEST_ARDUINO_H

#include <assert.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

typedef uint8_t byte;
typedef bool boolean;

#ifndef LOW
#define LOW 0
#define HIGH 1
#endif
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define F(text) text

static volatile uint8_t ADMUX = 0, ADCSRA = 0, ADCSRB = 0, ADCH = 0;
static volatile uint8_t DDRB = 0, PORTB = 0, PINB = 0;
static volatile uint8_t DDRC = 0, PORTC = 0, PINC = 0;
static volatile uint8_t DDRD = 0, PORTD = 0, PIND = 0;
static volatile uint16_t TCCR1A = 0, TCCR1B = 0, ICR1 = 0, OCR1A = 0, OCR1B = 0;
static volatile uint16_t TCCR2A = 0, TCCR2B = 0, OCR2A = 0;

#define DDD2 2
#define DDD3 3
#define DDD4 4
#define DDD5 5
#define DDD7 7
#define DDB0 0
#define DDB5 5
#define DDC5 5
#define PORTD2 2
#define PORTD3 3
#define PORTD4 4
#define PORTD7 7
#define PORTB0 0
#define PORTB5 5
#define PORTC5 5
#define PINC5 5
#define PIND3 3
#define PIND4 4
#define PIND7 7

#define REFS0 6
#define ADLAR 5
#define ADPS2 2
#define ADEN 7
#define ADIF 4
#define ADSC 6

#define COM1A1 7
#define COM1B1 5
#define WGM11 1
#define WGM13 4
#define CS10 0
#define COM2A1 7
#define WGM20 0
#define CS20 0

#define _BV(bit) (1 << (bit))
#define cli()
#define sei()

struct SimStopException {};

namespace TestBoard {

static uint64_t nowUs = 0;
static uint8_t adcRaw[16] = {0};
static bool motorDriverEnabled = false;
static uint8_t pinINL1 = 0;
static uint8_t pinINR1 = 0;
static uint32_t adcConversionDelayUs = 13;
static unsigned long adcConversionCount = 0;
static bool adcStuck = false;
static uint64_t stopAtUs = 0;
static uint32_t pollAdvanceUs = 0;
static void (*clockPollHook)() = 0;
static uint8_t eeprom[1024] = {0};
static uint32_t eepromWriteCount = 0;

static inline void reset() {
  nowUs = 0;
  for (int i = 0; i < 16; i++) adcRaw[i] = 244;
  for (int i = 0; i < 1024; i++) eeprom[i] = 0xFF;
  eepromWriteCount = 0;
  motorDriverEnabled = false;
  pinINL1 = 0;
  pinINR1 = 0;
  adcConversionDelayUs = 13;
  adcConversionCount = 0;
  adcStuck = false;
  stopAtUs = 0;
  pollAdvanceUs = 0;
  clockPollHook = 0;
  PINC = (1 << PINC5);
  PIND = (1 << PIND7) | (1 << PIND4) | (1 << PIND3);
  PINB = 0;
  PORTB = PORTC = PORTD = 0;
  OCR1A = OCR1B = OCR2A = 0;
}

static inline void setSW1(bool p) { PINC = p ? (uint8_t)(PINC & ~(1 << PINC5)) : (uint8_t)(PINC | (1 << PINC5)); }
static inline void setSW2(bool p) { PIND = p ? (uint8_t)(PIND & ~(1 << PIND7)) : (uint8_t)(PIND | (1 << PIND7)); }
static inline void setMebstartActive(bool a) { PIND = a ? (uint8_t)(PIND & ~(1 << PIND4)) : (uint8_t)(PIND | (1 << PIND4)); }

static inline void pollClock() {
  if (clockPollHook) clockPollHook();
  if (stopAtUs > 0 && nowUs >= stopAtUs) throw SimStopException{};
}

}  // namespace TestBoard

static inline void adcConvert() {
  const uint8_t ch = (uint8_t)(PORTC & 0x0F);
  ++TestBoard::adcConversionCount;
  TestBoard::nowUs += TestBoard::adcConversionDelayUs;
  ADCH = TestBoard::adcRaw[ch];
  ADCSRA = (uint8_t)(ADCSRA & ~_BV(ADSC));
}

static inline bool bit_is_set_impl(volatile uint8_t &sfr, uint8_t bit) {
  if (bit == ADSC && (sfr & _BV(ADSC))) {
    if (TestBoard::adcStuck) { ++TestBoard::nowUs; return true; }
    adcConvert();
    return false;
  }
  return (sfr & _BV(bit)) != 0;
}
#define bit_is_set(sfr, bit) bit_is_set_impl(sfr, bit)

static inline void pinMode(uint8_t, uint8_t) {}
static inline int digitalRead(uint8_t) { return HIGH; }
static inline void digitalWrite(uint8_t pin, uint8_t value) {
  if (pin == 12) TestBoard::motorDriverEnabled = (value != 0);
  else if (pin == 6) TestBoard::pinINL1 = value ? 1 : 0;
  else if (pin == 5) TestBoard::pinINR1 = value ? 1 : 0;
}
static inline void delay(uint32_t ms) {
  for (uint32_t i = 0; i < ms; i++) {
    TestBoard::nowUs += 1000ULL;
    TestBoard::pollClock();
  }
}
static inline void delayMicroseconds(uint32_t us) { TestBoard::nowUs += (uint64_t)us; }
static inline uint32_t micros() { TestBoard::nowUs += TestBoard::pollAdvanceUs; TestBoard::pollClock(); return (uint32_t)TestBoard::nowUs; }
static inline uint32_t millis() { TestBoard::nowUs += TestBoard::pollAdvanceUs; TestBoard::pollClock(); return (uint32_t)(TestBoard::nowUs / 1000ULL); }

#ifndef __AVR__
static inline void eeprom_update_byte(uint8_t *addr, uint8_t val) {
  const uintptr_t idx = (uintptr_t)addr;
  if (idx < 1024U) {
    if (TestBoard::eeprom[idx] != val) {
      TestBoard::eeprom[idx] = val;
      TestBoard::eepromWriteCount++;
    }
  }
}

static inline uint8_t eeprom_read_byte(const uint8_t *addr) {
  const uintptr_t idx = (uintptr_t)addr;
  return (idx < 1024U) ? TestBoard::eeprom[idx] : 0xFF;
}
#endif

#endif
