/*
  UI.ino - Buttons, LEDs & MEBSTART Signal Module (Turquoise-Velox IZTECH)
  Team Turquoise MEBSTART integration
*/

void UIInit() {
  DDRD |= 1 << DDD2;     // PD2 (D2)  = LED_0
  DDRB |= 1 << DDB0;     // PB0 (D8)  = LED_1
  DDRB |= 1 << DDB5;     // PB5 (D13) = LED_2

  DDRC &= ~(1 << DDC5);
  DDRD &= ~(1 << DDD7);
  PORTC |= 1 << PORTC5;  // PC5 (A5) = SW1 (pull-up, active-LOW)
  PORTD |= 1 << PORTD7;  // PD7 (D7) = SW2 (pull-up, active-LOW)

  DDRD &= ~(1 << DDD3);
  DDRD &= ~(1 << DDD4);
  PORTD |= 1 << PORTD3;  // PD3 (D3) = READY
  PORTD |= 1 << PORTD4;  // PD4 (D4) = GO / MEBSTART signal (5V=IDLE/STOP, 0V=START)
}

bool readButton_1() {
  return !(PINC & (1 << PINC5));
}

bool readButton_2() {
  return !(PIND & (1 << PIND7));
}

bool readReady() {
  return (PIND & (1 << PIND3)) != 0;
}

bool readGo() {
  return (PIND & (1 << PIND4)) != 0;
}

bool readStartIdle() {
  return (PIND & (1 << PIND4)) != 0;
}

bool startSignalLow() {
  return !(PIND & (1 << PIND4));
}

void setLED_0(bool _state) {
  PORTD = (PORTD & ~(1 << PORTD2)) | (_state ? (1 << PORTD2) : 0);
}

void setLED_1(bool _state) {
  PORTB = (PORTB & ~(1 << PORTB0)) | (_state ? (1 << PORTB0) : 0);
}

void setLED_2(bool _state) {
  PORTB = (PORTB & ~(1 << PORTB5)) | (_state ? (1 << PORTB5) : 0);
}

void setLEDS(bool _state) {
  setLED_0(_state);
  setLED_1(_state);
  setLED_2(_state);
}

void displayNumber(uint8_t number) {
  const uint8_t config = number > 7 ? 0 : number;
  setLED_0((config & 0b100) != 0);
  setLED_2((config & 0b010) != 0);
  setLED_1((config & 0b001) != 0);
}

void toggleLED_2() {
  PINB = (1 << PORTB5);
}

void confirmAnimation(int _time, byte _cycles) {
  for (byte i = 0; i < _cycles; i++) {
    setLEDS(1);
    delay(_time);
    setLEDS(0);
    delay(_time);
  }
}

void bootAnimation() {
  for (byte i = 0; i < 20; i++) {
    toggleLED_2();
    delay(25);
  }
  setLED_2(0);
}
