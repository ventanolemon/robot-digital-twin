// Separate Uno bench logger. Disconnect actuator power. No command parser,
// motor/servo outputs, sonar pulses or EEPROM writes. See tools/grip_sensors.md.
#include <Wire.h>
#include <EEPROM.h>
#include <util/atomic.h>

#if !defined(ARDUINO_AVR_UNO)
#error This encoder pin map requires an Arduino Uno (ATmega328P).
#endif

// robot_uno_usb_ver_10_directional: REAR_B=true, RR_A=D10, FL_B=D11.
const uint8_t encA[] = {2, 3, A2, 10};
const uint8_t encB[] = {11, A1, A3, 13};
volatile uint32_t ticks[4] = {};
volatile bool rearA[2];
uint8_t encMask = 0b01010;
bool fromEeprom;

// Read the existing ver_10 layout and checksum. Ignore uninitialised EEPROM.
struct Cfg {
  uint16_t magic;
  float kp, ki, kd, kf, maxTps, accel;
  uint16_t fbMs;
  float start[2], slope[2];
  uint8_t mask, crc;
};
static_assert(sizeof(Cfg) == 46, "Unexpected AVR EEPROM layout");

bool readMask() {
  Cfg cfg;
  EEPROM.get(0, cfg);
  const uint8_t *data = (const uint8_t *)&cfg;
  uint8_t check = 0x5A;
  for (uint8_t i = 0; i < offsetof(Cfg, crc); ++i)
    check = (uint8_t)((check << 1) | (check >> 7)) ^ data[i];
  if (cfg.magic != 0x5207 || cfg.crc != check || cfg.mask > 31) return false;
  encMask = cfg.mask;
  return true;
}

// Both edges of A, the same polarity as the directional sketch.
void frontLeft() {
  bool a = PIND & _BV(2), b = PINB & _BV(3);
  ticks[0] += a == b ? 1 : -1;
}
void frontRight() {
  bool a = PIND & _BV(3), b = PINC & _BV(1);
  ticks[1] += a == b ? 1 : -1;
}
ISR(PCINT1_vect) {
  uint8_t p = PINC;
  bool a = p & _BV(2), b = p & _BV(3);
  if (a == rearA[0]) return;
  rearA[0] = a;
  ticks[2] += a == b ? 1 : -1;
}
ISR(PCINT0_vect) {
  uint8_t p = PINB;
  bool a = p & _BV(2), b = p & _BV(5);
  if (a == rearA[1]) return;
  rearA[1] = a;
  ticks[3] += a == b ? 1 : -1;
}

const uint8_t MPU = 0x68;
bool regWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}
bool initImu() {
  // Awake, DLPF=3 as in ver_10, ±250 degrees/s, ±2 g.
  return regWrite(0x6B, 0) && regWrite(0x1A, 3) && regWrite(0x1B, 0)
      && regWrite(0x1C, 0) && regWrite(0x19, 0);
}
bool readImu(int16_t *raw) {
  Wire.beginTransmission(MPU);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(MPU, (uint8_t)14) != 14)
    return false;
  for (uint8_t i = 0; i < 7; ++i) {
    uint16_t hi = Wire.read();
    int16_t value = (int16_t)((hi << 8) | Wire.read());
    if (i != 3) *raw++ = value;  // Skip the temperature word.
  }
  return true;
}

// AVR little endian. CRC-16/CCITT-FALSE covers the first 40 bytes.
struct Frame {
  char magic[4];
  uint8_t flags, mask;
  uint16_t seq;
  uint32_t us;
  int16_t imu[6];
  uint32_t count[4];  // Two's complement, modulo 2^32.
  uint16_t crc;
};
static_assert(sizeof(Frame) == 42, "Unexpected frame layout");

uint16_t crc16(const uint8_t *data, uint8_t n) {
  uint16_t c = 0xFFFF;
  while (n--) {
    c ^= (uint16_t)*data++ << 8;
    for (uint8_t j = 0; j < 8; ++j)
      c = (c & 0x8000) ? (c << 1) ^ 0x1021 : c << 1;
  }
  return c;
}

const uint32_t PERIOD_US = 10000;
bool imuReady;
uint32_t nextSample, lastTry;
uint16_t seq;

void setup() {
  Serial.begin(115200);
  fromEeprom = readMask();
  for (uint8_t i = 0; i < 4; ++i) {
    pinMode(encA[i], INPUT_PULLUP);
    pinMode(encB[i], INPUT_PULLUP);
  }
  attachInterrupt(digitalPinToInterrupt(encA[0]), frontLeft, CHANGE);
  attachInterrupt(digitalPinToInterrupt(encA[1]), frontRight, CHANGE);
  rearA[0] = PINC & _BV(2);
  rearA[1] = PINB & _BV(2);
  PCMSK1 = _BV(PCINT10);
  PCMSK0 = _BV(PCINT2);
  PCIFR = _BV(PCIF0) | _BV(PCIF1);
  PCICR |= _BV(PCIE0) | _BV(PCIE1);
  Wire.begin();
  Wire.setWireTimeout(3000, true);
  imuReady = initImu();
  lastTry = millis();
  nextSample = micros() + 100000UL;
}

void loop() {
  uint32_t now = micros();
  if ((int32_t)(now - nextSample) < 0) return;
  nextSample += PERIOD_US;
  if ((int32_t)(now - nextSample) >= 0) nextSample = now + PERIOD_US;
  if (!imuReady && millis() - lastTry >= 1000) {
    imuReady = initImu();
    lastTry = millis();
    return;
  }
  Frame f = {};
  memcpy(f.magic, "GRP1", sizeof(f.magic));
  f.mask = encMask;
  f.seq = seq++;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    f.us = micros();
    for (uint8_t i = 0; i < 4; ++i) f.count[i] = ticks[i];
  }
  for (uint8_t i = 0; i < 4; ++i)
    if (encMask & _BV(i)) f.count[i] = 0UL - f.count[i];
  if (encMask & 16) {
    for (uint8_t i = 0; i < 4; i += 2) {
      uint32_t tmp = f.count[i];
      f.count[i] = f.count[i + 1];
      f.count[i + 1] = tmp;
    }
  }
  imuReady = imuReady && readImu(f.imu);
  f.flags = (imuReady ? 1 : 0) | (fromEeprom ? 2 : 0);
  f.crc = crc16((const uint8_t *)&f, offsetof(Frame, crc));
  Serial.write((const uint8_t *)&f, sizeof(f));
}
