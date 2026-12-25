// Wiring and direction from 13.3 robot_uno_usb_ver_10, pulse format from
// direct_arm/pair_pinch. This build does not read EEPROM or seek HOME.
#include <Arduino.h>
#include <Wire.h>
#include <avr/wdt.h>
#include <util/atomic.h>
#include <string.h>

namespace {
const uint8_t PCA = 0x40, ADS = 0x48, PWM_L = 6, DIR_L = 7, PWM_R = 5, DIR_R = 4;
const uint8_t LED4 = 0x06 + 4*4, LED11 = 0x06 + 4*11;
const uint16_t WATCH_MS = 350, STALL_MS = 450;
enum State : uint8_t { IDLE, ARMED, HOLD, DONE, FAULT };
State state = IDLE;
const char *const states[] = {"IDLE", "ARMED", "HOLD", "DONE", "FAULT"};
const char *why = "NONE";
bool hello = false, pose = false, driving = false, turning = false;
bool driveUsed = false, turnUsed = false, offPending = false;
uint32_t lastContact, lastPose, driveAt, turnAt, lastRetry, lastCheck;
uint16_t driveMs, driveTicks, turnMs, lastUs[3];
uint8_t armFrame[20], turnFrame[4];
bool active() { return state == ARMED || state == HOLD; }

// Two front encoders, both A edges. The right channel is inverted as in
// ENC_MASK_DEFAULT=0b01010. A1 on Uno is independent of AIN1 on ADS1115.
volatile int32_t encL, encR;
int32_t baseL, baseR, bestL, bestR;
uint32_t progressL, progressR;
void leftEdge() { encL += (bool(PIND & _BV(2)) == bool(PINB & _BV(3))) ? 1 : -1; }
void rightEdge() { encR += (bool(PIND & _BV(3)) == bool(PINC & _BV(1))) ? -1 : 1; }
void counts(int32_t &l, int32_t &r) {
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { l = encL; r = encR; }
}
void brake() {
  analogWrite(PWM_L, 0);
  analogWrite(PWM_R, 0);
  driving = false;
}

bool writeBytes(uint8_t dev, uint8_t reg, const uint8_t *buf, uint8_t n) {
  Wire.clearWireTimeoutFlag();
  Wire.beginTransmission(dev);
  Wire.write(reg);
  Wire.write(buf, n);
  return Wire.endTransmission() == 0 && !Wire.getWireTimeoutFlag();
}
bool readBytes(uint8_t dev, uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.clearWireTimeoutFlag();
  Wire.beginTransmission(dev);
  Wire.write(reg);
  if (Wire.endTransmission() || Wire.getWireTimeoutFlag()) return false;
  if (Wire.requestFrom(dev, n) != n || Wire.getWireTimeoutFlag()) return false;
  for (uint8_t i = 0; i < n; ++i) buf[i] = Wire.read();
  return true;
}
bool pca(uint8_t reg, uint8_t v) { return writeBytes(PCA, reg, &v, 1); }
bool configOk() {
  uint8_t mode[2], pre;
  return readBytes(PCA, 0, mode, 2) && (mode[0] & 0x7F) == 0x20 &&
         mode[1] == 0x04 && readBytes(PCA, 0xFE, &pre, 1) && pre == 121;
}
bool allOff() {
  // ALL_LED_OFF_H is write-only. Verify the individual OFF bits instead.
  if (!pca(0xFD, 0x10)) return false;
  for (uint8_t i = 0; i < 16; ++i) {
    uint8_t v;
    if (!readBytes(PCA, 9 + 4*i, &v, 1) || !(v & 0x10)) return false;
  }
  return true;
}
bool initPca() {
  if (!allOff() || !pca(0, 0x30) || !pca(1, 0x04) ||
      !pca(0xFE, 121) || !pca(0, 0x20)) return false;
  delayMicroseconds(600);
  return configOk();
}
bool matches(uint8_t reg, const uint8_t *expected, uint8_t n) {
  uint8_t actual[20];
  return n <= sizeof actual && readBytes(PCA, reg, actual, n) && !memcmp(actual, expected, n);
}
void pulse(uint8_t *p, uint16_t us) {
  // Prescaler 121, 25 MHz nominal. Zero selects full OFF.
  const uint16_t ticks = (uint32_t(us) * 25 + 61) / 122;
  p[0] = p[1] = 0;
  p[2] = uint8_t(ticks);
  p[3] = us ? uint8_t(ticks >> 8) : 0x10;
}
bool setTurn(uint16_t us) {
  pulse(turnFrame, us);
  if (!writeBytes(PCA, LED11, turnFrame, 4) || !matches(LED11, turnFrame, 4)) return false;
  turning = us != 0;
  return true;
}
bool shutDown(const char *cause) {
  brake();
  turning = pose = false;
  if (cause && state != FAULT) { state = FAULT; why = cause; }
  offPending = !allOff();
  lastRetry = millis();
  if (offPending) { state = FAULT; why = "OFF"; }
  else if (state != FAULT) state = DONE;
  return !offPending;
}

// ADS1115 AIN0/1/2 against GND, +/-6.144 V, 128 SPS single shots.
// Publish only whole scans. Keep short disturbances out of the cutoff path.
int16_t mv[3] = {-1, -1, -1}, sample[3];
uint8_t channel = 0;
bool converting = false, goodScan = false;
uint32_t nextAdc, scanStart, shotStart, scanAt, lastGood;
void adcMiss(uint32_t now) {
  converting = false;
  channel = 0;
  nextAdc = now + 6;
}
void pollAdc(uint32_t now) {
  if (int32_t(now - nextAdc) < 0) return;
  const uint8_t cfg[2] = {uint8_t(0xC1 + (channel << 4)), 0x83};
  if (!converting) {
    if (!channel) scanStart = now;
    if (!writeBytes(ADS, 1, cfg, 2)) return adcMiss(now);
    converting = true;
    shotStart = now;
    nextAdc = now + 7;
    return;
  }
  uint8_t b[2];
  if (!readBytes(ADS, 1, b, 2) || (b[0] | 0x80) != cfg[0] || b[1] != cfg[1])
    return adcMiss(now);
  if (!(b[0] & 0x80)) {
    if (now - shotStart >= 15) return adcMiss(now);
    nextAdc = now + 1;
    return;
  }
  if (!readBytes(ADS, 0, b, 2) || now - scanStart > 65) return adcMiss(now);
  int16_t raw = int16_t(uint16_t(b[0]) << 8 | b[1]);
  sample[channel++] = raw < 0 ? -1 : int16_t((int32_t(raw)*3 + 8)/16);
  converting = false;
  if (channel != 3) return;
  channel = 0;
  nextAdc = scanStart + 40;
  memcpy(mv, sample, sizeof mv);
  scanAt = now;
  goodScan = true;
  for (uint8_t i = 0; i < 3; ++i)
    if (mv[i] < 10 || mv[i] > 5099) goodScan = false;
  if (goodScan) lastGood = now;
}

void monitorDrive(uint32_t now) {
  int32_t l, r;
  counts(l, r);
  l -= baseL;
  r -= baseR;
  if (l > bestL) { bestL = l; progressL = now; }
  if (r > bestR) { bestR = r; progressR = now; }
  if (l < -3 || r < -3) shutDown("REVERSE");
  else if (l-r > 32 || r-l > 32) shutDown("SKEW");
  else if (l >= driveTicks || r >= driveTicks) brake();
  else if (now - driveAt >= driveMs) shutDown("TIME");
  else if (now-progressL >= STALL_MS || now-progressR >= STALL_MS) shutDown("STALL");
}
void guard(uint32_t now) {
  if (offPending && now - lastRetry >= 80) {
    lastRetry = now;
    offPending = !allOff(); // retry OFF only
  }
  if (!active()) return;
  if (now-lastContact >= WATCH_MS) { shutDown("WATCHDOG"); return; }
  if (driving) monitorDrive(now);
  if (turning && now-turnAt >= turnMs && !setTurn(0)) { shutDown("PCA"); return; }
  if (pose && now-lastGood > 250) { shutDown("ADC"); return; }
  if (active() && (pose || turning) && now-lastCheck >= 80) {
    lastCheck = now;
    if (!configOk() || (pose && !matches(LED4, armFrame, 20)) ||
        (turning && !matches(LED11, turnFrame, 4))) shutDown("PCA");
  }
}

void ok() { Serial.println(F("OK")); }
void reject(const char *reason) {
  if (active()) shutDown(reason);
  Serial.print(F("ERR "));
  Serial.println(reason);
}
void status(uint32_t now) {
  int32_t l, r;
  counts(l, r);
  Serial.print(F("S "));
  Serial.print(states[state]);
  Serial.print(' '); Serial.print(scanAt);
  for (uint8_t i = 0; i < 3; ++i) {
    Serial.print(' '); Serial.print(now-scanAt <= 200 ? mv[i] : -1);
  }
  Serial.print(' '); Serial.print(l);
  Serial.print(' '); Serial.print(r);
  Serial.print(' '); Serial.print(driving ? 1 : 0);
  Serial.print(' '); Serial.println(turning ? 1 : 0);
}
bool arg(const char *&p, uint16_t lo, uint16_t hi, uint16_t &out) {
  if (*p != ' ' || p[1] < '0' || p[1] > '9') return false;
  ++p;
  uint16_t n = 0;
  do {
    // All upper bounds are <= 5000, so the first out-of-range
    // multiplication is still representable on a 16-bit AVR.
    n = n * 10u + (*p++ - '0');
    if (n > hi) return false;
  } while (*p >= '0' && *p <= '9');
  out = n;
  return n >= lo;
}
void setPose(const char *p, uint32_t now) {
  uint16_t us[3];
  if (driving || turning || !arg(p,449,1750,us[0]) || !arg(p,976,1980,us[1]) ||
      !arg(p,800,1931,us[2]) || *p) return reject("POSE");
  if (!pose && (!goodScan || now-scanAt > 200)) return reject("ADC");
  // First command must be the raised carry18 start, with the jaw in one
  // of its two known start states. The replacement elbow only holds.
  if (!pose && (us[0] > 500 || (us[2] != 1117 && us[2] != 1610)))
    return reject("HOME");
  if (pose) {
    if (us[1] != lastUs[1]) return reject("ELBOW");
    if (now-lastPose < 20) return reject("RATE");
    for (uint8_t i = 0; i < 3; ++i)
      if (us[i] > lastUs[i]+35 || lastUs[i] > us[i]+35) return reject("STEP");
  }
  // CH4, OFF, CH6, OFF, CH8 latch on the same I2C STOP.
  pulse(armFrame, us[0]); pulse(armFrame+4, 0);
  pulse(armFrame+8, us[2]); pulse(armFrame+12, 0);
  pulse(armFrame+16, us[1]);
  if (!configOk() || !writeBytes(PCA, LED4, armFrame, 20) ||
      !matches(LED4, armFrame, 20)) return reject("PCA");
  memcpy(lastUs, us, sizeof us);
  lastPose = now;
  pose = true;
  ok();
}
void startDrive(const char *p, uint32_t now) {
  uint16_t pct;
  if (driveUsed || turnUsed || !arg(p,1,40,pct) || !arg(p,1,620,driveTicks) ||
      !arg(p,100,5000,driveMs) || *p) return reject("DRIVE");
  driveUsed = driving = true;
  counts(baseL, baseR);
  bestL = bestR = 0;
  driveAt = progressL = progressR = now;
  digitalWrite(DIR_L,HIGH);
  digitalWrite(DIR_R,LOW);
  uint8_t pwm = pct * 255u / 100u;
  analogWrite(PWM_L,pwm);
  analogWrite(PWM_R,pwm);
  ok();
}
void startTurn(const char *p, uint32_t now) {
  uint16_t us;
  if (turnUsed || driving || !arg(p,1000,2000,us) ||
      !arg(p,20,2500,turnMs) || *p) return reject("TURN");
  turnUsed = true;
  turnAt = now;
  if (!configOk() || !setTurn(us)) return reject("PCA");
  ok();
}
void command(const char *s) {
  guard(millis()); // a late PING may not rescue a timed-out session
  const uint32_t now = millis();
  if (!strcmp(s,"STOP")) {
    if (shutDown(nullptr)) ok(); else reject("OFF");
    return;
  }
  if (!strcmp(s,"HELLO")) {
    if (active()) shutDown("RECONNECT");
    hello = true;
    Serial.println(F("DEMO18 1"));
    return;
  }
  if (!strcmp(s,"WHY")) { Serial.println(why); return; }
  if (!strcmp(s,"STATUS")) { lastContact = now; return status(now); }
  if (!strcmp(s,"ARM")) {
    if (!hello || state != IDLE) return reject("STATE");
    if (!configOk() || !allOff()) { shutDown("PCA"); return reject("PCA"); }
    lastContact = millis();
    state = ARMED;
    return ok();
  }
  if (!active()) return reject("STATE");
  lastContact = now;
  if (!strcmp(s,"PING")) return ok();
  if (!strcmp(s,"BRAKE")) { brake(); return ok(); }
  if (!strcmp(s,"DONE")) {
    brake();
    if (turning && !setTurn(0)) return reject("PCA");
    state = HOLD;
    return ok();
  }
  if (state != ARMED) return reject("STATE");
  if (!strncmp(s,"POSE ",5)) return setPose(s+4,now);
  if (!strncmp(s,"DRIVE ",6)) return startDrive(s+5,now);
  if (!strncmp(s,"TURN ",5)) return startTurn(s+4,now);
  reject("COMMAND");
}
void receive() {
  static char buf[48];
  static uint8_t n;
  static bool bad, cr;
  for (uint8_t i = 0; i < sizeof buf && Serial.available(); ++i) {
    const char c = Serial.read();
    if (c == '\n') {
      buf[n] = 0;
      if (bad) reject("LINE");
      else if (n) command(buf);
      n = 0; bad = cr = false;
      break;
    }
    if (c == '\r' && !cr) { cr = true; continue; }
    if (cr || c < ' ' || c > '~' || n == sizeof buf-1) bad = true;
    else buf[n++] = c;
  }
}
} // namespace

void controllerSetup() {
  pinMode(PWM_L, OUTPUT); pinMode(PWM_R, OUTPUT);
  brake();
  pinMode(DIR_L, OUTPUT); pinMode(DIR_R, OUTPUT);
  wdt_enable(WDTO_1S);
  Wire.begin();
  Wire.setWireTimeout(3000, true);
  if (!initPca()) shutDown("PCA");
  pinMode(2, INPUT_PULLUP); pinMode(11, INPUT_PULLUP);
  pinMode(3, INPUT_PULLUP); pinMode(A1, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(2), leftEdge, CHANGE);
  attachInterrupt(digitalPinToInterrupt(3), rightEdge, CHANGE);
  Serial.begin(115200);
}
void controllerLoop() {
  wdt_reset();
  guard(millis());
  receive();
  pollAdc(millis());
}
