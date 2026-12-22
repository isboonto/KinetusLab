// KinetusLab IO — lets KinetusLab's Arduino blocks read and write this board's pins while a model
// runs on the PC (Connected IO, as Simulink's Arduino support package).
//
// 1. Open this file in the Arduino IDE, choose your board (Tools > Board, e.g. Arduino Uno) and its
//    port, and press Upload. You only do this once. (Or KinetusLab: Model settings > Upload the sketch.)
//    It runs on the Uno (R3 and R4), Mega 2560 and Nano.
// 2. Close the Arduino IDE's Serial Monitor (only one program can use the port).
// 3. In KinetusLab, put Arduino blocks in the model, choose the port in Model settings and press Run.
//
// Safety: every output turns off when the PC has sent nothing for 250 ms (a crashed program, an
// unplugged cable) and when a run ends.
//
// The protocol (KinetusLab's src/arduino.rs): every message is
//   0xA5, command, payload length n, n payload bytes, checksum (XOR of command, n and the payload).
// Licence: MIT. Part of KinetusLab, https://github.com/isboonto/KinetusLab

#include <Wire.h>

// boards whose core has no NOT_AN_INTERRUPT (UNO R4) give every pin an interrupt
#ifndef NOT_AN_INTERRUPT
#define NOT_AN_INTERRUPT -1
#endif

const uint8_t PROTOCOL = 2;
const unsigned long WATCHDOG_MS = 250;
const uint8_t MAXCH = 16;

enum Kind { ANALOG_IN = 1, DIGITAL_IN = 2, DIGITAL_OUT = 3, PWM_OUT = 4, ENCODER = 5, MOTOR_OUT = 6, IMU = 7 };

struct Channel {
  uint8_t kind, pin, pin2;
  int8_t enc;  // which encoder (ENCODER only)
};

Channel ch[MAXCH];
uint8_t nch = 0;
bool active = false;       // configured by the PC
bool outputsOn = false;    // an output has been written since the last switch-off
unsigned long lastFrame = 0;

// ---- quadrature encoders: at most two, channel A on an interrupt pin ----
volatile long encCount[2];
volatile uint8_t encState[2];
uint8_t encA[2], encB[2];
bool encX4[2];
uint8_t nenc = 0;
// index (old AB << 2) | new AB: +1 or -1 per edge, 0 for no change or a missed step
const int8_t QDEC[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

void encUpdate(uint8_t e) {
  uint8_t a = digitalRead(encA[e]), b = digitalRead(encB[e]);
  if (encX4[e]) {
    uint8_t s = (a << 1) | b;
    encCount[e] += QDEC[(encState[e] << 2) | s];
    encState[e] = s;
  } else {
    // only A interrupts: count both edges of A, the direction from B
    encCount[e] += (a == b) ? -1 : 1;
  }
}
void enc0() { encUpdate(0); }
void enc1() { encUpdate(1); }

// an interrupt pin on this board, for counting 4 per line (the UNO R4's core says yes to every pin,
// so only the pins known to have one)
bool interruptPin(uint8_t p) {
  if (p == 2 || p == 3) return true;
#if defined(ARDUINO_AVR_MEGA2560)
  if (p >= 18 && p <= 21) return true;
#endif
  return false;
}

// ---- the motion sensor (IMU): an MPU6050, or an MPU6500/9250, on SDA and SCL ----
// Set to +-2 g (16384 counts per g) and +-500 deg/s (65.5 counts per deg/s), low-pass filter about 42 Hz.
uint8_t imuAddr = 0;  // 0: none found
bool imuUsed = false;

bool imuWrite(uint8_t reg, uint8_t v) {
  Wire.beginTransmission(imuAddr);
  Wire.write(reg);
  Wire.write(v);
  return Wire.endTransmission() == 0;
}

bool imuRead(uint8_t reg, uint8_t *p, uint8_t n) {
  Wire.beginTransmission(imuAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(imuAddr, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) p[i] = Wire.read();
  return true;
}

bool imuBegin() {
  Wire.begin();
  Wire.setClock(400000);
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(3000, true);  // a loose wire must not freeze the sketch (and its watchdog)
#endif
  for (uint8_t a = 0x68; a <= 0x69; a++) {
    uint8_t who = 0;
    imuAddr = a;
    if (!imuRead(0x75, &who, 1)) continue;
    if (who != 0x68 && who != 0x70 && who != 0x71 && who != 0x73) continue;
    bool ok = imuWrite(0x6B, 0x01)      // awake, clock from the gyro
              && imuWrite(0x1A, 0x03)   // low-pass filter
              && imuWrite(0x1B, 0x08)   // gyro +-500 deg/s
              && imuWrite(0x1C, 0x00);  // accelerometer +-2 g
    if (ok && who != 0x68) ok = imuWrite(0x1D, 0x03);  // its accelerometer has a filter of its own
    if (ok) {
      delay(50);  // the gyro starts up
      return true;
    }
  }
  imuAddr = 0;
  return false;
}

// ---- the board ----
uint8_t boardKind() {
#if defined(ARDUINO_AVR_UNO)
  return 1;
#elif defined(ARDUINO_AVR_MEGA2560)
  return 2;
#elif defined(ARDUINO_UNOR4_WIFI) || defined(ARDUINO_UNOR4_MINIMA)
  return 3;
#else
  return 0;
#endif
}

void allOff() {
  for (uint8_t i = 0; i < nch; i++) {
    if (ch[i].kind == PWM_OUT) analogWrite(ch[i].pin, 0);
    if (ch[i].kind == DIGITAL_OUT) digitalWrite(ch[i].pin, LOW);
    if (ch[i].kind == MOTOR_OUT) {  // both inputs low: the motor turns freely
      analogWrite(ch[i].pin, 0);
      analogWrite(ch[i].pin2, 0);
    }
  }
  outputsOn = false;
}

void detachEncoders() {
  for (uint8_t i = 0; i < nch; i++) {
    if (ch[i].kind == ENCODER) {
      detachInterrupt(digitalPinToInterrupt(ch[i].pin));
      if (encX4[ch[i].enc]) detachInterrupt(digitalPinToInterrupt(ch[i].pin2));
    }
  }
  nenc = 0;
}

// ---- frames ----
void sendFrame(uint8_t cmd, const uint8_t *p, uint8_t n) {
  uint8_t x = cmd ^ n;
  Serial.write(0xA5);
  Serial.write(cmd);
  Serial.write(n);
  for (uint8_t i = 0; i < n; i++) {
    Serial.write(p[i]);
    x ^= p[i];
  }
  Serial.write(x);
}

void reply(uint8_t cmd, uint8_t a, uint8_t b) {
  uint8_t p[2] = {a, b};
  sendFrame(cmd, p, 2);
}

// returns 0 when OK, else an error code (1 = the pin cannot do that, 2 = too many encoders, 3 = too many channels,
// 4 = no motion sensor answers)
uint8_t configure(const uint8_t *p, uint8_t n, uint8_t *bad) {
  allOff();
  detachEncoders();
  nch = 0;
  active = false;
  imuUsed = false;
  uint8_t count = n / 3;
  if (count > MAXCH) { *bad = MAXCH; return 3; }
  for (uint8_t i = 0; i < count; i++) {
    Channel c = {p[3 * i], p[3 * i + 1], p[3 * i + 2], -1};
    *bad = i;
    switch (c.kind) {
      case ANALOG_IN:
        if (c.pin >= NUM_ANALOG_INPUTS) return 1;
        break;
      case DIGITAL_IN:
      case DIGITAL_OUT:
        if (c.pin < 2 || c.pin >= NUM_DIGITAL_PINS) return 1;
        break;
      case PWM_OUT:
        if (c.pin < 2 || c.pin >= NUM_DIGITAL_PINS || !digitalPinHasPWM(c.pin)) return 1;
        break;
      case ENCODER:
        if (nenc >= 2) return 2;
        if (c.pin < 2 || c.pin >= NUM_DIGITAL_PINS || c.pin2 < 2 || c.pin2 >= NUM_DIGITAL_PINS || c.pin == c.pin2) return 1;
        if ((int)digitalPinToInterrupt(c.pin) == NOT_AN_INTERRUPT) return 1;
        c.enc = nenc++;
        break;
      case MOTOR_OUT:
        if (c.pin < 2 || c.pin >= NUM_DIGITAL_PINS || !digitalPinHasPWM(c.pin)) return 1;
        if (c.pin2 < 2 || c.pin2 >= NUM_DIGITAL_PINS || !digitalPinHasPWM(c.pin2) || c.pin == c.pin2) return 1;
        break;
      case IMU:
        if (c.pin > 5) return 1;
        if (!imuUsed && !imuBegin()) return 4;
        imuUsed = true;
        break;
      default:
        return 1;
    }
    ch[i] = c;
  }
  nch = count;
  for (uint8_t i = 0; i < nch; i++) {
    Channel &c = ch[i];
    switch (c.kind) {
      case DIGITAL_IN: pinMode(c.pin, INPUT); break;
      case DIGITAL_OUT: pinMode(c.pin, OUTPUT); digitalWrite(c.pin, LOW); break;
      case PWM_OUT: pinMode(c.pin, OUTPUT); analogWrite(c.pin, 0); break;
      case MOTOR_OUT:
        pinMode(c.pin, OUTPUT);
        pinMode(c.pin2, OUTPUT);
        analogWrite(c.pin, 0);
        analogWrite(c.pin2, 0);
        break;
      case ENCODER: {
        uint8_t e = c.enc;
        encA[e] = c.pin;
        encB[e] = c.pin2;
        pinMode(c.pin, INPUT_PULLUP);
        pinMode(c.pin2, INPUT_PULLUP);
        // 4 counts per line when B is on an interrupt pin too
        encX4[e] = interruptPin(c.pin2);
        encState[e] = (digitalRead(c.pin) << 1) | digitalRead(c.pin2);
        encCount[e] = 0;
        attachInterrupt(digitalPinToInterrupt(c.pin), e == 0 ? enc0 : enc1, CHANGE);
        if (encX4[e]) attachInterrupt(digitalPinToInterrupt(c.pin2), e == 0 ? enc0 : enc1, CHANGE);
        break;
      }
      default: break;
    }
  }
  active = true;
  return 0;
}

void readInputs() {
  uint8_t out[4 * MAXCH];
  uint8_t n = 0;
  // the motion sensor: all its values at one instant (accelerometer x y z, temperature, gyro x y z)
  uint8_t m[14];
  if (imuUsed && !imuRead(0x3B, m, 14) && !imuRead(0x3B, m, 14)) {
    // a controller must not go on with old values: everything off, and the PC stops the run
    allOff();
    active = false;
    reply('e', 4, 0);
    return;
  }
  for (uint8_t i = 0; i < nch; i++) {
    long v;
    switch (ch[i].kind) {
      case ANALOG_IN: v = analogRead(A0 + ch[i].pin); break;
      case DIGITAL_IN: v = digitalRead(ch[i].pin); break;
      case ENCODER:
        noInterrupts();
        v = encCount[ch[i].enc];
        interrupts();
        break;
      case IMU: {
        uint8_t k = 2 * (ch[i].pin < 3 ? ch[i].pin : ch[i].pin + 1);  // skip the temperature
        v = (int16_t)(((uint16_t)m[k] << 8) | m[k + 1]);
        break;
      }
      default: continue;
    }
    out[n++] = v & 0xFF;
    out[n++] = (v >> 8) & 0xFF;
    out[n++] = (v >> 16) & 0xFF;
    out[n++] = (v >> 24) & 0xFF;
  }
  sendFrame('r', out, n);
}

void writeOutputs(const uint8_t *p, uint8_t n) {
  uint8_t k = 0;
  for (uint8_t i = 0; i < nch && 2 * k + 1 < n; i++) {
    uint8_t kind = ch[i].kind;
    if (kind != PWM_OUT && kind != DIGITAL_OUT && kind != MOTOR_OUT) continue;
    int v = (int)(int16_t)(p[2 * k] | (p[2 * k + 1] << 8));
    k++;
    if (kind == PWM_OUT) analogWrite(ch[i].pin, constrain(v, 0, 255));
    else if (kind == MOTOR_OUT) {
      // an H-bridge with two inputs (DRV8833): one input high, the other low for |v|/255 of the time,
      // shorted (braking) for the rest, so the mean voltage is v/255 of the supply; v = 0 brakes
      v = constrain(v, -255, 255);
      analogWrite(ch[i].pin, v >= 0 ? 255 : 255 + v);
      analogWrite(ch[i].pin2, v >= 0 ? 255 - v : 255);
    }
    else digitalWrite(ch[i].pin, v ? HIGH : LOW);
  }
  outputsOn = true;
}

void handle(uint8_t cmd, const uint8_t *p, uint8_t n) {
  lastFrame = millis();
  switch (cmd) {
    case 'H': reply('h', PROTOCOL, boardKind()); break;
    case 'C': {
      uint8_t bad = 0, e = configure(p, n, &bad);
      if (e == 0) { uint8_t ok = 0; sendFrame('c', &ok, 1); }
      else reply('c', e, bad);
      break;
    }
    case 'R': if (active) readInputs(); break;
    case 'W': if (active) writeOutputs(p, n); break;
    case 'X': allOff(); active = false; sendFrame('x', 0, 0); break;
    default: break;
  }
}

// ---- the frame reader ----
uint8_t state = 0, cmd = 0, len = 0, got = 0, sum = 0;
uint8_t payload[64];

void setup() {
  Serial.begin(115200);
}

void loop() {
  while (Serial.available() > 0) {
    uint8_t b = Serial.read();
    switch (state) {
      case 0: if (b == 0xA5) state = 1; break;
      case 1: cmd = b; sum = b; state = 2; break;
      case 2:
        len = b; sum ^= b; got = 0;
        state = len > sizeof(payload) ? 0 : (len == 0 ? 4 : 3);
        break;
      case 3:
        payload[got++] = b; sum ^= b;
        if (got == len) state = 4;
        break;
      case 4:
        if (b == sum) handle(cmd, payload, len);
        state = 0;
        break;
    }
  }
  // the watchdog: no word from the PC for a while, every output off
  if (outputsOn && millis() - lastFrame > WATCHDOG_MS) allOff();
}
