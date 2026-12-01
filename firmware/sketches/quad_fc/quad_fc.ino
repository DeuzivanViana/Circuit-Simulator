// Quadcopter flight controller for an ATmega328P at 16 MHz (Arduino Nano class).
//
//   PPM receiver  -> D2 (INT0), 8 channels: roll, pitch, throttle, yaw, arm, mode
//   MPU-6050      -> A4 (SDA) / A5 (SCL), 400 kHz
//   ESCs          -> D9, D10 (Timer1) and D11, D3 (Timer2), 488 Hz PWM, 1000-2000 µs
//   Status LED    -> D13 (blinks while calibrating, solid when armed)
//
// Quad X, seen from above, +Y forward, +X right:
//   M1 front-right CCW (D9)    M4 front-left CW (D3)
//   M2 rear-right  CW  (D10)   M3 rear-left CCW (D11)
//
// Angle mode (default): sticks command the tilt (max 30°), a complementary filter
// estimates attitude from gyro + accelerometer, cascaded angle -> rate PID loops.
// Acro mode (channel 6 high): sticks command rotation rates.
// Arming: arm switch high with the throttle stick low. Loop: 250 Hz.
#include <Arduino.h>
#include <Wire.h>

const uint8_t MPU = 0x68;
const uint8_t PIN_LED = 13;

// ---- PPM input -----------------------------------------------------------------
volatile uint16_t ppm[8] = {1500, 1500, 1000, 1500, 1000, 1000, 1500, 1500};
volatile uint8_t ppm_ch = 0;
volatile uint32_t ppm_last = 0, ppm_frame_time = 0;

void ppm_isr() {
  uint32_t now = micros();
  uint32_t dt = now - ppm_last;
  ppm_last = now;
  if (dt > 3000) { ppm_ch = 0; ppm_frame_time = now; return; }
  if (ppm_ch < 8) ppm[ppm_ch++] = dt;
}

// ---- ESC output ----------------------------------------------------------------
void esc_begin() {
  pinMode(9, OUTPUT); pinMode(10, OUTPUT); pinMode(11, OUTPUT); pinMode(3, OUTPUT);
  // Timer1: fast PWM, TOP = ICR1, prescaler 8 (0.5 µs), period 2.048 ms.
  TCCR1A = _BV(COM1A1) | _BV(COM1B1) | _BV(WGM11);
  TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS11);
  ICR1 = 4095;
  // Timer2: fast PWM 8-bit, prescaler 128 (8 µs), period 2.048 ms.
  TCCR2A = _BV(COM2A1) | _BV(COM2B1) | _BV(WGM21) | _BV(WGM20);
  TCCR2B = _BV(CS22) | _BV(CS20);
}

void esc_write(uint16_t m1, uint16_t m2, uint16_t m3, uint16_t m4) {
  OCR1A = m1 * 2;   // D9
  OCR1B = m2 * 2;   // D10
  OCR2A = m3 / 8;   // D11
  OCR2B = m4 / 8;   // D3
}

// ---- IMU -----------------------------------------------------------------------
void mpu_write(uint8_t reg, uint8_t v) {
  Wire.beginTransmission(MPU); Wire.write(reg); Wire.write(v); Wire.endTransmission();
}

int16_t raw[7];
bool mpu_read() {
  Wire.beginTransmission(MPU); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU, (uint8_t)14) != 14) return false;
  for (uint8_t i = 0; i < 7; i++) raw[i] = (Wire.read() << 8) | Wire.read();
  return true;
}

const float ACC_LSB = 4096.0;   // ±8 g
const float GYR_LSB = 65.5;     // ±500 °/s
float gbias[3] = {0, 0, 0};

// ---- Controller state ------------------------------------------------------------
float roll = 0, pitch = 0;           // degrees: roll right +, nose up +
float i_roll = 0, i_pitch = 0, i_yaw = 0;
float last_gr = 0, last_gp = 0;
bool armed = false;
uint32_t last_loop = 0;

float stick(uint16_t us) {
  float v = ((int)us - 1500) / 500.0;   // cast: on AVR uint16_t - int is unsigned
  if (v > -0.02 && v < 0.02) v = 0;
  return constrain(v, -1, 1);
}

void calibrate() {
  long sum[3] = {0, 0, 0};
  const int N = 400;
  for (int i = 0; i < N; i++) {
    digitalWrite(PIN_LED, (i / 25) & 1);
    while (!mpu_read()) {}
    for (uint8_t k = 0; k < 3; k++) sum[k] += raw[4 + k];
    delay(3);
  }
  for (uint8_t k = 0; k < 3; k++) gbias[k] = sum[k] / (float)N;
  // Start the attitude from the accelerometer.
  float ax = raw[0], ay = raw[1], az = raw[2];
  pitch = atan2(ay, az) * RAD_TO_DEG;
  roll = atan2(-ax, az) * RAD_TO_DEG;
}

void setup() {
  pinMode(PIN_LED, OUTPUT);
  esc_begin();
  esc_write(1000, 1000, 1000, 1000);
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(400000);
  delay(100);
  mpu_write(0x6B, 0x01);   // wake, PLL on gyro X
  mpu_write(0x1A, 0x03);   // DLPF 44 Hz
  mpu_write(0x1B, 0x08);   // ±500 °/s
  mpu_write(0x1C, 0x10);   // ±8 g
  attachInterrupt(digitalPinToInterrupt(2), ppm_isr, FALLING);
  Serial.println(F("quad_fc: calibrating gyro, keep still"));
  calibrate();
  Serial.print(F("gyro bias (lsb): ")); Serial.print(gbias[0]); Serial.print(' ');
  Serial.print(gbias[1]); Serial.print(' '); Serial.println(gbias[2]);
  Serial.println(F("ready: arm with the switch and throttle low"));
  last_loop = micros();
}

void loop() {
  uint32_t now = micros();
  if (now - last_loop < 4000) return;
  float dt = (now - last_loop) * 1e-6;
  last_loop = now;
  if (!mpu_read()) return;

  // Rates (°/s) in the body frame: gx = pitch rate (nose up +), gy = roll rate
  // (right side down +), gz = yaw rate (counter-clockwise +).
  float gx = (raw[4] - gbias[0]) / GYR_LSB;
  float gy = (raw[5] - gbias[1]) / GYR_LSB;
  float gz = (raw[6] - gbias[2]) / GYR_LSB;
  float ax = raw[0] / ACC_LSB, ay = raw[1] / ACC_LSB, az = raw[2] / ACC_LSB;
  // Complementary filter (accelerometer trusted only near 1 g).
  pitch += gx * dt;
  roll += gy * dt;
  float an = sqrt(ax * ax + ay * ay + az * az);
  if (an > 0.85 && an < 1.15) {
    pitch = 0.996 * pitch + 0.004 * atan2(ay, az) * RAD_TO_DEG;
    roll = 0.996 * roll + 0.004 * atan2(-ax, az) * RAD_TO_DEG;
  }

  noInterrupts();
  uint16_t ch[8];
  for (uint8_t i = 0; i < 8; i++) ch[i] = ppm[i];
  uint32_t frame = ppm_frame_time;
  interrupts();
  // Age measured after the copy: the ISR may have run since 'now' was sampled.
  bool signal = (micros() - frame) < 100000UL;
  bool arm_sw = signal && ch[4] > 1700;
  bool acro = ch[5] > 1700;
  uint16_t thr = signal ? constrain(ch[2], 1000, 2000) : 1000;

  if (!armed && arm_sw && thr < 1080) { armed = true; i_roll = i_pitch = i_yaw = 0; Serial.println(F("ARMED")); }
  if (armed && !arm_sw) { armed = false; Serial.println(F("disarmed")); }
  if (armed && !signal) { armed = false; Serial.println(F("failsafe: signal lost")); }
  digitalWrite(PIN_LED, armed);

  // Setpoints.
  float sr = stick(ch[0]), sp = stick(ch[1]), sy = stick(ch[3]);
  float want_gr, want_gp;
  if (acro) {
    want_gr = sr * 300.0;
    want_gp = -sp * 300.0;
  } else {
    want_gr = 3.0 * (sr * 30.0 - roll);
    want_gp = 3.0 * (-sp * 30.0 - pitch);
  }
  float want_gz = -sy * 180.0;

  // Rate PID (output in µs), derivative on measurement.
  const float KP = 0.18, KI = 0.6, KD = 0.006, KPY = 1.5, KIY = 1.5;
  float er = want_gr - gy, ep = want_gp - gx, ey = want_gz - gz;
  bool airborne = armed && thr > 1150;
  if (airborne) {
    i_roll = constrain(i_roll + er * dt, -80, 80);
    i_pitch = constrain(i_pitch + ep * dt, -80, 80);
    i_yaw = constrain(i_yaw + ey * dt, -80, 80);
  }
  float u_roll = KP * er + KI * i_roll - KD * (gy - last_gr) / dt;
  float u_pitch = KP * ep + KI * i_pitch - KD * (gx - last_gp) / dt;
  float u_yaw = constrain(KPY * ey + KIY * i_yaw, -200, 200);
  last_gr = gy; last_gp = gx;

  // Tilt compensation keeps the vertical thrust while leaning.
  float t = thr;
  if (airborne && !acro) {
    float c = cos(roll * DEG_TO_RAD) * cos(pitch * DEG_TO_RAD);
    if (c > 0.7) t = 1000 + (thr - 1000) / c;
  }
  // Mixer (see layout above): u_pitch > 0 lifts the nose, u_roll > 0 drops the right
  // side, u_yaw > 0 turns counter-clockwise (speeds up the CW propellers).
  float m1 = t + u_pitch - u_roll - u_yaw;
  float m2 = t - u_pitch - u_roll + u_yaw;
  float m3 = t - u_pitch + u_roll - u_yaw;
  float m4 = t + u_pitch + u_roll + u_yaw;
  // Desaturate: shift all four together so the differences (the attitude control)
  // survive when one motor would pass full or idle throttle.
  float hi = max(max(m1, m2), max(m3, m4)), lo = min(min(m1, m2), min(m3, m4));
  float shift = hi > 2000 ? 2000 - hi : (lo < 1100 ? 1100 - lo : 0);
  m1 += shift; m2 += shift; m3 += shift; m4 += shift;
  if (!armed) {
    esc_write(1000, 1000, 1000, 1000);
  } else if (!airborne) {
    esc_write(1100, 1100, 1100, 1100);    // idle spin, no control on the ground
  } else {
    esc_write(constrain(m1, 1100, 2000), constrain(m2, 1100, 2000), constrain(m3, 1100, 2000), constrain(m4, 1100, 2000));
  }

  static uint8_t n = 0;
  if (++n >= 125) {   // 2 Hz telemetry
    n = 0;
    Serial.print(armed ? F("ARM ") : F("--- "));
    Serial.print(F("thr ")); Serial.print(thr);
    Serial.print(F(" roll ")); Serial.print(roll, 1);
    Serial.print(F(" pitch ")); Serial.print(pitch, 1);
    Serial.print(F(" yaw/s ")); Serial.println(gz, 0);
  }
}
