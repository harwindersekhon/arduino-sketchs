/*
 * 4WD skid-steer car
 *   Arduino Uno + HC-10 (Dabble GamePad) + L298N + 4x BO motors (2 per side)
 *   25V voltage sensor module (divide-by-5) on A0, ACS712-20A current sensor on A1
 *   2S 18650 pack (2S1P or 2S2P) through a 2S BMS
 *
 * Controls (Dabble GamePad, Digital or Joystick mode):
 *   Up / Down            forward / reverse
 *   Left / Right         spin in place (reduced power)
 *   Up+Left, Up+Right    arc turn (inner side stops)
 *   Joystick             proportional arcade drive
 *
 * Protection:
 *   - Speed is voltage-compensated, so it stays the same as the battery drains
 *   - Limp mode (reduced speed) when the battery is low
 *   - Latched low-voltage cutoff (power-cycle to reset)
 *   - Stall cutoff: release all controls to re-arm
 *   - Soft start and cut-to-zero before reversing
 *
 * LED 13: slow blink = battery low, fast blink = cutoff, solid = stall lock
 * Serial Monitor (9600): volts, amps, left/right PWM, every 500 ms
 */
#define CUSTOM_SETTINGS
#define INCLUDE_GAMEPAD_MODULE
#include <Dabble.h>

/* ========= HC-10 ========= */
#define BT_RX 2
#define BT_TX 3
// HC-10 STATE pin (HIGH while connected). Set to e.g. 7 once wired, so the car
// stops if Bluetooth drops while a button is held. -1 = not wired.
#define BT_STATE_PIN -1

/* ========= L298N: 2 BO motors in parallel per side ========= */
// Left and right swapped?  -> swap these two groups.
// One side runs backwards? -> swap that side's two IN pin numbers.
#define L_EN  6
#define L_IN1 10
#define L_IN2 11
#define R_EN  5
#define R_IN1 8
#define R_IN2 9

/* ========= SENSORS ========= */
#define VOLT_PIN A0
#define CURR_PIN A1
#define LED_PIN  13

const float VREF        = 5.0;    // measure the Arduino 5V pin and put the real value here
const float VDIV        = 5.0;    // 25V module divides by 5; fine-tune against a multimeter
const float ACS_V_PER_A = 0.100;  // ACS712-20A = 100 mV/A (5A: 0.185, 30A: 0.066)

/* ========= TUNING ========= */
const float V_LOW      = 7.0;     // 2S: limp mode below this (3.5 V/cell)
const float V_CUTOFF   = 6.4;     // 2S: stop driving (3.2 V/cell under load)
const float V_NO_BATT  = 3.0;     // below this the battery is off (USB only)
const float L298_DROP  = 2.0;     // volts lost inside the L298N
const float MOTOR_V    = 5.0;     // full-speed voltage at the motors (BO: 3-12 V)
const float LIMP_SCALE = 0.6;     // speed in limp mode
const float SPIN_SCALE = 0.7;     // power for spin turns (they draw near-stall current)
const int   MIN_PWM    = 70;      // lowest PWM that still turns the wheels
const int   RAMP_STEP  = 15;      // PWM added per loop -> full speed in ~250 ms
const float I_STALL    = 3.0;     // amps, all motors: above spin-turn, below wall-push
const unsigned long STALL_MS  = 250;
const unsigned long CUTOFF_MS = 2000;
#define LOOP_DELAY 20

float acsZero, vBatt, iMotor = 0;
bool cutoff = false, stallLock = false;
int outL = 0, outR = 0;                    // signed PWM being applied, -255..255
unsigned long lowSince = 0, stallSince = 0;

/* ================= SETUP ================= */
void setup() {
  Serial.begin(9600);
  Dabble.begin(9600, BT_RX, BT_TX);

  pinMode(L_EN, OUTPUT); pinMode(L_IN1, OUTPUT); pinMode(L_IN2, OUTPUT);
  pinMode(R_EN, OUTPUT); pinMode(R_IN1, OUTPUT); pinMode(R_IN2, OUTPUT);
  pinMode(LED_PIN, OUTPUT);
#if BT_STATE_PIN >= 0
  pinMode(BT_STATE_PIN, INPUT);
#endif
  setSide(L_EN, L_IN1, L_IN2, 0);
  setSide(R_EN, R_IN1, R_IN2, 0);

  // Motors are off, so whatever the ACS712 reads now counts as zero motor current
  long z = 0;
  for (int i = 0; i < 200; i++) { z += analogRead(CURR_PIN); delay(1); }
  acsZero = z / 200.0 * VREF / 1023.0;
  vBatt = analogRead(VOLT_PIN) * VREF / 1023.0 * VDIV;
}

/* ================= LOOP ================= */
void loop() {
  Dabble.processInput();
  readSensors();

  /* -------- 1. Driver input -> left/right demand, -1..1 -------- */
  float x = 0, y = 0;
  if (GamePad.getRadius() > 0) {             // Joystick mode, radius 1..7
    x = GamePad.getXaxisData() / 7.0;
    y = GamePad.getYaxisData() / 7.0;
  } else {                                   // Digital mode (D-pad)
    if (GamePad.isUpPressed())    y =  1;
    if (GamePad.isDownPressed())  y = -1;
    if (GamePad.isRightPressed()) x =  1;
    if (GamePad.isLeftPressed())  x = -1;
  }
  float l = y + x, r = y - x;                // arcade mix
  float m = max(1.0, max(fabs(l), fabs(r)));
  l /= m;
  r /= m;
  if (l * r < 0) { l *= SPIN_SCALE; r *= SPIN_SCALE; }   // spinning in place
  bool driving = (l != 0 || r != 0);

  /* -------- 2. Protection -------- */
  bool battOn = vBatt > V_NO_BATT;
  if (heldFor(battOn && vBatt < V_CUTOFF, lowSince, CUTOFF_MS)) cutoff = true;  // latched
  if (heldFor(iMotor > I_STALL, stallSince, STALL_MS)) stallLock = true;
  if (!driving) stallLock = false;           // release the controls to re-arm

  bool linkOk = true;
#if BT_STATE_PIN >= 0
  linkOk = digitalRead(BT_STATE_PIN) == HIGH;
#endif
  if (cutoff || stallLock || !linkOk) l = r = 0;

  /* -------- 3. Drive -------- */
  int maxPwm = targetPWM();
  outL = ramp(outL, toPwm(l, maxPwm));
  outR = ramp(outR, toPwm(r, maxPwm));
  setSide(L_EN, L_IN1, L_IN2, outL);
  setSide(R_EN, R_IN1, R_IN2, outR);

  updateLed();
  printTelemetry();
  delay(LOOP_DELAY);
}

/* ================= SENSORS ================= */

void readSensors() {
  long v = 0, c = 0;
  for (byte i = 0; i < 16; i++) {
    v += analogRead(VOLT_PIN);
    c += analogRead(CURR_PIN);
  }
  float vNow = v / 16.0 * VREF / 1023.0 * VDIV;
  // fabs: reads correctly whichever way round the ACS712 is wired
  float iNow = fabs(c / 16.0 * VREF / 1023.0 - acsZero) / ACS_V_PER_A;
  vBatt  += 0.1 * (vNow - vBatt);            // slow filter: battery level
  iMotor += 0.3 * (iNow - iMotor);           // faster filter: stall detection
}

// True once cond has been true continuously for ms milliseconds
bool heldFor(bool cond, unsigned long &since, unsigned long ms) {
  if (!cond) { since = 0; return false; }
  if (since == 0) since = millis();
  return millis() - since >= ms;
}

/* ================= MOTORS ================= */

// PWM that puts MOTOR_V on the motors at the present battery voltage
int targetPWM() {
  float avail = vBatt - L298_DROP;
  if (avail < 1.0) return 0;
  float pwm = MOTOR_V / avail * 255;
  if (vBatt < V_LOW) pwm *= LIMP_SCALE;
  return constrain((int)pwm, 0, 255);
}

// Demand -1..1 -> signed PWM, skipping the dead zone where BO motors don't turn
int toPwm(float v, int maxPwm) {
  if (fabs(v) < 0.1 || maxPwm == 0) return 0;
  int lo = min(MIN_PWM, maxPwm);
  int p = lo + fabs(v) * (maxPwm - lo);
  return v > 0 ? p : -p;
}

// Stop instantly, cut to zero before reversing, speed up gradually (soft start)
int ramp(int out, int target) {
  if (target == 0 || (long)out * target < 0) return 0;
  int step = (out == 0) ? MIN_PWM : RAMP_STEP;     // start where the wheels begin to turn
  if (target > 0) return min(out + step, target);
  return max(out - step, target);
}

// out: -255..255 (negative = reverse, 0 = coast)
void setSide(byte en, byte inA, byte inB, int out) {
  digitalWrite(inA, out > 0 ? HIGH : LOW);
  digitalWrite(inB, out < 0 ? HIGH : LOW);
  analogWrite(en, abs(out));
}

/* ================= STATUS ================= */

void updateLed() {
  bool on = false;
  if (stallLock)                                on = true;                     // solid
  else if (cutoff)                              on = (millis() / 100) % 2;     // fast blink
  else if (vBatt > V_NO_BATT && vBatt < V_LOW)  on = (millis() / 500) % 2;     // slow blink
  digitalWrite(LED_PIN, on ? HIGH : LOW);
}

void printTelemetry() {
  static unsigned long last = 0;
  if (millis() - last < 500) return;
  last = millis();
  Serial.print(vBatt, 2);  Serial.print(" V  ");
  Serial.print(iMotor, 2); Serial.print(" A  L=");
  Serial.print(outL);      Serial.print(" R=");
  Serial.print(outR);
  if (cutoff)    Serial.print("  CUTOFF");
  if (stallLock) Serial.print("  STALL");
  Serial.println();
}
