/*
 * =====================================================================
 *  Bluetooth RC Car  -  Dabble GamePad + HC-10 (BLE)
 *  Arduino Uno + L298N + 4S 18650 pack (12.0 - 16.8 V)
 *  Sensors: 25V voltage sensor module on A0, ACS712 20A module on A1
 * =====================================================================
 *  Controls (Dabble GamePad, digital mode)
 *    UP / DOWN          -> forward / backward
 *    LEFT / RIGHT       -> skid-steer spin on the spot
 *    UP/DOWN + L/R      -> gentle arc turn (inner side slowed)
 *    CROSS              -> instant stop
 *    Let go of the D-pad -> motors off at once (no ramp-down)
 *
 *  Smart drive
 *    - Soft start ramp (no current spikes, no wheel spin)
 *    - Short pause at standstill before changing direction
 *    - Current governor keeps motor current around 1.0 A
 *    - Overcurrent trip (jam / short) and stall cut-off, then cool-down
 *    - Battery compensation: same speed on a full or a tired pack
 *    - Low-battery speed limit and deep-discharge cut-off (4S Li-ion)
 *    - Bluetooth failsafe on the HC-10 STATE pin: car stops if link drops
 *    - Lost or damaged button message: car stops, press again to drive
 *    - Watchdog: if the program ever hangs, the Uno restarts, motors off
 *    - After any stop condition the D-pad must be released before the
 *      car will move again (no surprise take-off)
 *
 *  Status LED  (D13): solid = ready | slow blink = waiting for phone |
 *                     fast blink = fault or battery problem
 *  Voltage LED (D4) : solid below 14.0 V | blinks above, faster = more voltage
 *                     (off = no battery)
 *  Current LED (D12): solid below 0.30 A | blinks above, one step faster for
 *                     every extra 0.20 A up to 3 A
 *  Serial Monitor (9600 baud) prints live voltage / current / PWM.
 * =====================================================================
 */

// The Dabble library is deliberately not used: it keeps the last button
// state forever if a "released" message is lost, and a damaged message makes
// it write through a NULL pointer, which can crash the Uno with the motors on.
// The small receiver in the BLUETOOTH GAMEPAD section replaces it.
#include <SoftwareSerial.h>
#include <avr/wdt.h>

/* ========= HC-10 BLUETOOTH ========= */
#define BT_RX        2
#define BT_TX        3
#define BT_STATE     7      // HIGH while the phone is connected
#define USE_BT_STATE 1      // 0 = ignore STATE pin (disables link-loss failsafe)

/* ========= BUTTON FAILSAFE =========
 * If the app repeats its messages while a button is held, the sketch notices
 * and stops the car PAD_REPEAT_TIMEOUT_MS after they cease. If the app only
 * reports changes, a lost "released" message can't be seen directly, so one
 * press drives for at most PAD_HOLD_MAX_MS; press again to continue.
 */
#define PAD_HOLD_MAX_MS        3000
#define PAD_REPEAT_TIMEOUT_MS  400
#define PAD_REPEAT_GAP_MS      150   // repeats this close together count
#define FRAME_GAP_MS           100   // longer silence inside a message = damaged

/* ========= L298N ========= */
// Motor A output (OUT1/OUT2) = LEFT side motors
#define ENA 5
#define IN1 8
#define IN2 9

// Motor B output (OUT3/OUT4) = RIGHT side motors
#define ENB 6
#define IN3 10
#define IN4 11

/* ========= MOTOR DIRECTION =========
 * Motors on the two sides face opposite ways, so one side normally has
 * to be flipped, otherwise UP spins the car on the spot (skid steer).
 *   UP spins the car      -> flip one side (default: right side flipped)
 *   UP drives backward    -> swap: LEFT_REVERSED 1, RIGHT_REVERSED 0
 *   One side still wrong  -> flip just that side
 */
#define LEFT_REVERSED   0
#define RIGHT_REVERSED  1

/* ========= SENSORS ========= */
#define VOLT_PIN     A0     // voltage sensor on the 4S pack
#define CURRENT_PIN  A1     // current sensor in the motor supply line
#define STATUS_LED   13     // on-board LED

/* ========= SENSOR INDICATOR LEDS =========
 * Wiring for each LED:
 *   Arduino pin -> 220-330 ohm resistor -> LED long leg (+)
 *   LED short leg (-) -> GND
 */
#define VOLT_LED        4      // battery voltage indicator
#define CURR_LED        12     // motor current indicator
#define VLED_SOLID_V    14.0   // below this: solid, above: blinking
#define VLED_FULL_V     16.8   // full 4S pack: fastest blink
#define VLED_HYST_V     0.05   // stops flicker when sitting on the threshold
#define VLED_SLOW_MS    600    // on/off time just above 14.0 V
#define VLED_FAST_MS    80     // on/off time at 16.8 V

#define CLED_SOLID_A    0.30   // below this: solid, above: blinking
#define CLED_STEP_A     0.20   // blink gets one step faster per 200 mA
#define CLED_HYST_A     0.05   // stops jumping between two steps
#define CLED_HOLD_MS    500    // hold a peak this long so short spikes show

// LED on/off time (ms) per 200 mA step. Multiples of TICK_MS.
// First entry = 0.30-0.50 A, last entry = 2.90 A and above.
const uint16_t CLED_BLINK_MS[] = {
  600, 520, 440, 380, 320, 280, 240, 200, 180, 160, 140, 120, 100, 80
};
#define CLED_STEPS (sizeof(CLED_BLINK_MS) / sizeof(CLED_BLINK_MS[0]))

#define ADC_STEPS    1023.0 // 10-bit ADC, same convention as the module spec

/* ---- Voltage sensor: 25V Voltage Detection Sensor Module (robu.in) ----
 * Resistor divider, input reduced by a factor of 5. Max input 25 V.
 * Pins:  S -> A0,  - -> GND  (DC input: red terminal + to pack +, - to pack -)
 * Resolution at A0 : 5 V / 1023 = 0.00489 V per step
 * Resolution at pack: 0.00489 V x 5  = 0.02445 V per step
 * 4S pack: 12.0 V = 491 steps | 14.8 V = 605 | 16.8 V = 687 (A0 = 3.36 V)
 * This reading depends on the real 5V rail, so measure the Uno 5V pin
 * with a multimeter and enter it in ADC_REF_V for exact voltages.
 */
#define ADC_REF_V    5.00   // Uno 5V rail (fed from 5.00 V buck converter)
#define VDIV_RATIO   5.00   // module divides by 5 (nominal)
// Resistor tolerance makes the real ratio differ per module.
// Calibrated: multimeter 15.66 V / displayed 16.58 V = 0.945
// To re-trim: VOLT_CAL_new = VOLT_CAL_old x multimeter / displayed
#define VOLT_CAL     0.945
#define VOLTS_PER_STEP  (ADC_REF_V / ADC_STEPS * VDIV_RATIO * VOLT_CAL)

/* ---- Current sensor: ACS712 20A Current Sensor Module (robu.in) ----
 * Supply 4.5-5.5 V (use Uno 5V), range +/-20 A, sensitivity 100 mV/A.
 * Output is ratiometric: zero point = Vcc/2 and sensitivity scales with Vcc,
 * exactly like the ADC does, so Vcc cancels out:
 *   amps = (ADC - zero) x (5 / 1023) / 0.100 = (ADC - zero) x 0.04888 A
 * 1 ADC step = 48.9 mA | 1.04 A limit = 21 steps | 2.42 A trip = 50 steps
 * Averaging 36 readings per tick smooths out the 1-step noise.
 */
#define ACS_V_PER_A     0.100  // 20A module: 100 mV/A at 5 V supply
#define ACS_SUPPLY_V    5.0    // supply at which 100 mV/A is specified
#define AMPS_PER_STEP   (ACS_SUPPLY_V / ADC_STEPS / ACS_V_PER_A)
#define ACS_ZERO_TOL    40     // warn if zero is >40 steps (~2 A) from mid-scale

/* ========= DRIVE TUNING ========= */
#define MOTOR_SPEED       196   // cruise PWM at nominal pack voltage (0-255)
#define TICK_MS           20    // control loop period (ms)
#define RAMP_UP_STEP      3     // PWM added per tick   (0 -> 196 in ~1.3 s)
#define RAMP_DOWN_STEP    10    // PWM removed per tick when the allowed speed drops
#define REVERSE_PAUSE_MS  300   // rest at zero before changing direction
#define SPIN_SPEED_PCT    80    // LEFT/RIGHT alone: spin speed, % of cruise
#define ARC_INNER_PCT     40    // UP/DOWN + LEFT/RIGHT: inner side speed, %

/* ========= CURRENT PROTECTION =========
 * The electronics have reset when the motors drew more than about 1 A, so the
 * governor holds the current close to that. The governor reacts in tens of milliseconds: it
 * can't stop a shorter spike, only a solid 5 V supply can (see WIRING.txt).
 * The sensor reads battery current for BOTH sides together.
 */
#define CURRENT_LIMIT_A   1.04  // governor cuts speed above this
#define CURRENT_SOFT_A    0.86  // above this the car stops accelerating
#define LIMIT_CUT_MIN     3     // PWM removed per tick when over the limit...
#define LIMIT_CUT_GAIN    80    // ...plus this much per amp over the limit
#define CURRENT_TRIP_A    2.42  // cut-off (jammed wheel / short)
#define TRIP_TIME_MS      40    // must stay above trip level this long
#define STALL_PWM_PCT     35    // held at the limit below 35% of asked speed...
#define STALL_TIME_MS     3000  // ...for this long = stall -> cut-off
#define COOLDOWN_MS       2000  // rest time after any cut-off

/* ========= BATTERY (4S 18650) ========= */
#define BATT_NOMINAL_V     14.8 // MOTOR_SPEED is tuned for this voltage
#define L298_DROP_V        2.0  // voltage lost inside the L298N
#define BATT_LOW_V         13.2 // 3.30 V/cell -> reduced speed
#define BATT_LOW_CLEAR_V   13.5 // hysteresis to leave LOW state
#define LOW_BATT_SPEED_PCT 60   // speed allowed on a low pack
#define BATT_CUTOFF_V      12.4 // 3.10 V/cell -> motors off until reset
#define BATT_CUTOFF_MS     3000 // must stay below cut-off this long
#define BATT_ABSENT_V      6.0  // below this = no pack connected (USB only)

/* ========= FILTERS / TIMING ========= */
#define VOLT_FILTER   0.05      // slow filter: ignores sag spikes
#define CURR_FILTER   0.50      // fast filter for the current governor
#define BT_CONFIRM_MS 1200      // STATE HIGH this long = connected
                                // (ignores the 500 ms blink while advertising)
#define BT_LOST_MS    60        // STATE LOW this long = disconnected
#define REPORT_MS     500       // Serial Monitor update rate

/* ========= DABBLE GAMEPAD BITS ========= */
#define PAD_UP     0x01     // in padArrows
#define PAD_DOWN   0x02
#define PAD_LEFT   0x04
#define PAD_RIGHT  0x08
#define PAD_CROSS  0x10     // in padButtons

/* ========= STATE ========= */
enum BattState : uint8_t { BATT_OK, BATT_LOW, BATT_CRITICAL, BATT_ABSENT };
enum FaultCode : uint8_t { FAULT_NONE, FAULT_OVERCURRENT, FAULT_STALL };

float vBat        = 0;     // filtered pack voltage
float iMotor      = 0;     // filtered motor current
float iFast       = 0;     // unfiltered motor current (for hard trip)
float currentZero = 512;   // ADC reading at 0 A (calibrated at boot)

int    rampSpeed  = 0;     // signed PWM: + forward, - backward
int8_t lastDir    = 0;     // last direction that moved
bool   spinMode   = false; // true: rampSpeed is a spin (+ right, - left)
int8_t steer      = 0;     // arc while driving: -1 left, +1 right
unsigned long stoppedAt = 0;

SoftwareSerial bt(BT_RX, BT_TX);

uint8_t padButtons = 0;    // START, SELECT, TRIANGLE, CIRCLE, CROSS, SQUARE
uint8_t padArrows  = 0;    // UP, DOWN, LEFT, RIGHT (0 = released)
uint8_t padRepeats = 0;    // 3 = this app repeats messages while held
unsigned long padAt = 0;   // when the last button message arrived
unsigned int badFrames = 0;

bool btConnected  = false;
bool armed        = false; // false = wait for D-pad release

uint8_t battState = BATT_OK;
bool battLatched  = false;
bool battBelow    = false;
unsigned long battBelowSince = 0;

uint8_t fault     = FAULT_NONE;
bool faultActive  = false;
unsigned long faultAt = 0;

bool tripTiming   = false;
bool stallTiming  = false;
unsigned long tripSince  = 0;
unsigned long stallSince = 0;

unsigned long lastTick   = 0;
unsigned long lastReport = 0;

/* ================= SETUP ================= */
void setup() {
  MCUSR = 0;                    // a watchdog restart leaves the watchdog on
  wdt_disable();

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  stopMotors();                 // before anything slow

  Serial.begin(9600);
  pinMode(BT_STATE, INPUT);
  pinMode(STATUS_LED, OUTPUT);
  pinMode(VOLT_LED, OUTPUT);
  pinMode(CURR_LED, OUTPUT);

  ledSelfTest();                // shows which LED is on which pin

  calibrateCurrentSensor();     // motors must be OFF during this
  vBat = readBatteryV();        // seed the voltage filter

  bt.begin(9600);
  const uint8_t hello[] = {0xFF, 0x00, 0x01, 0x00, 0x00};   // Dabble "are you there?"
  sendToApp(hello, sizeof(hello));

  Serial.println(F("RC car ready"));
  Serial.print(F("Current zero = "));
  Serial.print(currentZero, 1);
  Serial.println(F(" steps (ideal 511.5)"));
  Serial.print(F("Battery = "));
  Serial.print(vBat, 2);
  Serial.println(F(" V"));

  wdt_enable(WDTO_500MS);
}

/* ================= LOOP ================= */
void loop() {
  wdt_reset();
  readGamepad();                // keep Bluetooth data flowing every pass

  unsigned long now = millis();

  if (now - lastTick >= TICK_MS) {
    lastTick = now;
    controlTick(now);
    updateStatusLed(now);
    updateSensorLeds(now);
  }

  if (now - lastReport >= REPORT_MS) {
    lastReport = now;
    printTelemetry();
  }
}

/* ================= CONTROL (every 20 ms) ================= */
void controlTick(unsigned long now) {
  /* ---- 1. Sensors ---- */
  vBat   += VOLT_FILTER * (readBatteryV() - vBat);
  iFast   = readCurrentA();
  iMotor += CURR_FILTER * (iFast - iMotor);

  updateBluetooth(now);
  updateBattery(now);

  if (faultActive && now - faultAt >= COOLDOWN_MS) {
    faultActive = false;
    Serial.println(F("Cool-down done - release D-pad to drive"));
  }

  /* ---- 2. Driver input ---- */
  int8_t wantDir  = 0;          // +1 forward, -1 backward
  int8_t wantTurn = 0;          // +1 right,   -1 left
  bool stopBtn = false;
  if (btConnected) {
    if (padArrows & PAD_UP)          wantDir  = 1;
    else if (padArrows & PAD_DOWN)   wantDir  = -1;
    if (padArrows & PAD_RIGHT)       wantTurn = 1;
    else if (padArrows & PAD_LEFT)   wantTurn = -1;
    stopBtn = padButtons & PAD_CROSS;
  }

  /* ---- 3. Conditions that stop the car immediately ---- */
  bool ready = btConnected && !faultActive &&
               battState != BATT_CRITICAL && battState != BATT_ABSENT;

  if (!ready) {
    hardStop(now);
    armed = false;              // must release D-pad once things are OK again
    return;
  }

  if (!armed) {                 // ignore a button that was held during a stop
    if (wantDir == 0 && wantTurn == 0) armed = true;
    else { wantDir = 0; wantTurn = 0; }
  }

  // CROSS pressed, or D-pad released: motors off now, no ramp-down
  if (stopBtn || (wantDir == 0 && wantTurn == 0)) {
    hardStop(now);
    return;
  }

  /* ---- 4. Current governor ---- */
  bool accelOK = true;
  if (iMotor > CURRENT_LIMIT_A) {
    // Over the limit: back off in proportion to the overshoot
    int cut = LIMIT_CUT_MIN + (int)((iMotor - CURRENT_LIMIT_A) * LIMIT_CUT_GAIN);
    shrinkRamp(cut, now);
    accelOK = false;
  } else if (iMotor > CURRENT_SOFT_A) {
    // Close to the limit: hold speed, don't push harder
    accelOK = false;
  }

  /* ---- 5. Choose manoeuvre ---- */
  // UP/DOWN (+ LEFT/RIGHT = gentle arc) take priority;
  // LEFT/RIGHT alone = skid-steer spin on the spot
  int  target;
  bool wantSpin;
  if (wantDir != 0) {
    wantSpin = false;
    target   = wantDir * maxDrivePwm();
    steer    = wantTurn;
  } else {
    wantSpin = true;
    target   = wantTurn * (int)((long)maxDrivePwm() * SPIN_SPEED_PCT / 100);
    steer    = 0;
  }

  // Switching between driving and spinning: stop, rest, then change mode
  if (wantSpin != spinMode) {
    if (rampSpeed == 0 && now - stoppedAt >= REVERSE_PAUSE_MS) {
      spinMode = wantSpin;
      lastDir  = 0;
    } else {
      target = 0;
    }
  }

  // The old direction's button is no longer held: cut power, then rest
  if ((rampSpeed > 0 && target <= 0) || (rampSpeed < 0 && target >= 0)) hardStop(now);

  /* ---- 6. Speed ramp ---- */
  updateRamp(target, accelOK, now);

  /* ---- 7. Protection ---- */
  // Hard trip: very high current (jammed wheel, short)
  if (iFast > CURRENT_TRIP_A) {
    if (!tripTiming) { tripTiming = true; tripSince = now; }
    else if (now - tripSince >= TRIP_TIME_MS) { triggerFault(FAULT_OVERCURRENT, now); return; }
  } else {
    tripTiming = false;
  }

  // Stall: governor holding speed far below what the driver asks for
  bool stalled = (target != 0) && (iMotor >= CURRENT_SOFT_A) &&
                 ((long)abs(rampSpeed) * 100 < (long)abs(target) * STALL_PWM_PCT);
  if (stalled) {
    if (!stallTiming) { stallTiming = true; stallSince = now; }
    else if (now - stallSince >= STALL_TIME_MS) { triggerFault(FAULT_STALL, now); return; }
  } else {
    stallTiming = false;
  }

  /* ---- 8. Drive the motors ---- */
  if (spinMode) {
    if (rampSpeed > 0)      spinRight(rampSpeed);
    else if (rampSpeed < 0) spinLeft(-rampSpeed);
    else                    stopMotors();
  } else {
    int left  = rampSpeed;
    int right = rampSpeed;
    if (steer < 0) left  = (int)((long)left  * ARC_INNER_PCT / 100);   // arc left
    if (steer > 0) right = (int)((long)right * ARC_INNER_PCT / 100);   // arc right
    driveMotors(left, right);
  }
}

/* ================= SPEED RAMP ================= */
void updateRamp(int target, bool accelOK, unsigned long now) {
  int prev = rampSpeed;

  // Rest briefly at zero before reversing (protects gearbox and L298N)
  if (rampSpeed == 0 && target != 0) {
    int8_t dir = (target > 0) ? 1 : -1;
    if (lastDir != 0 && dir != lastDir && now - stoppedAt < REVERSE_PAUSE_MS) return;
  }

  if (target > rampSpeed) {
    bool slowing = (rampSpeed < 0);               // easing off while reversing
    if (!slowing && !accelOK) return;             // current limit: hold speed
    int next = rampSpeed + (slowing ? RAMP_DOWN_STEP : RAMP_UP_STEP);
    if (slowing && next > 0) next = 0;            // always stop at zero first
    rampSpeed = min(next, target);
  } else if (target < rampSpeed) {
    bool slowing = (rampSpeed > 0);               // easing off while going forward
    if (!slowing && !accelOK) return;
    int next = rampSpeed - (slowing ? RAMP_DOWN_STEP : RAMP_UP_STEP);
    if (slowing && next < 0) next = 0;
    rampSpeed = max(next, target);
  }

  if (rampSpeed != 0)  lastDir = (rampSpeed > 0) ? 1 : -1;
  else if (prev != 0)  stoppedAt = now;
}

// Reduce speed toward zero without crossing it
void shrinkRamp(int amount, unsigned long now) {
  if (rampSpeed > 0)      rampSpeed = max(0, rampSpeed - amount);
  else if (rampSpeed < 0) rampSpeed = min(0, rampSpeed + amount);
  else return;
  if (rampSpeed == 0) stoppedAt = now;
}

// Cruise PWM corrected for pack voltage, reduced on a low pack
int maxDrivePwm() {
  float headroom = vBat - L298_DROP_V;
  if (headroom < 1.0) return 0;

  float pwm = MOTOR_SPEED * (BATT_NOMINAL_V - L298_DROP_V) / headroom;
  if (battState == BATT_LOW) pwm = pwm * LOW_BATT_SPEED_PCT / 100.0;
  if (pwm > 255) pwm = 255;
  return (int)(pwm + 0.5);
}

void hardStop(unsigned long now) {
  if (rampSpeed != 0) stoppedAt = now;
  rampSpeed   = 0;
  tripTiming  = false;
  stallTiming = false;
  stopMotors();
}

void triggerFault(uint8_t code, unsigned long now) {
  fault       = code;
  faultActive = true;
  faultAt     = now;
  armed       = false;
  hardStop(now);

  Serial.print(F("FAULT: "));
  printFault();
  Serial.print(F(" at "));
  Serial.print(iFast, 2);
  Serial.println(F(" A - motors resting"));
}

/* ================= BLUETOOTH GAMEPAD =================
 * Dabble message: FF, module, function, number of arguments,
 *                 then length + data for each argument, then 00
 * GamePad is module 1, function 1 = digital mode, one 2-byte argument.
 * Anything unexpected counts as "all buttons released".
 */
enum RxState : uint8_t { RX_START, RX_MODULE, RX_FUNCTION, RX_ARGS, RX_LENGTH, RX_DATA, RX_END };
uint8_t rxState = RX_START;

void releasePad() {
  padButtons = 0;
  padArrows  = 0;
}

void badFrame() {
  releasePad();                 // it may have been the "released" message
  rxState = RX_START;
  badFrames++;
}

void sendToApp(const uint8_t *data, uint8_t len) {
  for (uint8_t i = 0; i < len; i++) {
    bt.write(data[i]);
    delay(2);                   // same pacing as the Dabble library
  }
}

void readGamepad() {
  static unsigned long lastByteAt = 0;

  if (bt.overflow()) badFrame();

  while (bt.available()) {
    uint8_t b = bt.read();
    lastByteAt = millis();
    receiveByte(b);
  }

  unsigned long now = millis();
  if (rxState != RX_START && now - lastByteAt > FRAME_GAP_MS) badFrame();

  // No news for too long while an arrow is held
  unsigned long limit = (padRepeats >= 3) ? PAD_REPEAT_TIMEOUT_MS : PAD_HOLD_MAX_MS;
  if (padArrows && now - padAt > limit) {
    releasePad();
    Serial.println(F("No button update - stopped, press again"));
  }
}

void receiveByte(uint8_t b) {
  static uint8_t module, function, argsLeft, argCount, dataLeft, stored;
  static uint8_t data[2];       // only the first two data bytes matter

  switch (rxState) {
    case RX_START:
      if (b == 0xFF)   rxState = RX_MODULE;
      else if (b != 0) badFrame();          // stray 00 is harmless padding
      return;

    case RX_MODULE:
      if (b > 17) break;
      module  = b;
      rxState = RX_FUNCTION;
      return;

    case RX_FUNCTION:
      function = b;
      rxState  = RX_ARGS;
      return;

    case RX_ARGS:
      argCount = argsLeft = b;
      stored   = 0;
      rxState  = b ? RX_LENGTH : RX_END;
      return;

    case RX_LENGTH:
      dataLeft = b;
      rxState  = b ? RX_DATA : RX_END;
      return;

    case RX_DATA:
      if (stored < 2) data[stored] = b;
      if (stored < 255) stored++;
      if (--dataLeft == 0) rxState = --argsLeft ? RX_LENGTH : RX_END;
      return;

    case RX_END:
      if (b != 0) break;
      rxState = RX_START;
      if (module == 0 && function == 3)     replyBoardId();
      else if (module == 1)                 gamepadFrame(function, argCount, stored, data);
      return;
  }

  badFrame();
  if (b == 0xFF) rxState = RX_MODULE;       // already the next message
}

void gamepadFrame(uint8_t function, uint8_t argCount, uint8_t len, const uint8_t *data) {
  if (function != 1) {          // joystick / tilt mode is not used for driving
    releasePad();
    return;
  }
  if (argCount != 1 || len != 2 || (data[0] & 0xC0) || (data[1] & 0xF0)) {
    badFrame();
    return;
  }

  unsigned long now = millis();
  if (data[1] && data[1] == padArrows && data[0] == padButtons &&
      now - padAt <= PAD_REPEAT_GAP_MS) {
    if (padRepeats < 3) padRepeats++;
  }
  padButtons = data[0];
  padArrows  = data[1];
  padAt      = now;
}

// The app asks which board this is. Receiving is deaf while sending, so a
// "released" message could be missed: stop the car first.
void replyBoardId() {
  const uint8_t reply[] = {0xFF, 0x00, 0x03, 0x01, 0x04, 0x03, 0x01, 0x05, 0x02, 0x00};  // Uno
  releasePad();
  hardStop(millis());
  sendToApp(reply, sizeof(reply));
}

/* ================= BLUETOOTH LINK ================= */
void updateBluetooth(unsigned long now) {
#if USE_BT_STATE
  static bool lastLevel = false;
  static unsigned long levelSince = 0;

  bool level = (digitalRead(BT_STATE) == HIGH);
  if (level != lastLevel) {
    lastLevel  = level;
    levelSince = now;
  }

  bool was = btConnected;
  if (level  && now - levelSince >= BT_CONFIRM_MS) btConnected = true;
  if (!level && now - levelSince >= BT_LOST_MS)    btConnected = false;

  if (btConnected != was) {
    releasePad();               // never carry a button over to a new connection
    padRepeats = 0;
    if (btConnected) Serial.println(F("Bluetooth connected"));
    else             Serial.println(F("Bluetooth LOST - motors stopped"));
  }
#else
  (void)now;
  btConnected = true;
#endif
}

/* ================= BATTERY ================= */
void updateBattery(unsigned long now) {
  uint8_t old = battState;

  if (vBat < BATT_ABSENT_V) {
    battState = BATT_ABSENT;
    battBelow = false;
  } else if (battLatched) {
    battState = BATT_CRITICAL;
  } else {
    if (vBat < BATT_CUTOFF_V) {
      if (!battBelow) { battBelow = true; battBelowSince = now; }
      else if (now - battBelowSince >= BATT_CUTOFF_MS) battLatched = true;
    } else {
      battBelow = false;
    }

    if (battLatched)
      battState = BATT_CRITICAL;
    else if (vBat < BATT_LOW_V || (old == BATT_LOW && vBat < BATT_LOW_CLEAR_V))
      battState = BATT_LOW;
    else
      battState = BATT_OK;
  }

  if (battState != old) {
    Serial.print(F("Battery "));
    printBatt();
    Serial.print(F(" ("));
    Serial.print(vBat, 2);
    Serial.print(F(" V)"));
    if (battState == BATT_LOW)      Serial.print(F(" - speed limited"));
    if (battState == BATT_CRITICAL) Serial.print(F(" - motors off, recharge"));
    Serial.println();
  }
}

/* ================= SENSOR READING ================= */
float readBatteryV() {
  analogRead(VOLT_PIN);                         // settle ADC after channel switch
  long sum = 0;
  for (uint8_t i = 0; i < 32; i++) sum += analogRead(VOLT_PIN);   // ~3.6 ms, evens out supply ripple
  return (sum / 32.0) * VOLTS_PER_STEP;         // 0.02445 V x VOLT_CAL per step
}

float readCurrentA() {
  analogRead(CURRENT_PIN);                      // settle ADC after channel switch
  long sum = 0;
  for (uint8_t i = 0; i < 36; i++) sum += analogRead(CURRENT_PIN);  // ~4 ms = ~4 PWM cycles
  return fabs((sum / 36.0 - currentZero) * AMPS_PER_STEP);           // 0.04888 A per step
}

void calibrateCurrentSensor() {
  delay(200);                                   // let the supply settle
  long sum = 0;
  for (int i = 0; i < 500; i++) {
    sum += analogRead(CURRENT_PIN);
    delayMicroseconds(200);
  }
  currentZero = sum / 500.0;

  // ACS712 zero should sit at Vcc/2 = 511.5 steps
  if (fabs(currentZero - ADC_STEPS / 2.0) > ACS_ZERO_TOL) {
    Serial.println(F("WARNING: current sensor zero is off-centre - check ACS712 wiring"));
    Serial.println(F("         (VCC to 5V, GND to GND, OUT to A1, motors off at power-up)"));
  }
}

/* ================= STATUS ================= */
void updateStatusLed(unsigned long now) {
  bool on;
  if (faultActive || battState != BATT_OK) on = (now / 100) % 2;  // fast blink
  else if (!btConnected)                   on = (now / 500) % 2;  // slow blink
  else                                     on = true;             // solid
  digitalWrite(STATUS_LED, on ? HIGH : LOW);
}

// Power-up check: each LED lights alone for 0.6 s, in this order
void ledSelfTest() {
  Serial.println(F("LED test: D4 voltage LED"));
  digitalWrite(VOLT_LED, HIGH);
  delay(600);
  digitalWrite(VOLT_LED, LOW);

  Serial.println(F("LED test: D12 current LED"));
  digitalWrite(CURR_LED, HIGH);
  delay(600);
  digitalWrite(CURR_LED, LOW);

  Serial.println(F("LED test: D13 status LED"));
  digitalWrite(STATUS_LED, HIGH);
  delay(600);
  digitalWrite(STATUS_LED, LOW);
}

// Toggle an LED state every halfPeriod ms
void blinkLed(bool &on, unsigned long &toggledAt, unsigned long halfPeriod, unsigned long now) {
  if (now - toggledAt >= halfPeriod) {
    on = !on;
    toggledAt = now;
  }
}

// 0 = solid (below 0.30 A), 1 = 0.30-0.50 A, 2 = 0.50-0.70 A ... CLED_STEPS
uint8_t currentLevel(float amps) {
  if (amps < CLED_SOLID_A) return 0;
  float steps = (amps - CLED_SOLID_A) / CLED_STEP_A;
  if (steps >= CLED_STEPS - 1) return CLED_STEPS;
  return 1 + (uint8_t)steps;
}

// Voltage LED: solid below 14.0 V, then blinks faster with more voltage
// Current LED: solid below 0.30 A, then blinks faster every 200 mA up to 3 A
void updateSensorLeds(unsigned long now) {
  /* ---- Voltage ---- */
  static bool vOn = false, vBlink = false;
  static unsigned long vToggledAt = 0;
  vBlink = (vBat >= (vBlink ? VLED_SOLID_V - VLED_HYST_V : VLED_SOLID_V));

  if (battState == BATT_ABSENT) {
    vOn = false;                                   // no pack: off
  } else if (!vBlink) {
    vOn = true;                                    // below 14.0 V: solid
  } else {
    float frac = (vBat - VLED_SOLID_V) / (VLED_FULL_V - VLED_SOLID_V);
    frac = constrain(frac, 0.0, 1.0);
    blinkLed(vOn, vToggledAt, VLED_SLOW_MS - (unsigned long)(frac * (VLED_SLOW_MS - VLED_FAST_MS)), now);
  }
  digitalWrite(VOLT_LED, vOn ? HIGH : LOW);

  /* ---- Current ---- */
  // Peak hold so a short spike stays visible for CLED_HOLD_MS
  static float shownI = 0;
  static unsigned long peakAt = 0;
  if (iMotor >= shownI)                   { shownI = iMotor; peakAt = now; }
  else if (now - peakAt >= CLED_HOLD_MS)  shownI = iMotor;

  static uint8_t cLevel = 0;
  uint8_t level = currentLevel(shownI);
  if (level < cLevel) level = currentLevel(shownI + CLED_HYST_A);
  cLevel = level;

  static bool cOn = false;
  static unsigned long cToggledAt = 0;
  if (cLevel == 0) cOn = true;                     // below 0.30 A: solid
  else             blinkLed(cOn, cToggledAt, CLED_BLINK_MS[cLevel - 1], now);
  digitalWrite(CURR_LED, cOn ? HIGH : LOW);
}

void printTelemetry() {
  Serial.print(F("V="));
  Serial.print(vBat, 2);
  Serial.print(F(" I="));
  Serial.print(iMotor, 2);
  Serial.print(F(" PWM="));
  Serial.print(rampSpeed);
  Serial.print(F(" BT="));
  Serial.print(btConnected ? 1 : 0);
  Serial.print(F(" BATT="));
  printBatt();
  Serial.print(F(" BAD="));
  Serial.print(badFrames);
  Serial.print(' ');
  if (faultActive)       printFault();
  else if (!btConnected) Serial.print(F("WAIT-BT"));
  else if (!armed)       Serial.print(F("RELEASE-DPAD"));
  else                   Serial.print(F("READY"));
  Serial.println();
}

void printBatt() {
  switch (battState) {
    case BATT_OK:       Serial.print(F("OK"));    break;
    case BATT_LOW:      Serial.print(F("LOW"));   break;
    case BATT_CRITICAL: Serial.print(F("EMPTY")); break;
    default:            Serial.print(F("NONE"));  break;
  }
}

void printFault() {
  switch (fault) {
    case FAULT_OVERCURRENT: Serial.print(F("OVERCURRENT")); break;
    case FAULT_STALL:       Serial.print(F("STALL"));       break;
    default:                Serial.print(F("NONE"));        break;
  }
}

/* ================= MOTOR FUNCTIONS ================= */

void moveForward(int speed) {
  driveMotors(speed, speed);
}

void moveBackward(int speed) {
  driveMotors(-speed, -speed);
}

void spinLeft(int speed) {          // left side back, right side forward
  driveMotors(-speed, speed);
}

void spinRight(int speed) {         // left side forward, right side back
  driveMotors(speed, -speed);
}

void stopMotors() {
  driveMotors(0, 0);
}

// left / right: + = forward, - = backward, 0 = coast
void driveMotors(int left, int right) {
  driveSide(ENA, IN1, IN2, left,  LEFT_REVERSED);     // left  (OUT1/OUT2)
  driveSide(ENB, IN3, IN4, right, RIGHT_REVERSED);    // right (OUT3/OUT4)
}

// One side of the car: + = forward, - = backward, 0 = coast
void driveSide(uint8_t en, uint8_t inA, uint8_t inB, int speed, bool reversed) {
  if (reversed) speed = -speed;

  if (speed > 0) {
    digitalWrite(inA, HIGH);
    digitalWrite(inB, LOW);
  } else if (speed < 0) {
    digitalWrite(inA, LOW);
    digitalWrite(inB, HIGH);
  } else {
    digitalWrite(inA, LOW);
    digitalWrite(inB, LOW);
  }
  analogWrite(en, speed < 0 ? -speed : speed);
}
