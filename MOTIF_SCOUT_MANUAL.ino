// ============================================================================
//  MOTIF SCOUT  -  MANUAL MODE  (drive the car from your phone)
//
//  Board : ESP32     Driver : L298N (EN = speed, IN1/IN2 = direction)
//  Sensors: 1 x ultrasonic (HC-SR04) on a servo.  Line sensors are NOT used here.
//
//  WHAT THIS SKETCH DOES (the whole idea in 6 lines):
//     1. The car makes its OWN Wi-Fi.  You join it with your phone and open a page.
//     2. The page has a joystick (or phone tilt).  It sends  "x, y"  about 10 times a second.
//     3. The car turns "x, y" into a speed for the LEFT wheels and one for the RIGHT wheels.
//     4. If the car does not hear from the phone for LEASE_MS (0.4 s) it STOPS BY ITSELF.
//     5. The sonar looks where you tell it to, and the page shows what the car sees.
//     6. Collision Assist (optional) slows the car and stops it before it hits something ahead.
//
//  SAFETY (read once):
//     * The car is READY as soon as it powers up (REQUIRE_ARM 0): touch the stick and it drives.
//     * Joystick released  -> the car stops (and brakes).
//     * Phone / Wi-Fi lost -> the car stops after LEASE_MS.  When the phone is back, the stick must pass the
//       middle once before the car moves again (so it never jumps).  The page's STOP button does the same on demand.
//     * With REQUIRE_ARM 1 you must press START (or flip the GPIO21 switch) first, and the switch stops the car at once.
//     * No motor power is ever set between 1 % and MIN_MOVE: below that the wheels only buzz.
//     * A small "guard dog" task cuts the motors if the main loop freezes (see SECTION 4.9).
//
//  HOW TO CHANGE THINGS: edit SECTION 1 only.  Every number can also be changed WITHOUT
//  uploading: Serial Monitor (115200) -> type  name value  (example:  speed 60),
//  or use the settings on the phone page.  Type  help  in the Serial Monitor.
// ============================================================================

#include <Arduino.h>
#include <Preferences.h>
#include <esp_system.h>      // esp_reset_reason(): tells us WHY the board last restarted
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>   // a lock, so the web task and loop() never touch the car state at the same moment

// ============================================================================
//  SECTION 1 - SETTINGS YOU MAY CHANGE
//  Speeds are PERCENT of full motor power (0..100). Distances are in cm.
//  Right of every line: what it does, and the safe range  [min .. max].
// ============================================================================

// ---- A. Speed ------------------------------------------------------------------
int SPEED_MAX    = 75;   // أقصى سرعة لما العصا تتحرك لآخرها (%). أعلى = أسرع وأصعب في التحكم. [35 .. 100]
int FAST_MAX     = 100;  // أقصى سرعة لما تشغّل FAST (%). [60 .. 100]
int RAMP_UP      = 200;  // نعومة البدء: العصا بتزيد بالسرعة دي (% في الثانية). أقل = أنعم وأقل انزلاق. [80 .. 1000]
int RAMP_DOWN    = 600;  // سرعة الهدوء لما تخفّف العصا (من غير ما ترجّعها لنص). أعلى = أسرع. [200 .. 2000]
int RAMP_STOP    = 1500; // سرعة الوقوف لما تسيب العصا خالص. أعلى = وقوف أقصر لكن أعنف. [400 .. 4000]
int FAST_RAMP    = 450;  // نفس RAMP_UP لكن في وضع FAST. [150 .. 1500]

// ---- B. Steering ---------------------------------------------------------------
int TURN_GAIN    = 55;   // قوة اللفّ وأنت ماشي (%). أعلى = لفّة أحدّ. [20 .. 100]
int PIVOT_GAIN   = 70;   // قوة اللفّ حوالين نفسها لما العصا يمين/شمال بس (%). [30 .. 100]
int DEADZONE     = 10;   // المنطقة الميتة في نص العصا (%) عشان رعشة الإصبع ما تحرّكش العربية. [3 .. 30]

// ---- C. Collision Assist (needs the sonar looking AHEAD) -------------------------
int ASSIST_SLOW_CM = 60; // أقرب من كده بيبدأ يهدّي. [30 .. 150]
int ASSIST_STOP_CM = 30; // أقرب من كده بيرفض يمشي لقدّام (يرجع بس أو يلف). [10 .. 80]
int BLIND_SPEED    = 40; // لو السونار مش شايف حاجة (مفيش صدى) نمشي بسرعة دي بس (%). في أرض واسعة فاضية زوّدها (100 = ما تتأثرش). [32 .. 100]

// ---- D. The 90-degree turn button ----------------------------------------------
int TURN_SPEED   = 65;   // قوة اللفّة الدقيقة (%). لو غيّرتها اعمل اختبار اللفّة من جديد. [45 .. 90]
int TURN_DPS     = 90;   // درجات/ثانية الفعلية عند TURN_SPEED. بتتضبط من زرار "اختبار لفّة 90" (شوف الدليل). [30 .. 400]

// ---- E. Fixing a car that drifts or turns the wrong way -----------------------
int TRIM_LEFT    = 100;  // العربية بتجرّ لليمين؟ قلّل ده (مثلاً 97). [70 .. 100]
int TRIM_RIGHT   = 100;  // العربية بتجرّ لليسار؟ قلّل ده. [70 .. 100]
int SWAP_SIDES   = 0;    // 1 = قلب الموتورات يمين/شمال. [0 أو 1]
int SERVO_FLIP   = 0;    // 1 = قلب اتجاه السيرفو (لو "يمين" على الشاشة بيبص شمال). [0 أو 1]

// ---- F. Safety and sonar sweep --------------------------------------------------
int LEASE_MS     = 400;  // لو ما جاش أمر من الموبايل المدة دي (ms) العربية تقف. أقل = أأمن لكن أحسّ بالتقطيع. [250 .. 1000]
int SWEEP_RANGE  = 60;   // وضع الرادار: السيرفو بيتحرك ± الزاوية دي. [20 .. 80]
int SWEEP_STEP   = 10;   // خطوة الرادار (درجة). أصغر = تفاصيل أكتر وأبطأ. [5 .. 30]

// ---- Things that depend on how the car is built (change only if needed) -------
const bool REVERSE_LEFT  = true;   // true = left motors wired so "forward" must be flipped (our car)
const bool REVERSE_RIGHT = true;   // same for the right side. If a side drives BACKWARDS flip it.
const bool GO_IS_SWITCH  = true;   // true : GPIO21 is an ON/OFF switch (our car); false: push button
const int  MIN_MOVE      = 30;     // the motors do not move under about 28 %: any speed is raised to this

// ---- Do you have to press START first? ---------------------------------------------
#define REQUIRE_ARM 0    // 0 = the car is READY as soon as it powers up: touch the stick and it drives (the ON/OFF switch is ignored).
                         // 1 = the old way: press START on the phone (or flip the switch) before the motors can move.
                         // Either way: stick released / phone lost = the car stops (see SAFETY above).

// ---- Four push buttons instead of the phone (only used in the Velxio simulator) ----
#define VELXIO_KEYS 0    // 0 = the real car (leave it 0).  1 = simulator: 4 buttons drive the car (hold = drive, release = stop)

// ---- Phone panel over Wi-Fi (SECTION 5) ---------------------------------------
#define WIFI_PANEL 1                        // 1 = the car makes its own Wi-Fi + a page for the phone; 0 = Serial only
#ifndef WEB_IN_TASK
#define WEB_IN_TASK 1                       // 1 = the web server runs in its OWN task (like the very first Manual): a slow phone can never freeze the driving loop.
#endif                                      // 0 = loop() serves the phone itself (only used by the host tests)
const int   WIFI_CHANNEL = 6;               // same channel as the first Manual (channel 1 is crowded in many homes)
const bool  WIFI_LOW_POWER = false;         // false = normal radio power (what worked before).  true = weaker radio (11 dBm): try it only if you see BROWNOUT resets
const char* WIFI_NAME = "MOTIF-MANUAL";     // the Wi-Fi name you will see on the phone
const char* WIFI_PASS = "change-me-1234";   // at least 8 characters. CHANGE IT for your own car.
const int   WIFI_SERVE_MS = 10;             // answer the phone at most every 10 ms

// ---- Timing and other fixed numbers (rarely needed) ----------------------------
const int  LOOP_MS        = 5;      // the car "thinks" every 5 ms
const int  SONAR_MS       = 60;     // one distance reading every 60 ms
const int  LINK_LOST_MS   = 3000;   // no phone for this long -> control switches OFF
const int  GUARD_MS       = 500;    // the guard dog: main loop frozen this long -> motors cut
const int  PRINT_MS       = 500;    // status line on Serial, 0 = off
const int  FAST_EXTRA_CM  = 10;     // FAST brakes later, so the assist distances grow by this
const float STICK_EXPO    = 1.3f;   // 1 = linear. A bit above 1 = gentler near the centre of the stick
const float SERVO_MS_PER_DEG = 2.2f;// how long the servo needs per degree (MG90S)
const int  SERVO_EXTRA_MS = 45;     // + this much extra to settle
const int  SERVO_LOOK_WAIT_MS = 60; // + this much before a reading (the sonar shakes with the servo)
const int  ECHO_TIMEOUT_US = 18000; // about 3 m: no echo before this = NO ECHO

// ============================================================================
//  SECTION 2 - PINS (same wiring as the rest of the project - do not change)
// ============================================================================
const uint8_t PIN_ENA = 25, PIN_IN1 = 26, PIN_IN2 = 27;   // LEFT  motors (front + rear together)
const uint8_t PIN_ENB = 13, PIN_IN3 = 32, PIN_IN4 = 33;   // RIGHT motors (front + rear together)
const uint8_t PIN_TRIG = 23, PIN_ECHO = 22;               // ultrasonic (ECHO through the 1k/2k divider)
const uint8_t PIN_SERVO = 18;                             // servo that carries the sonar
const uint8_t PIN_GO = 21;                                // ON/OFF switch to GND
const uint8_t PIN_LED_GREEN = 16, PIN_LED_RED = 17;
const uint8_t PIN_KEY_FWD = 14, PIN_KEY_BACK = 4, PIN_KEY_LEFT = 5, PIN_KEY_RIGHT = 2;   // only used when VELXIO_KEYS is 1
const uint8_t PIN_BUZZER = 19;                            // kept silent
const uint8_t BUZZER_OFF_LEVEL = HIGH;                    // our buzzer module is "active LOW"

// ============================================================================
//  SECTION 3 - TYPES AND VARIABLES
//  (Types are declared up here on purpose: the Arduino IDE needs them above the first function.)
// ============================================================================

// The situations the car can be in.
enum State {
  ST_OFF,     // control is OFF: the motors never move (the sonar and the page still work)
  ST_READY,   // control is ON, the stick is in the middle
  ST_DRIVE,   // control is ON and the car is being driven
  ST_TURN,    // doing the timed 90 / 180 degree turn
  ST_TEST     // doing the motor test
};

struct Knob     { const char* name; int* value; int lo, hi, def; };     // one setting (name, where it lives, range, factory value)
struct CarEvent { unsigned long id; const char* code; int arg; };      // one message from the car to the phone
struct TestStep { int l, r, ms; };                                      // one step of the motor test (-1/0/+1 per side)

// The lock: the web task (phone requests) and loop() share the car's variables, so only one of them works on them at a time.
SemaphoreHandle_t stateLock = NULL;
struct Lock {
  Lock()  { if (stateLock) xSemaphoreTakeRecursive(stateLock, portMAX_DELAY); }
  ~Lock() { if (stateLock) xSemaphoreGiveRecursive(stateLock); }
};

State state = REQUIRE_ARM ? ST_OFF : ST_READY;

// What the phone last asked for (the "lease"): x = steer, y = forward, both -100..100
int  cmdX = 0, cmdY = 0;
uint32_t cmdAt = 0;                 // when it arrived
uint32_t lastLinkAt = 0;            // when ANY request from the phone last arrived
bool linkSeen = false;              // has a phone ever talked to us?
bool linkDown = false;              // (REQUIRE_ARM 0) the phone was silent for LINK_LOST_MS: the next stick must start from the middle
bool cmdSeen = false;               // has any drive command arrived since power-up?
bool needZero = !REQUIRE_ARM;       // after switching ON (or power-up when REQUIRE_ARM is 0), wait until the stick is in the middle once

// Things the phone can switch (they start in a SAFE state at every power-up)
bool assistOn = true;               // Collision Assist
bool fastOn   = false;              // FAST
bool sweepOn  = false;              // radar sweep of the sonar
int  lookDeg  = 0;                  // where the sonar looks: 0 = ahead, + = right, - = left

float loopGapMax = 0;               // the slowest pass of loop() (ms): a health number
bool settingsDirty = false; uint32_t dirtySince = 0;

// ---- messages from the car to the phone (a small ring of the last 16) ---------
const int EV_MAX = 16;
CarEvent events[EV_MAX];
unsigned long evNext = 1;

// ============================================================================
//  SECTION 4 - THE CODE.  You do not need to change anything below this line.
// ============================================================================

void addEvent(const char* code, int arg) {
  CarEvent& e = events[evNext % EV_MAX];
  e.id = evNext; e.code = code; e.arg = arg;
  evNext++;
  Serial.print(F("[MSG] ")); Serial.print(code); Serial.print(F(" ")); Serial.println(arg);
}

void addEvent(const char* code) { addEvent(code, 0); }   // (two functions instead of a default argument: the Arduino IDE would copy the default twice)

float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

// ---- 4.1  Motors -------------------------------------------------------------
// PWM = how we set the speed. This small block hides a difference between the
// two ESP32 software versions (core 2.x and 3.x). Leave it alone.
bool pwmAttach(uint8_t pin, uint8_t ch, uint32_t hz, uint8_t bits) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)ch; return ledcAttach(pin, hz, bits);
#else
  ledcSetup(ch, hz, bits); ledcAttachPin(pin, ch); return true;
#endif
}
void pwmWrite(uint8_t pin, uint8_t ch, uint32_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)ch; ledcWrite(pin, duty);
#else
  (void)pin; ledcWrite(ch, duty);
#endif
}

const uint32_t MOTOR_HZ = 2000;       // good for the L298N
const uint8_t  MOTOR_BITS = 10;       // speed resolution 0..1023

// Drive one side. percent: +100 forward ... -100 backward, 0 = free-wheel stop.
void driveSide(uint8_t en, uint8_t ch, uint8_t in1, uint8_t in2, int percent, bool reversed) {
  if (reversed) percent = -percent;
  const bool forward = percent > 0;
  int a = abs(percent); if (a > 100) a = 100;
  if (a == 0) { digitalWrite(in1, LOW); digitalWrite(in2, LOW); pwmWrite(en, ch, 0); return; }
  digitalWrite(in1, forward ? HIGH : LOW);
  digitalWrite(in2, forward ? LOW : HIGH);
  pwmWrite(en, ch, (uint32_t)(a * ((1 << MOTOR_BITS) - 1) / 100));
}
// Short-circuit brake (L298N: both IN pins equal + EN on = "fast stop"): a much shorter
// rolling distance than just switching the power off.
void brakeSide(uint8_t en, uint8_t ch, uint8_t in1, uint8_t in2) {
  digitalWrite(in1, LOW); digitalWrite(in2, LOW); pwmWrite(en, ch, (1 << MOTOR_BITS) - 1);
}

// Two layers drive the motors:
//   * the STICK layer works in "stick units" -1..+1 and moves toward its target smoothly (ramp);
//   * the TIMED layer (turns, motor test) sets percents directly, with no ramp.
float curL = 0, curR = 0;             // where the stick layer is now (-1..+1)
float tgtL = 0, tgtR = 0;             // where it should go
bool  rawOn = false;                  // true while the timed layer is in charge
int   rawL = 0, rawR = 0;             // percents of the timed layer
bool  braking = false;                // true while the short-circuit brake is on
uint32_t brakeUntil = 0;
bool  wasMoving = false;
volatile bool motorsMoving = false;   // read by the guard dog task
volatile bool guardCut = false;       // set by the guard dog when it cut the power

// Stick unit (0..1) -> motor percent. Anything that moves starts at MIN_MOVE, so a tiny push
// on the stick already moves the car and no value in between ever buzzes the motors.
int unitToPercent(float u) {
  const float a = fabsf(u);
  if (a < 0.03f) return 0;
  const int top = fastOn ? FAST_MAX : SPEED_MAX;
  const float p = MIN_MOVE + (top - MIN_MOVE) * (a > 1.0f ? 1.0f : a);
  return (u < 0 ? -1 : 1) * (int)(p + 0.5f);
}
int fixSpeed(int v, int trim) {       // trim + "motors don't move under MIN_MOVE"
  float f = v * trim / 100.0f;
  if (f > 0 && f < MIN_MOVE) f = MIN_MOVE;
  if (f < 0 && f > -MIN_MOVE) f = -MIN_MOVE;
  if (f > 100) f = 100;
  if (f < -100) f = -100;
  return (int)(f + (f >= 0 ? 0.5f : -0.5f));
}
void applyMotors() {
  if (guardCut) return;               // the guard dog cut the power: stay off until loop() has dealt with it
  if (braking) {
    brakeSide(PIN_ENA, 2, PIN_IN1, PIN_IN2);
    brakeSide(PIN_ENB, 3, PIN_IN3, PIN_IN4);
    motorsMoving = false;
    return;
  }
  int l = rawOn ? rawL : unitToPercent(curL);
  int r = rawOn ? rawR : unitToPercent(curR);
  motorsMoving = (l != 0 || r != 0);
  if (l != 0) l = fixSpeed(l, TRIM_LEFT);
  if (r != 0) r = fixSpeed(r, TRIM_RIGHT);
  if (SWAP_SIDES) {                   // the "left" motors are really on the right pins (and the other way round)
    driveSide(PIN_ENB, 3, PIN_IN3, PIN_IN4, l, REVERSE_RIGHT);
    driveSide(PIN_ENA, 2, PIN_IN1, PIN_IN2, r, REVERSE_LEFT);
  } else {
    driveSide(PIN_ENA, 2, PIN_IN1, PIN_IN2, l, REVERSE_LEFT);
    driveSide(PIN_ENB, 3, PIN_IN3, PIN_IN4, r, REVERSE_RIGHT);
  }
}
// Stop NOW and brake for brakeMs. Used by every "stop" event.
void hardStop(uint32_t now, int brakeMs) {
  curL = curR = tgtL = tgtR = 0; rawOn = false; wasMoving = false;
  braking = true; brakeUntil = now + (uint32_t)brakeMs;
  applyMotors();
}
void driveTimed(int l, int r) { rawOn = true; rawL = l; rawR = r; braking = false; applyMotors(); }   // set both sides at once, no ramp

float slew(float cur, float target, float upStep, float downStep) {   // move toward target by one small step
  const bool growing = (cur * target >= 0) && (fabsf(target) > fabsf(cur));
  const float step = growing ? upStep : downStep;
  if (target > cur + step) return cur + step;
  if (target < cur - step) return cur - step;
  return target;
}
void motorsUpdate(uint32_t now) {     // every LOOP_MS: stick layer moves toward its target
  if (rawOn) { applyMotors(); return; }
  const bool wantStop = (tgtL == 0 && tgtR == 0);
  if (braking && (!wantStop || (int32_t)(now - brakeUntil) >= 0)) braking = false;   // a new command ends the brake
  const float dt = LOOP_MS / 1000.0f;
  const float up = (fastOn ? FAST_RAMP : RAMP_UP) / 100.0f * dt, down = (wantStop ? RAMP_STOP : RAMP_DOWN) / 100.0f * dt;   // stick released = stop quickly
  curL = slew(curL, tgtL, up, down);
  curR = slew(curR, tgtR, up, down);
  const bool moving = (unitToPercent(curL) != 0 || unitToPercent(curR) != 0);
  if (wasMoving && !moving && wantStop) { braking = true; brakeUntil = now + 120; }   // stick released: a short brake, then free
  wasMoving = moving;
  applyMotors();
}

// ---- 4.2  Servo + sonar -------------------------------------------------------
int servoAngle = 90;                  // where the servo is told to be (0 = right, 90 = ahead, 180 = left)
uint32_t servoReadyAt = 0;            // when the servo has arrived and stopped shaking
void servoGo(int angle, uint32_t now) {
  angle = (int)clampf((float)angle, 5.0f, 175.0f);
  const int travel = abs(angle - servoAngle);
  const float us = 544 + (2400 - 544) * ((SERVO_FLIP ? 180 - angle : angle) / 180.0f);
  pwmWrite(PIN_SERVO, 0, (uint32_t)(us / 20000.0f * 16383 + 0.5f));
  servoReadyAt = now + (uint32_t)(travel * SERVO_MS_PER_DEG) + SERVO_EXTRA_MS + (uint32_t)(travel > 0 ? SERVO_LOOK_WAIT_MS : 0);
  servoAngle = angle;
}
bool servoReady(uint32_t now) { return (int32_t)(now - servoReadyAt) >= 0; }

uint32_t pingCount = 0;               // how many pings were sent
// One distance reading. Returns true and the distance in cm, or false = NO ECHO
// (nothing came back: a wall at a slanted angle, or too far). NO ECHO is NEVER "free road".
bool ping(float& cm) {
  digitalWrite(PIN_TRIG, LOW); delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(10); digitalWrite(PIN_TRIG, LOW);
  pingCount++;
  const unsigned long w = pulseIn(PIN_ECHO, HIGH, ECHO_TIMEOUT_US);   // microseconds the echo took
  if (w < 150) return false;                                          // shorter than 2.5 cm = garbage
  cm = w / 58.0f;
  if (cm < 3) cm = 3;
  return true;
}

// What the sonar knows. "sonar*" = the last reading in ANY direction (the page draws it);
// "fwd*" = the last reading while the sonar looked straight ahead (Collision Assist uses it).
float    sonarCm = -1;                // -1 = NO ECHO
int      sonarAng = 90;
uint32_t sonarAt = 0, lastPingAt = 0;
unsigned long sonarSeq = 0;           // counts readings, so the page can tell a new one from an old one
float    fwdCm = -1, fwdPrev = -1;    // the last two good readings ahead
uint32_t fwdAt = 0, fwdPrevAt = 0;
int      noEchoRun = 0;               // NO ECHO readings in a row, looking ahead
bool pingedHere = false;              // did we already take a reading at this servo angle?

bool lookingAhead() { return abs(servoAngle - 90) <= 12; }

void sonarTask(uint32_t now) {
  if (!servoReady(now) || now - lastPingAt < (uint32_t)SONAR_MS) return;
  lastPingAt = now;
  float cm = 0;
  const bool ok = ping(cm);
  sonarCm = ok ? cm : -1; sonarAng = servoAngle; sonarAt = now; sonarSeq++; pingedHere = true;
  if (lookingAhead()) {
    if (ok) {
      fwdPrev = fwdCm; fwdPrevAt = fwdAt;
      fwdCm = cm; fwdAt = now; noEchoRun = 0;
    } else if (++noEchoRun >= 3) { fwdCm = -1; fwdPrev = -1; }          // three silent pings in a row: we are blind
  }
}

// Sweep ("radar") mode: the servo steps left and right by itself, one reading per step.
int sweepAng = 90, sweepDir = 1;
int nextSweepAngle() {
  const int lo = 90 - SWEEP_RANGE, hi = 90 + SWEEP_RANGE, step = SWEEP_STEP;
  sweepAng += sweepDir * step;
  if (sweepAng >= hi) { sweepAng = hi; sweepDir = -1; }
  if (sweepAng <= lo) { sweepAng = lo; sweepDir = 1; }
  return sweepAng;
}

// ---- 4.3  Start / stop switch -------------------------------------------------
bool goStable = false, goLast = false; uint32_t goChange = 0;

void armCar(uint32_t now, const char* why);
void disarmCar(uint32_t now, const char* why);
void endTimed(uint32_t now, int brakeMs);
void updateSwitch(uint32_t now) {      // reads GPIO21 with a 30 ms debounce
  if (!REQUIRE_ARM) return;            // always-ready mode: the switch is not used at all
  const bool raw = (digitalRead(PIN_GO) == LOW);         // closed to GND = ON / pressed
  if (raw != goLast) { goLast = raw; goChange = now; }
  if (raw != goStable && now - goChange >= 30) {
    goStable = raw;
    if (GO_IS_SWITCH) { if (raw) armCar(now, "armed_switch"); else disarmCar(now, "switch_off"); }
    else if (raw) { if (state == ST_OFF) armCar(now, "armed_switch"); else disarmCar(now, "switch_off"); }   // push button: toggles
  }
}

// ---- 4.3b  Four buttons that act like the stick (Velxio simulator only) -----------------
// A pressed button = the stick pushed all the way that way.  The command is renewed on EVERY loop pass (also "middle" when
// nothing is pressed): that keeps the lease alive and lets the "stick must pass the middle first" check clear itself.
void setDriveCmd(int x, int y, uint32_t now);
#if VELXIO_KEYS
void readKeys(uint32_t now) {
  const bool f = (digitalRead(PIN_KEY_FWD) == LOW), b = (digitalRead(PIN_KEY_BACK) == LOW);
  const bool l = (digitalRead(PIN_KEY_LEFT) == LOW), r = (digitalRead(PIN_KEY_RIGHT) == LOW);
  setDriveCmd(((r ? 1 : 0) - (l ? 1 : 0)) * 100, ((f ? 1 : 0) - (b ? 1 : 0)) * 100, now);
}
#else
void readKeys(uint32_t now) { (void)now; }
#endif

// ---- 4.4  Arm / disarm --------------------------------------------------------
void armCar(uint32_t now, const char* why) {
  (void)now;
  if (state != ST_OFF) return;
  state = ST_READY; needZero = true;     // a stick that is ALREADY pushed is ignored until it has been in the middle once
  addEvent(why);
}
void disarmCar(uint32_t now, const char* why) {
  if (state == ST_OFF && REQUIRE_ARM) return;
  if (state == ST_TURN || state == ST_TEST) { endTimed(now, 250); }
  hardStop(now, 300);                 // brake, then the motors are released by motorsUpdate
  cmdX = cmdY = 0;
  if (REQUIRE_ARM) state = ST_OFF;
  else { state = ST_READY; needZero = true; cmdAt = 0; }   // always-ready mode: this is the "STOP NOW" button; drive again by returning the stick to the middle first
  addEvent(why);
}

// The phone's drive command (also used by the Serial command "drive x y").
void setDriveCmd(int x, int y, uint32_t now) {
  cmdX = (int)clampf((float)x, -100, 100); cmdY = (int)clampf((float)y, -100, 100); cmdAt = now;
  cmdSeen = true;
}

// ---- 4.5  From stick to wheels -------------------------------------------------
// The stick gives x (right = +) and y (forward = +), both -100..100, inside a circle.
// 1) dead zone (a small circle in the middle does nothing), 2) expo (gentler near the middle).
void stickShape(int x, int y, float& sv, float& ss) {
  float fx = x / 100.0f, fy = y / 100.0f;
  float r = sqrtf(fx * fx + fy * fy);
  if (r > 1.0f) { fx /= r; fy /= r; r = 1.0f; }
  const float dz = DEADZONE / 100.0f;
  if (r < dz || r == 0) { sv = ss = 0; return; }
  const float k = ((r - dz) / (1.0f - dz)) / r;          // shrink toward the centre, keep the direction
  fx *= k; fy *= k;
  sv = (fy < 0 ? -1.0f : 1.0f) * powf(fabsf(fy), STICK_EXPO);
  ss = (fx < 0 ? -1.0f : 1.0f) * powf(fabsf(fx), STICK_EXPO);
}
// Left and right stick units from forward amount v and steer amount s.
// While standing still the car spins with PIVOT_GAIN; at full speed it turns with TURN_GAIN (smooth in between).
void mixWheels(float v, float s, float& l, float& r) {
  const float a = fabsf(v) > 1.0f ? 1.0f : fabsf(v);
  const float w = s * ((PIVOT_GAIN / 100.0f) * (1.0f - a) + (TURN_GAIN / 100.0f) * a);   // w > 0 turns right
  l = v + w; r = v - w;
  const float m = fmaxf(fabsf(l), fabsf(r));
  if (m > 1.0f) { l /= m; r /= m; }                      // keep the turn, give up some speed
}

// ---- 4.6  Collision Assist -----------------------------------------------------
// Returns the largest forward amount (0..1) we allow right now. 1 = no limit.
// Assist only looks FORWARD: there is no sensor at the back, so reversing and spinning are never limited.
bool  assistBlind = false;            // true when the sonar cannot see ahead right now
float assistK = 1.0f;                 // 1 = free, 0 = blocked (also sent to the phone)
float assistFwdCm() {                 // the distance ahead we trust (the nearer of the last two readings), or -1
  if (fwdCm < 0) return -1;
  if (fwdPrev > 0 && fwdAt - fwdPrevAt < 300 && fwdPrev < fwdCm) return fwdPrev;
  return fwdCm;
}
float assistLimit(uint32_t now) {
  assistBlind = false; assistK = 1.0f;
  if (!assistOn) return 1.0f;
  const int extra = fastOn ? FAST_EXTRA_CM : 0;
  const float stopCm = (float)(ASSIST_STOP_CM + extra), slowCm = (float)(ASSIST_SLOW_CM + extra);
  const float d = assistFwdCm();
  const bool fresh = lookingAhead() && servoReady(now) && d > 0 && (now - fwdAt) <= 350;
  if (!fresh) {                       // we cannot see ahead (servo turned away, or NO ECHO): crawl
    assistBlind = true;
    const int top = fastOn ? FAST_MAX : SPEED_MAX;
    const float u = (top > MIN_MOVE) ? (float)(BLIND_SPEED - MIN_MOVE) / (float)(top - MIN_MOVE) : 1.0f;
    assistK = clampf(u, 0.05f, 1.0f);
    return assistK;
  }
  assistK = clampf((d - stopCm) / (slowCm - stopCm), 0.0f, 1.0f);
  return assistK;
}

// ---- 4.7  The brain: one step every LOOP_MS ------------------------------------------
uint32_t turnEnd = 0;                 // when the timed turn ends
int      turnDegNow = 0;
bool     calWait = false;             // a 90-degree test was done: waiting for the real angle
bool     turnIsTest = false;          // the turn now running is the 90-degree test
int      turnLegsLeft = 0;            // a 180 is done as TWO calibrated 90s (more accurate than one long turn)
bool     turnPause = false;           // the short pause between the two legs
uint32_t turnPauseUntil = 0, turnLegMs = 0;
bool     fwdIntent = false;           // the stick is pushed forward (the servo then looks ahead for Assist)
int      lastCalDeg = 90;
int      testStep = 0; uint32_t testStepEnd = 0;
uint32_t lastAssistMsg = 0, assistMsgWait = 0;   // so the phone is not flooded with the same message
uint32_t redUntil = 0;                // red LED stays on until this time (assist / failsafe)

const TestStep TEST_STEPS[] = {       // motor test: each side alone, then a spin each way
  { 1, 0, 1000}, {0, 0, 600},
  { 0, 1, 1000}, {0, 0, 600},
  {-1, 1, 1000}, {0, 0, 600},
  { 1,-1, 1000}, {0, 0, 400}
};
const int TEST_N = sizeof(TEST_STEPS) / sizeof(TEST_STEPS[0]);

// Start a timed turn. deg > 0 = right (clockwise seen from above), deg < 0 = left.
bool startTurn(int deg, bool isTest, uint32_t now) {
  if (state != ST_READY && state != ST_DRIVE) return false;
  if (deg == 0) return false;
  const int a = abs(deg);
  const int leg = (a > 90) ? 90 : a;                     // a 180 = two legs of 90
  turnLegsLeft = (a > 90) ? 1 : 0; turnPause = false;
  turnLegMs = (uint32_t)(leg * 1000.0f / (float)TURN_DPS + 0.5f);
  turnDegNow = deg; turnEnd = now + turnLegMs; turnIsTest = isTest;
  curL = curR = tgtL = tgtR = 0; wasMoving = false;
  driveTimed(deg > 0 ? TURN_SPEED : -TURN_SPEED, deg > 0 ? -TURN_SPEED : TURN_SPEED);
  state = ST_TURN;
  if (isTest) { calWait = true; lastCalDeg = a; addEvent("turntest", deg); }
  else addEvent("turn", deg);
  return true;
}
bool startMotorTest(uint32_t now) {
  if (state != ST_READY && state != ST_DRIVE) return false;
  curL = curR = tgtL = tgtR = 0; wasMoving = false;
  testStep = 0; testStepEnd = now + (uint32_t)TEST_STEPS[0].ms;
  driveTimed(TEST_STEPS[0].l * TURN_SPEED, TEST_STEPS[0].r * TURN_SPEED);
  state = ST_TEST; addEvent("mt", 1);
  return true;
}
// "The 90-degree test really turned <realDeg> degrees"  ->  new TURN_DPS.
bool setTurnCal(int realDeg, int& oldV, int& newV) {
  if (!calWait || realDeg < 10 || realDeg > 400) return false;
  oldV = TURN_DPS;
  const float v = TURN_DPS * (float)realDeg / (float)lastCalDeg;
  TURN_DPS = (int)clampf(v + 0.5f, 30.0f, 400.0f);
  newV = TURN_DPS; calWait = false; settingsDirty = true; dirtySince = millis();
  addEvent("cal", newV);
  return true;
}
void endTimed(uint32_t now, int brakeMs) {   // a turn or a test is over
  rawOn = false; curL = curR = tgtL = tgtR = 0; wasMoving = false;
  braking = true; brakeUntil = now + (uint32_t)brakeMs;
  state = ST_READY; applyMotors();
}

void controlStep(uint32_t now) {
  // ---- failsafe 1: the phone's drive command is too old -> treat it as "stick released"
  const bool fresh = (now - cmdAt) <= (uint32_t)LEASE_MS;
  if (!fresh && (cmdX != 0 || cmdY != 0)) {
    cmdX = cmdY = 0;
    if (state != ST_OFF) {
      hardStop(now, 250); if (state == ST_DRIVE) state = ST_READY;
      addEvent("failsafe"); redUntil = now + 1500;
    }
  }
  // ---- failsafe 2: a timed turn / test must not go on if the phone disappeared
  if ((state == ST_TURN || state == ST_TEST) && linkSeen && now - lastLinkAt > (uint32_t)(LEASE_MS * 2)) {
    endTimed(now, 250); addEvent("failsafe"); redUntil = now + 1500;
  }
  // ---- failsafe 3: no phone at all for a while -> control switches OFF (you must press START again)
  if (REQUIRE_ARM) {
    if (state != ST_OFF && linkSeen && now - lastLinkAt > (uint32_t)LINK_LOST_MS) disarmCar(now, "linklost");
  } else {                                                // always-ready: nothing switches OFF, but the next stick must start from the middle
    if (linkSeen && now - lastLinkAt > (uint32_t)LINK_LOST_MS) { if (!linkDown) { linkDown = true; needZero = true; addEvent("linklost"); } }
    else if (linkSeen) linkDown = false;
  }

  float sv, ss;
  stickShape(cmdX, cmdY, sv, ss);
  const bool stickBusy = (sv != 0 || ss != 0);
  fwdIntent = false;

  if (state == ST_OFF) { assistLimit(now); return; }          // the page still shows what the sonar sees
  if (state == ST_TURN) {
    if (fabsf(sv) > 0.5f || fabsf(ss) > 0.5f) { endTimed(now, 150); addEvent("turn_cancel"); }   // grabbing the stick cancels a turn
    else if (turnPause) {                                                     // between the two legs of a 180: brake, then go on
      if ((int32_t)(now - turnPauseUntil) >= 0) {
        turnPause = false; turnEnd = now + turnLegMs;
        driveTimed(turnDegNow > 0 ? TURN_SPEED : -TURN_SPEED, turnDegNow > 0 ? -TURN_SPEED : TURN_SPEED);
      }
    }
    else if ((int32_t)(now - turnEnd) >= 0) {
      if (turnLegsLeft > 0) {
        turnLegsLeft--; turnPause = true; turnPauseUntil = now + 200;
        rawOn = false; curL = curR = tgtL = tgtR = 0; braking = true; brakeUntil = turnPauseUntil; applyMotors();
      } else {
        endTimed(now, 200);
        addEvent(turnIsTest ? "turntest_done" : "turn_done", turnDegNow);
      }
    }
    return;
  }
  if (state == ST_TEST) {
    if (fabsf(sv) > 0.5f || fabsf(ss) > 0.5f) { endTimed(now, 150); addEvent("mt_cancel"); return; }
    if ((int32_t)(now - testStepEnd) >= 0) {
      testStep++;
      if (testStep >= TEST_N) { endTimed(now, 150); addEvent("mt_done"); return; }
      const TestStep& t = TEST_STEPS[testStep];
      testStepEnd = now + (uint32_t)t.ms;
      driveTimed(t.l * TURN_SPEED, t.r * TURN_SPEED);
      if (t.l != 0 || t.r != 0) addEvent("mt", testStep / 2 + 1);
    }
    return;
  }

  // ---- READY / DRIVE
  if (needZero) {                                  // right after switching ON, ignore a stick that is already pushed
    if (!stickBusy && fresh && cmdSeen) needZero = false;   // only a FRESH command that says "middle" counts (not the empty command at power-up)
    sv = ss = 0;
  }
  // Collision Assist limits only the FORWARD part.
  fwdIntent = (sv > 0);
  if (sv > 0) {
    const float k = assistLimit(now);
    if (k < sv) sv = k;
    const bool blocked = assistOn && !assistBlind && assistK <= 0.0f;
    if (blocked || assistBlind) redUntil = now + 300;
    if (now - lastAssistMsg > assistMsgWait) {
      if (blocked)                { lastAssistMsg = now; assistMsgWait = 1500; addEvent("assist_stop", (int)assistFwdCm()); }
      else if (assistBlind)       { lastAssistMsg = now; assistMsgWait = 4000; addEvent("assist_blind"); }
      else if (assistK < 0.999f)  { lastAssistMsg = now; assistMsgWait = 2500; addEvent("assist_slow", (int)assistFwdCm()); }
    }
    if (blocked && (curL + curR) > 0.1f) hardStop(now, 200);   // rolling toward the obstacle: brake hard
  } else assistLimit(now);                         // keep assistK / assistBlind fresh for the phone
  float l, r;
  mixWheels(sv, ss, l, r);
  tgtL = l; tgtR = r;
  state = (tgtL != 0 || tgtR != 0) ? ST_DRIVE : ST_READY;
}

// ---- 4.8  The servo: who decides where it looks? ------------------------------------
void servoTask(uint32_t now) {
  int target = 90 - lookDeg;                       // where the phone asked the sonar to look
  if (assistOn && fwdIntent) target = 90;          // pushing forward with Assist: the sonar must look AHEAD
  else if (sweepOn) {                              // radar: stay until one reading is taken here, then step on
    target = servoAngle;
    if (servoReady(now) && pingedHere) target = nextSweepAngle();
  }
  if (target != servoAngle) { servoGo(target, now); pingedHere = false; }
}

// ---- 4.9  The guard dog ----------------------------------------------------------
// A tiny second task that runs next to loop(). loop() writes "I am alive" into loopBeat every pass.
// If it stops doing so (something froze) while the motors are running, the guard cuts the power.
// Even a frozen loop can then never leave the car driving.
volatile uint32_t loopBeat = 0;
void guardCheck(uint32_t now) {
  if (!motorsMoving) return;
  if (now - loopBeat < (uint32_t)GUARD_MS) return;
  guardCut = true; motorsMoving = false;
  pwmWrite(PIN_ENA, 2, 0); pwmWrite(PIN_ENB, 3, 0);
  digitalWrite(PIN_IN1, LOW); digitalWrite(PIN_IN2, LOW); digitalWrite(PIN_IN3, LOW); digitalWrite(PIN_IN4, LOW);
}
void guardTask(void* arg) {
  (void)arg;
  for (;;) { guardCheck(millis()); delay(10); }
}

// ---- 4.10  Settings (saved in the car's flash memory) ------------------------------
Knob knobs[] = {
  {"speed",        &SPEED_MAX,      35, 100, 75},   {"fast_speed",   &FAST_MAX,       60, 100, 100},
  {"ramp_up",      &RAMP_UP,        80, 1000, 200}, {"ramp_down",    &RAMP_DOWN,      200, 2000, 600}, {"ramp_stop",    &RAMP_STOP,      400, 4000, 1500}, {"fast_ramp",    &FAST_RAMP,      150, 1500, 450},
  {"turn_gain",    &TURN_GAIN,      20, 100, 55},   {"pivot_gain",   &PIVOT_GAIN,     30, 100, 70},    {"deadzone",     &DEADZONE,       3, 30, 10},
  {"assist_slow",  &ASSIST_SLOW_CM, 30, 150, 60},   {"assist_stop",  &ASSIST_STOP_CM, 10, 80, 30},     {"blind_speed",  &BLIND_SPEED,    32, 100, 40},
  {"turn_speed",   &TURN_SPEED,     45, 90, 65},    {"turn_dps",     &TURN_DPS,       30, 400, 90},
  {"trim_left",    &TRIM_LEFT,      70, 100, 100},  {"trim_right",   &TRIM_RIGHT,     70, 100, 100},
  {"swap_sides",   &SWAP_SIDES,     0, 1, 0},       {"servo_flip",   &SERVO_FLIP,     0, 1, 0},
  {"lease_ms",     &LEASE_MS,       250, 1000, 400},{"sweep_range",  &SWEEP_RANGE,    20, 80, 60},     {"sweep_step",   &SWEEP_STEP,     5, 30, 10},
};
const int KNOB_COUNT = sizeof(knobs) / sizeof(knobs[0]);
const unsigned SETTINGS_VERSION = 1;    // change this number if you ever change the list above: old saved values are then ignored

Preferences prefs;
void saveSettings() {
  prefs.begin("manual", false);
  prefs.putUInt("ver", SETTINGS_VERSION);
  for (int i = 0; i < KNOB_COUNT; i++) prefs.putInt(knobs[i].name, *knobs[i].value);
  prefs.end();
  settingsDirty = false;
  Serial.println(F("[SAVE] settings saved to flash"));
}
void loadSettings() {
  prefs.begin("manual", false);
  if (prefs.getUInt("ver", 0) == SETTINGS_VERSION) {
    for (int i = 0; i < KNOB_COUNT; i++) *knobs[i].value = (int)clampf((float)prefs.getInt(knobs[i].name, *knobs[i].value), (float)knobs[i].lo, (float)knobs[i].hi);
  }
  prefs.end();
}
bool isNumber(const String& t) {          // "60" or "-38" : only digits, maybe a minus in front
  if (t.length() == 0) return false;
  for (unsigned i = 0; i < t.length(); i++) {
    const char c = t[i];
    if (!((c >= '0' && c <= '9') || (i == 0 && c == '-' && t.length() > 1))) return false;
  }
  return true;
}
// Change one setting by its name. Used by BOTH the Serial Monitor and the phone page.
bool setKnob(const String& name, int v, int& oldV, int& newV) {
  for (int i = 0; i < KNOB_COUNT; i++) {
    if (name == knobs[i].name) {
      oldV = *knobs[i].value;
      *knobs[i].value = (int)clampf((float)v, (float)knobs[i].lo, (float)knobs[i].hi);
      newV = *knobs[i].value;
      if (newV != oldV) { settingsDirty = true; dirtySince = millis(); }
      return true;
    }
  }
  return false;
}
void setLook(int deg) {                   // + = right, - = left
  lookDeg = (int)clampf((float)deg, -80.0f, 80.0f);
  sweepOn = false;
}

// ---- 4.11  Serial commands ----------------------------------------------------------
void printSettings() {
  for (int i = 0; i < KNOB_COUNT; i++) { Serial.print(knobs[i].name); Serial.print(F(" = ")); Serial.println(*knobs[i].value); }
}
void handleLine(String s) {
  s.trim(); s.toLowerCase();
  if (s.length() == 0) return;
  const uint32_t now = millis();
  if (s == "help" || s == "?") {
    Serial.println(F("Type:  name value   (example: speed 60).  'show' lists all names and values."));
    Serial.println(F("arm / stop      -> switch the control ON / OFF (the same as the phone button)"));
    Serial.println(F("drive x y       -> like the stick: x steer, y forward, -100..100 (example: drive 0 60). Repeat it: it expires after lease_ms"));
    Serial.println(F("turn 90 / turn -90 / turn 180 -> timed turn (+ = right).   turntest -> 90 test, then  turncal <real degrees>"));
    Serial.println(F("motortest       -> each side alone + a spin each way (shows if left/right are swapped)"));
    Serial.println(F("look <deg>      -> sonar direction (+ right, - left).   assist 0/1   fast 0/1   sweep 0/1"));
    Serial.println(F("save -> save now;  defaults -> factory numbers.  Changes are saved automatically when the car is not driving."));
    return;
  }
  if (s == "show") { printSettings(); return; }
  if (s == "save") { saveSettings(); return; }
  if (s == "defaults") { for (int i = 0; i < KNOB_COUNT; i++) *knobs[i].value = knobs[i].def; saveSettings(); return; }
  if (s == "arm") { armCar(now, "armed_serial"); return; }
  if (s == "stop") { disarmCar(now, "stopped_serial"); return; }
  if (s == "motortest") { if (!startMotorTest(now)) Serial.println(F("? type  arm  first")); return; }
  if (s == "turntest") { if (!startTurn(90, true, now)) Serial.println(F("? type  arm  first")); return; }
  const int sp = s.indexOf(' ');
  if (sp < 0) { Serial.println(F("? type: name value   or  help")); return; }
  const String name = s.substring(0, sp); String rest = s.substring(sp + 1); rest.trim();
  if (name == "drive") {                                   // "drive x y"
    const int sp2 = rest.indexOf(' ');
    String a = sp2 < 0 ? rest : rest.substring(0, sp2), b = sp2 < 0 ? String("0") : rest.substring(sp2 + 1);
    a.trim(); b.trim();
    if (!isNumber(a) || !isNumber(b)) { Serial.println(F("? example: drive 0 60")); return; }
    setDriveCmd((int)a.toInt(), (int)b.toInt(), now);
    return;
  }
  if (!isNumber(rest)) { Serial.println(F("? the value must be a whole number, example: speed 60")); return; }
  const int num = (int)rest.toInt();
  int oldV = 0, newV = 0;
  if (name == "turn") { if (!startTurn(num, false, now)) Serial.println(F("? type  arm  first (and use a number like 90 or -90)")); return; }
  if (name == "turncal") {
    if (setTurnCal(num, oldV, newV)) {
      Serial.print(F("turn_dps: ")); Serial.print(oldV); Serial.print(F(" -> ")); Serial.println(newV);
      Serial.println(F("Run  turntest  again: it should now turn exactly 90 deg. Repeat until it does."));
    } else Serial.println(F("? run  turntest  first, then type the degrees it really turned, e.g.  turncal 80"));
    return;
  }
  if (name == "look")   { setLook(num); return; }
  if (name == "assist") { assistOn = (num != 0); return; }
  if (name == "fast")   { fastOn = (num != 0); return; }
  if (name == "sweep")  { sweepOn = (num != 0); return; }
  if (setKnob(name, num, oldV, newV)) {
    Serial.print(name); Serial.print(F(": ")); Serial.print(oldV); Serial.print(F(" -> ")); Serial.println(newV);
    if (name == "turn_speed") Serial.println(F("note: after changing turn_speed run  turntest  again."));
  } else {
    Serial.println(F("? unknown name. Type 'show'."));
  }
}
String serialBuf = "";
void readSerial() {
  while (Serial.available()) {
    const char c = (char)Serial.read();
    if (c == '\n' || c == '\r') { handleLine(serialBuf); serialBuf = ""; }
    else if (serialBuf.length() < 40) serialBuf += c;
  }
}

// ---- 4.12  setup and loop -----------------------------------------------------
void wifiBegin();                    // these two live in SECTION 5 at the very end
void wifiServe(uint32_t now);
const char* stateName() {
  switch (state) {
    case ST_OFF: return "OFF";     case ST_READY: return "READY"; case ST_DRIVE: return "DRIVE";
    case ST_TURN: return "TURN";   default: return "TEST";
  }
}
void printStatus(uint32_t now) {
  static uint32_t last = 0;
  if (PRINT_MS == 0 || now - last < (uint32_t)PRINT_MS) return;
  last = now;
  if (state == ST_OFF) return;
  Serial.print(F("t=")); Serial.print((int)(now / 1000));
  Serial.print(F("s ")); Serial.print(stateName());
  Serial.print(F(" cmd=")); Serial.print(cmdX); Serial.print(F(",")); Serial.print(cmdY);
  Serial.print(F(" fwd=")); if (fwdCm > 0) Serial.print((int)(fwdCm + 0.5f)); else Serial.print(F("--"));
  Serial.print(F(" srv=")); Serial.print(servoAngle);
  Serial.print(F(" L=")); Serial.print(unitToPercent(curL)); Serial.print(F(" R=")); Serial.print(unitToPercent(curR));
  Serial.print(F(" assist=")); Serial.print(assistOn ? 1 : 0); Serial.print(F(" fast=")); Serial.println(fastOn ? 1 : 0);
}

void setup() {
  // FIRST thing after a reset: every motor-driver pin LOW, so nothing can twitch while the rest starts up.
  pinMode(PIN_ENA, OUTPUT); pinMode(PIN_ENB, OUTPUT);
  pinMode(PIN_IN1, OUTPUT); pinMode(PIN_IN2, OUTPUT); pinMode(PIN_IN3, OUTPUT); pinMode(PIN_IN4, OUTPUT);
  digitalWrite(PIN_ENA, LOW); digitalWrite(PIN_ENB, LOW);
  digitalWrite(PIN_IN1, LOW); digitalWrite(PIN_IN2, LOW); digitalWrite(PIN_IN3, LOW); digitalWrite(PIN_IN4, LOW);
  if (!stateLock) stateLock = xSemaphoreCreateRecursiveMutex();
  Serial.begin(115200);
  delay(100);
  loadSettings();
  pinMode(PIN_TRIG, OUTPUT); digitalWrite(PIN_TRIG, LOW); pinMode(PIN_ECHO, INPUT);
  pinMode(PIN_GO, INPUT_PULLUP);
  goStable = goLast = (digitalRead(PIN_GO) == LOW);   // switch already ON at power-up? then do NOT start: only a change starts
  pinMode(PIN_LED_GREEN, OUTPUT); pinMode(PIN_LED_RED, OUTPUT);
#if VELXIO_KEYS
  pinMode(PIN_KEY_FWD, INPUT_PULLUP); pinMode(PIN_KEY_BACK, INPUT_PULLUP); pinMode(PIN_KEY_LEFT, INPUT_PULLUP); pinMode(PIN_KEY_RIGHT, INPUT_PULLUP);
#endif
  pinMode(PIN_BUZZER, OUTPUT); digitalWrite(PIN_BUZZER, BUZZER_OFF_LEVEL);
  // PWM: the servo gets its channel first (it uses its own timer), then the two motor sides
  pwmAttach(PIN_SERVO, 0, 50, 14);
  pwmAttach(PIN_ENA, 2, MOTOR_HZ, MOTOR_BITS);
  pwmAttach(PIN_ENB, 3, MOTOR_HZ, MOTOR_BITS);
  applyMotors();
  servoAngle = 0; servoGo(90, millis());              // start from a known angle, then look straight ahead
  Serial.println(F("\n[BOOT] MOTIF SCOUT manual mode. Type 'help'."));
  Serial.println(F("Switch ON (or the START button on the phone) = control ON, OFF = stop."));
  wifiBegin();                                        // does nothing unless WIFI_PANEL is 1
  // Why did the board just start?  1 = normal power-on, 9 = BROWNOUT (the battery voltage dropped, usually when the motors start),
  // 4/5/6/7 = the program crashed or froze.  The phone shows it in the message list; Serial shows it too.
  const int why = (int)esp_reset_reason();
  Serial.print(F("[BOOT] last reset reason = ")); Serial.print(why);
  Serial.println(why == 9 ? F("  (BROWNOUT: power dipped - check battery / wiring / 5 V supply)") : why == 1 ? F("  (normal power-on)") : F(""));
  addEvent("boot", why);
  loopBeat = millis();
  xTaskCreatePinnedToCore(guardTask, "guard", 2048, NULL, 2, NULL, 1);   // the guard dog (SECTION 4.9)
}

void loop() {
  static uint32_t lastTick = 0;
  const uint32_t now = millis();
  loopBeat = now;                               // "I am alive" for the guard dog
  {
    Lock lk;                                    // the phone's requests wait here only a moment while the loop touches the car's variables
    readSerial();
    wifiServe(now);                             // does nothing unless WIFI_PANEL is 1 and WEB_IN_TASK is 0
  }
  if (now - lastTick < (uint32_t)LOOP_MS) { vTaskDelay(1); return; }   // idle: sleep 1 ms and, above all, leave the lock free for the web task
  Lock lk;                                      // the work of this pass (released when loop() returns)
  if (lastTick != 0 && (float)(now - lastTick) > loopGapMax) loopGapMax = (float)(now - lastTick);
  lastTick = now;

  if (guardCut) {                               // the guard dog cut the power: treat it like a stop
    guardCut = false;
    hardStop(now, 300);
    if (state != ST_OFF) { cmdX = cmdY = 0; if (REQUIRE_ARM) state = ST_OFF; else { state = ST_READY; needZero = true; cmdAt = 0; } addEvent("stall"); }
  }
  updateSwitch(now);
  readKeys(now);                                // does nothing unless VELXIO_KEYS is 1
  controlStep(now);
  sonarTask(now);
  servoTask(now);
  motorsUpdate(now);
  digitalWrite(PIN_LED_GREEN, state != ST_OFF ? HIGH : LOW);
  digitalWrite(PIN_LED_RED, (int32_t)(now - redUntil) < 0 ? HIGH : LOW);
  if (settingsDirty && state != ST_DRIVE && state != ST_TURN && state != ST_TEST && now - dirtySince > 1500) saveSettings();   // never write flash while driving
  printStatus(now);
}

// ============================================================================
//  SECTION 5 - PHONE PANEL OVER WI-FI  (only exists when WIFI_PANEL is 1)
//
//   1) ACCESS POINT : the car makes its OWN Wi-Fi (no router, no internet).
//   2) WEB SERVER   : the car answers web addresses like a tiny website:
//        /                 -> the page (plain HTML text kept inside this file)
//        /d?x=..&y=..      -> "here is my joystick" (sent ~10 times a second). The answer is the live numbers.
//        /cmd?c=...        -> a button: arm | stop | turn | turntest | motortest | assist | fast | sweep | look
//        /set?n=speed&v=60 -> change one setting      /k  -> the list of settings      /cal?d=80 -> 90-degree test result
//   3) POLLING      : the page keeps asking /d.  If it stops asking, the car stops (the lease).
//  Use: join Wi-Fi "MOTIF-MANUAL" on the phone, open  http://192.168.4.1/
// ============================================================================
#if WIFI_PANEL
#include <WiFi.h>
#include <WebServer.h>

WebServer server(80);

// <<PAGE-BEGIN>>
const char PAGE[] PROGMEM = R"HTML(<!doctype html><html lang=ar dir=rtl><head><meta charset=utf-8>
<meta name=viewport content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no,viewport-fit=cover">
<meta name=theme-color content="#0d0f12"><link rel=icon href="data:,"><title>MOTIF SCOUT · يدوي</title>
<style>
:root{--bg:#0d0f12;--p1:#14181d;--p2:#1b2027;--ln:#2a313b;--ink:#f1efe7;--mu:#8b95a3;--y:#ffd21f;--y2:#9a7f10;--r:#ff4a3a;--g:#58e0a2;--b:#62b6ff}
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
html,body{margin:0;background:var(--bg);color:var(--ink);font:15px/1.5 system-ui,"Segoe UI",Tahoma,Arial,sans-serif;-webkit-text-size-adjust:100%}
body{padding-bottom:calc(30px + env(safe-area-inset-bottom))}
button{font:inherit;color:inherit;border:0;background:none;cursor:pointer;touch-action:manipulation}
.num,.lat{font-family:ui-monospace,"SF Mono",Consolas,monospace;direction:ltr;unicode-bidi:isolate}
/* header */
#top{position:sticky;top:0;z-index:20;background:rgba(13,15,18,.96);backdrop-filter:blur(6px);display:flex;align-items:center;justify-content:space-between;gap:10px;padding:8px 12px;padding-top:calc(8px + env(safe-area-inset-top))}
.brand{display:flex;align-items:center;gap:8px;min-width:0}
.dot{width:11px;height:11px;border-radius:50%;background:#555;flex:none;box-shadow:0 0 0 3px #ffffff10}
.dot.ok{background:var(--g);box-shadow:0 0 0 3px #58e0a233}.dot.slow{background:var(--y)}.dot.bad{background:var(--r)}
.brand b{font-weight:900;letter-spacing:.16em;color:var(--y);font-size:17px}
.brand span.s{font-weight:300;letter-spacing:.3em;font-size:11px;color:var(--mu)}
.brand em{font-style:normal;font-size:12px;color:var(--mu);border:1px solid var(--ln);padding:0 8px;border-radius:2px}
#arm{min-width:128px;height:44px;padding:0 16px;font-weight:800;font-size:16px;color:#111;background:var(--y);clip-path:polygon(10px 0,100% 0,100% calc(100% - 10px),calc(100% - 10px) 100%,0 100%,0 10px)}
#arm.on{color:#fff;background:repeating-linear-gradient(-45deg,var(--r) 0 12px,#c92d1f 12px 24px)}
#top::after{content:"";position:absolute;left:0;right:0;bottom:-5px;height:5px;background:repeating-linear-gradient(-45deg,var(--y) 0 9px,#0d0f12 9px 18px)}
main{max-width:560px;margin:0 auto;padding:18px 12px 12px;display:grid;gap:12px}
.col2{display:grid;gap:12px}
/* cards */
.card{background:var(--p1);border:1px solid var(--ln);padding:12px 12px 14px;position:relative;clip-path:polygon(14px 0,100% 0,100% 100%,0 100%,0 14px)}
.card>h2{margin:0 0 10px;font-size:16px;font-weight:700;display:flex;align-items:baseline;gap:8px}
.card>h2 i{font-style:normal;font-family:ui-monospace,Consolas,monospace;font-size:11px;color:var(--y);letter-spacing:.1em}
.card>h2 small{margin-inline-start:auto;font-weight:400;font-size:12px;color:var(--mu)}
.card>h2 .q{align-self:center}
.cap{color:var(--mu);font-size:12.5px;line-height:1.45;margin:3px 0 0}
.hd{display:flex;align-items:center;gap:6px;justify-content:space-between}
.hd label,.hd .t{font-weight:600}
.q{width:22px;height:22px;border-radius:50%;border:1px solid var(--mu);color:var(--mu);font-size:12px;line-height:20px;text-align:center;flex:none;padding:0}
.tip{background:#0b0d10;border:1px dashed var(--y2);color:#ddd6b0;font-size:13px;padding:8px 10px;margin:6px 0;line-height:1.55}
.v{font-weight:800;font-size:17px;color:var(--y)}
/* view */
.view{padding:0 0 10px}
.view>h2{padding:12px 12px 0}
.vbox{position:relative;margin:0 0 0;background:#090b0d;border-block:1px solid var(--ln);aspect-ratio:4/3;max-height:58vh}
#cv{width:100%;height:100%;display:block}
.ov{position:absolute;pointer-events:none}
.chips{top:8px;inset-inline-start:8px;display:flex;gap:6px;flex-wrap:wrap;max-width:60%}
.chip{font:700 11px/1 ui-monospace,Consolas,monospace;letter-spacing:.08em;padding:5px 7px;border:1px solid #3a424e;color:#59626f;background:#0d0f12cc}
.chip.on{color:#111;background:var(--y);border-color:var(--y)}.chip.warn{color:#fff;background:var(--r);border-color:var(--r)}
.seg{display:inline-flex;border:1px solid var(--ln);background:#0d0f12cc}
.seg button{padding:5px 11px;font-size:12.5px;color:var(--mu);font-weight:700}
.seg button.on{background:var(--y);color:#111}
.vsw{top:6px;inset-inline-end:8px;pointer-events:auto}
.big{bottom:8px;inset-inline-start:10px;line-height:1}
.big b{font:800 46px/1 ui-monospace,Consolas,monospace;color:var(--ink);text-shadow:0 2px 0 #000}
.big u{text-decoration:none;font-size:13px;color:var(--mu);margin-inline-start:4px}
.big small{display:block;font-size:12px;color:var(--mu);margin-top:4px}
.big.near b{color:var(--r)}.big.mid b{color:var(--y)}
.stt{bottom:10px;inset-inline-end:10px;text-align:end;font-weight:800;font-size:15px}
.stt small{display:block;font-weight:400;color:var(--mu);font-size:12px}
.off{inset:0;display:none;align-items:center;justify-content:center;background:#0d0f12b0;font-weight:700;color:var(--y);text-align:center;padding:20px}
.vbox.isoff .off{display:flex}
#msg{margin:10px 12px 0;display:flex;gap:8px;align-items:center;background:var(--p2);border-inline-start:3px solid var(--y);padding:7px 10px;min-height:38px;font-size:14px}
#msg i{font-style:normal;font-size:18px}
/* segmented tabs */
.tabs{display:flex;border:1px solid var(--ln);margin-bottom:10px}
.tabs button{flex:1;padding:9px 6px;font-weight:700;color:var(--mu);font-size:14px}
.tabs button.on{background:var(--y);color:#111}
/* joystick */
.padwrap{display:grid;place-items:center;padding:6px 0}
#pad{width:min(66vw,260px);aspect-ratio:1;border-radius:50%;position:relative;touch-action:none;user-select:none;-webkit-user-select:none;
 background:radial-gradient(circle,#0000 0 41%,#ffd21f14 41.5% 42.5%,#0000 43% 70%,#ffd21f1c 70.5% 71.5%,#0000 72%),repeating-conic-gradient(#ffffff0a 0 5deg,#0000 5deg 15deg),#101318;
 border:2px solid #2d3540;box-shadow:inset 0 0 40px #000a}
#pad::before,#pad::after{content:"";position:absolute;background:#2d3540}
#pad::before{inset:8% 50% 8% auto;width:1px}#pad::after{inset:50% 8% auto 8%;height:1px}
#pad .l{position:absolute;font:700 10px ui-monospace,Consolas,monospace;color:#5b6573;letter-spacing:.1em}
#pad .l.f{top:5%;left:50%;transform:translateX(-50%)}#pad .l.b{bottom:5%;left:50%;transform:translateX(-50%)}
#knob{position:absolute;width:34%;aspect-ratio:1;border-radius:50%;left:33%;top:33%;background:radial-gradient(circle at 40% 35%,#ffe680,var(--y) 55%,#b08e00);box-shadow:0 6px 14px #000c,inset 0 -4px 8px #0004;transition:transform .12s}
#knob.drag{transition:none}
#knob::after{content:"";position:absolute;inset:34%;border-radius:50%;border:2px solid #0006}
.xy{display:flex;justify-content:center;gap:18px;color:var(--mu);font-size:12px;margin-top:4px}
.xy b{color:var(--ink)}
/* gyro */
.gy{display:none;text-align:center}
.gy.show{display:block}
#gst{background:var(--p2);padding:8px 10px;font-size:13.5px;text-align:start;margin-bottom:8px;border-inline-start:3px solid var(--mu);white-space:pre-line}
#gst.good{border-color:var(--g)}#gst.badm{border-color:var(--r)}
#hold{width:100%;height:150px;background:#101318;border:2px dashed #3a4350;color:var(--mu);font-weight:800;font-size:18px;touch-action:none;user-select:none;-webkit-user-select:none;display:flex;flex-direction:column;align-items:center;justify-content:center;gap:6px}
#hold.on{background:#ffd21f26;border:2px solid var(--y);color:var(--y)}
#hold small{font-weight:400;font-size:12.5px;color:var(--mu)}
.btnrow{display:flex;gap:8px;flex-wrap:wrap;margin-top:8px}
.btn{flex:1;min-width:92px;padding:11px 8px;background:var(--p2);border:1px solid #38414d;font-weight:700;font-size:14.5px;text-align:center}
.btn:active{background:#2a313b}
.btn.y{background:var(--y);color:#111;border-color:var(--y)}.btn:disabled{opacity:.35}
/* toggles */
.tg{display:flex;align-items:center;justify-content:space-between;gap:10px;padding:10px 0;border-top:1px solid var(--ln)}
.tg:first-of-type{border-top:0}
.sw{display:inline-flex;flex:none;border:1px solid #3a424e}
.sw button{padding:6px 12px;font:800 12px ui-monospace,Consolas,monospace;color:#59626f;letter-spacing:.06em}
.sw button.on{background:var(--y);color:#111}.sw button.on.r{background:var(--r);color:#fff}
.tg .tx{min-width:0}.tg .tx b{display:block}
/* sliders */
input[type=range]{width:100%;direction:ltr;appearance:none;-webkit-appearance:none;height:34px;background:none;margin:2px 0}
input[type=range]::-webkit-slider-runnable-track{height:6px;background:linear-gradient(90deg,var(--y2),#3a424e);border-radius:0}
input[type=range]::-moz-range-track{height:6px;background:#3a424e}
input[type=range]::-webkit-slider-thumb{-webkit-appearance:none;width:26px;height:26px;margin-top:-10px;background:var(--y);border:3px solid #111;border-radius:2px;transform:rotate(45deg)}
input[type=range]::-moz-range-thumb{width:20px;height:20px;background:var(--y);border:3px solid #111;border-radius:2px}
.ends{display:flex;justify-content:space-between;color:var(--mu);font-size:12px;direction:ltr}
/* readings */
.grid{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}
.tile{background:var(--p2);padding:8px 9px;min-width:0}
.tile span{display:block;font-size:11.5px;color:var(--mu)}
.tile b{font:700 18px/1.3 ui-monospace,Consolas,monospace;direction:ltr;display:block;text-align:start}
.bar{height:8px;background:#0d0f12;margin-top:6px;position:relative;direction:ltr}
.bar i{position:absolute;top:0;bottom:0;background:var(--b)}
.bar:after{content:"";position:absolute;left:50%;top:-2px;bottom:-2px;width:1px;background:#555}
#log{list-style:none;margin:0;padding:0;max-height:210px;overflow:auto}
#log li{display:flex;gap:8px;padding:6px 0;border-top:1px solid var(--ln);font-size:13.5px}
#log li:first-child{border-top:0}#log time{margin-inline-start:auto;color:var(--mu);font-size:11.5px;flex:none}
details{border-top:1px solid var(--ln);padding:8px 0}
details:first-of-type{border-top:0}
summary{font-weight:700;cursor:pointer;padding:4px 0;list-style:none;display:flex;justify-content:space-between}
summary::after{content:"＋";color:var(--y)}details[open] summary::after{content:"－"}
.k{margin:10px 0 2px}.k .hd b{font-size:14px;font-weight:600}.k .hd .num{color:var(--y);font-weight:700}
.k .rs{color:var(--mu);font-size:12px;background:none;border:1px solid #3a424e;padding:0 7px;margin-inline-start:6px}
.gt{margin:14px 0 2px;color:var(--y);font-size:12px;letter-spacing:.08em;font-weight:700}
ol.st{margin:6px 0;padding-inline-start:22px;color:#c9c5b4;font-size:13.5px}
input.nn{width:88px;font:700 20px ui-monospace,Consolas,monospace;padding:8px;background:#0d0f12;border:1px solid #3a424e;color:var(--ink);direction:ltr;text-align:center}
.warnbox{background:#2a1713;border:1px solid #6b2a21;color:#ffb4a8;padding:8px 10px;font-size:13.5px;margin-top:8px}
.foot{color:#5b6573;font-size:12px;text-align:center;padding:4px 14px;line-height:1.6}
#lost{position:fixed;inset:auto 12px 12px 12px;z-index:30;background:var(--r);color:#fff;padding:12px;font-weight:700;text-align:center;display:none;box-shadow:0 8px 30px #000a}
#lost.show{display:block}
@media (min-width:900px) and (orientation:landscape){
 main{max-width:1120px;grid-template-columns:1.15fr 1fr;align-items:start}
 .view,#c-read,#c-log,#c-set{grid-column:1}.col2{grid-column:2;grid-row:1/span 6}
}
@media (max-height:520px) and (orientation:landscape){
 main{max-width:none;grid-template-columns:1fr 1fr;align-items:start}.vbox{max-height:70vh}
}
</style></head><body>
<header id=top>
  <div class=brand><i id=dot class="dot"></i><b>MOTIF</b><span class=s>SCOUT</span><em>يدوي</em></div>
  <button id=arm>▶ شغّل التحكم</button>
</header>
<div id=lost>الاتصال بالعربية مقطوع أو ضعيف — العربية بتقف لوحدها. قرّب من العربية أو اتأكد إنك على Wi-Fi بتاعها.</div>
<main>
<section class="card view" id=c-view>
  <h2><i>01 · VIEW</i>العربية دلوقتي<small>عرض افتراضي تقريبي</small></h2>
  <div class="vbox isoff" id=vbox>
    <canvas id=cv width=640 height=480></canvas>
    <div class="ov chips"><span class=chip id=cA>ASSIST</span><span class=chip id=cF>FAST</span><span class=chip id=cB style="display:none">BLIND</span></div>
    <div class="ov vsw"><div class=seg id=vseg><button data-v=3d class=on>3D</button><button data-v=top>من فوق</button></div></div>
    <div class="ov big" id=big><b id=dist>--</b><u>سم</u><small id=distc>قدّام السونار</small></div>
    <div class="ov stt"><span id=stt>مقفول</span><small id=stt2></small></div>
    <div class="ov off">التحكم مقفول.<br>اضغط «شغّل التحكم» فوق عشان العربية تتحرك.<br><span style="color:#8b95a3;font-weight:400;font-size:13px">القراءات والسونار شغّالين حتى وهو مقفول.</span></div>
  </div>
  <div id=msg><i id=mi>👋</i><span id=mt>جاهز. اتصل بـ Wi-Fi العربية وسيب الصفحة مفتوحة.</span></div>
  <p class=cap style="padding:0 12px">المشهد ده رسمة بتتحرك بحسب أوامر الموتورات، مش قياس حقيقي للمكان. النقط اللي بتظهر هي اللي السونار شافها.</p>
</section>

<div class=col2>
<section class=card id=c-ctl>
  <h2><i>02 · DRIVE</i>التحكم <button class=q data-t="عصا التحكم: اسحب الدايرة. ميل الموبايل: بيستخدم حسّاس الزاوية؛ بعض المتصفحات بتمنعه على الاتصالات اللي مش HTTPS (زي 192.168.4.1) وهتشوف الشرح لو حصل.">؟</button><small id=ctlhint>قدّام = فوق</small></h2>
  <div class=tabs id=tabs><button data-m=stick class=on>🕹 عصا التحكم</button><button data-m=gyro>📱 ميل الموبايل</button></div>
  <div id=stickBox><div class=padwrap><div id=pad><span class="l f">FWD</span><span class="l b">REV</span><div id=knob></div></div></div>
    <div class=xy><span>يمين/شمال <b class=num id=xv>0</b></span><span>قدّام/ورا <b class=num id=yv>0</b></span></div>
    <p class=cap style="text-align:center">اسحب الدايرة. فوق = قدّام · تحت = ورا · جنب = لفّ. <b>سيب إيدك = العربية تقف.</b> (على الكمبيوتر: الأسهم أو WASD)</p></div>
  <div class=gy id=gyBox>
    <div id=gst>اضغط «فعّل الحسّاس» الأول.</div>
    <div class=btnrow><button class="btn y" id=gyOn>فعّل الحسّاس</button><button class=btn id=gyZero disabled>اعتبر وضعي ده «ثابت»</button></div>
    <div style="height:10px"></div>
    <div id=hold>🧭 اضغط واثبت وميّل<small>ترفع إصبعك = العربية تقف</small></div>
    <div class=xy><span>يمين/شمال <b class=num id=gxv>0</b></span><span>قدّام/ورا <b class=num id=gyv>0</b></span><span>ميل <b class=num id=gtv>0°/0°</b></span></div>
    <p class=cap>1) فعّل الحسّاس. 2) امسك الموبايل مريح واضغط «ثابت». 3) اضغط واثبت على المربع وميّل لقدّام/جنب. زاوية ٢٥° = أقصى سرعة، وأقل من ٥° = ولا حاجة.</p>
  </div>
</section>

<section class=card id=c-spd>
  <h2><i>03 · SPEED</i>السرعة والأوضاع</h2>
  <div class=hd><span class=t>حد السرعة</span><span><span class="v num" id=spdv>75%</span> <button class=q data-t="أقصى قوة للموتورات لما العصا لآخرها. أقل = أهدى وأسهل في الأماكن الضيقة. العربية مش بتتحرك تحت حوالي ٣٠٪ فمفيش سرعة أقل من كده.">؟</button></span></div>
  <input type=range id=spd min=35 max=100 step=5 value=75 aria-label="حد السرعة">
  <p class=cap id=spdc>أقصى سرعة لما العصا لآخرها.</p>
  <div class=tg><div class=tx><b>FAST · وضع السرعة <button class=q data-t="FAST بيرفع السرعة القصوى لـ١٠٠٪ وبيخلّي العربية تتسارع أسرع. الفرملة بتحتاج مسافة أكبر والعجل ممكن ينزلق، فالمساعد بيبدأ يهدّي ويقف أبكر بـ١٠ سم. اقفله لو الأرض زلقة أو المكان ضيق.">؟</button></b><p class=cap>سرعة قصوى ١٠٠٪ وتسارع أسرع. أصعب في الفرملة والانزلاق.</p></div>
    <div class=sw id=swF><button data-v=0 class=on>OFF</button><button data-v=1>ON</button></div></div>
  <div class=tg><div class=tx><b>Collision Assist · مساعد التصادم <button class=q data-t="السونار بيبص لقدّام وإنت ماشي لقدّام: بيهدّي العربية من مسافة معينة، ويرفض يمشي لقدّام عند مسافة الوقوف. تقدر ترجع وتلف عادي. مفيش حماية من ورا، ولا من سطح مايل مش بيرجّع صدى (ساعتها العربية بتمشي ببطء بس).">؟</button></b>
    <p class=cap id=asc>بيهدّي قبل الحاجة اللي قدّامك ويقف عندها.</p></div>
    <div class=sw id=swA><button data-v=0>OFF</button><button data-v=1 class=on>ON</button></div></div>
</section>

<section class=card id=c-look>
  <h2><i>04 · SONAR</i>اتجاه السونار (السيرفو)</h2>
  <div class=hd><span class=t>بيبص: <span id=lkv class=num>قدّام</span></span><button class=q data-t="السيرفو بيحرّك السونار يمين وشمال. Collision Assist بيشتغل بس لما السونار للأمام؛ لو مشيت لقدّام والمساعد شغّال السونار بيرجع لقدّام لوحده.">؟</button></div>
  <input type=range id=lk min=-80 max=80 step=5 value=0 aria-label="اتجاه السونار">
  <div class=ends><span>يسار ◀</span><span>قدّام</span><span>▶ يمين</span></div>
  <div class=btnrow><button class=btn data-lk=-45>◀ شمال ٤٥°</button><button class="btn y" data-lk=0>قدّام</button><button class=btn data-lk=45>يمين ٤٥° ▶</button></div>
  <div class=tg style="margin-top:8px"><div class=tx><b>رادار تلقائي</b><p class=cap>السيرفو يتحرك لوحده والشاشة بترسم اللي حواليك.</p></div>
    <div class=sw id=swS><button data-v=0 class=on>OFF</button><button data-v=1>ON</button></div></div>
</section>

<section class=card id=c-turn>
  <h2><i>05 · TURN</i>لفّة بالظبط <button class=q data-t="العربية مفيهاش حسّاس زاوية، فبنلفّها بالوقت: الوقت = الزاوية ÷ turn_dps. لو الرقم غلط اللفّة هتطلع أكبر أو أصغر. اعمل «ضبط اللفّة» مرة واحدة وبعدها ٩٠° هتبقى ٩٠° تقريبًا (على نفس الأرض ونفس البطارية).">؟</button><small id=dpsv class=num>90°/s</small></h2>
  <div class=btnrow><button class=btn data-turn=-90>⟲ ٩٠° شمال</button><button class=btn data-turn=90>⟳ ٩٠° يمين</button><button class=btn data-turn=180>↻ ١٨٠°</button></div>
  <p class=cap>اللفّة بتتحسب بالوقت (الزاوية ÷ turn_dps)، يعني لازم تضبطها مرة واحدة من تحت. أي حركة في العصا بتلغيها. تتنفّذ والتحكم شغّال بس.</p>
  <details id=cal><summary>ضبط اللفّة ٩٠° (مرة واحدة)</summary>
    <ol class=st><li>حط العربية على أرض فاضية وحط علامة (شريط) على اتجاهها.</li>
    <li>اضغط «اختبار لفّة ٩٠°».</li><li>بص كام درجة لفّت فعلًا (قدّر بزاوية مسطرة أو ركن ورقة).</li>
    <li>اكتب الرقم تحت واضغط «سجّل». كرّر لحد ما تلفّ ٩٠° بالظبط.</li></ol>
    <div class=btnrow><button class="btn y" id=tt>🧪 اختبار لفّة ٩٠°</button></div>
    <div class=btnrow style="align-items:center"><input class=nn id=dg type=number inputmode=numeric value=90><span>°</span><button class=btn id=sv style="flex:2">سجّل الزاوية الحقيقية</button></div>
    <p class=cap id=calc></p>
  </details>
</section>

<section class=card id=c-chk>
  <h2><i>06 · CHECK</i>فحص أول مرة <button class=q data-t="لو أول مرة تشغّل العربية بالكود ده: اعمل الفحص عشان تتأكد إن الشمال شمال واليمين يمين، وإن اللفّ في الاتجاه الصح.">؟</button></h2>
  <p class=cap style="margin:0 0 6px">لو العربية بتلف العكس أو بتجرّ لجنب. ارفع العربية أو سيبها في مكان واسع، واضغط:</p>
  <div class=btnrow><button class="btn y" id=mtest>🔧 اختبار الموتورات</button></div>
  <p class=cap id=mtc>بيجرّب كل جنب لوحده (قدّام)، وبعدين لفّة شمال، وبعدين لفّة يمين. الرسايل تحت بتقولك الخطوة. لو الخطوة ١ حرّكت اليمين بدل الشمال: غيّر «قلب الموتورات» في الإعدادات.</p>
</section>
</div>

<section class=card id=c-read>
  <h2><i>07 · DATA</i>قراءات العربية <button class=q data-t="gap = أبطأ دورة في برنامج العربية بالـms. لو الرقم كبير (فوق ١٠٠) يبقى فيه حاجة بتعطّل البرنامج.">؟</button><small id=ageb class=num></small></h2>
  <div class=grid>
    <div class=tile><span>السونار قدّام</span><b id=r1>--</b></div>
    <div class=tile><span>زاوية السيرفو</span><b id=r2>90°</b></div>
    <div class=tile><span>الحالة</span><b id=r3 style="font-family:inherit;direction:rtl">مقفول</b></div>
    <div class=tile><span>طريق المساعد <button class=q data-t="100٪ = الطريق قدّامك مفتوح. أقل = المساعد بيحدّ من السرعة. صفر = ممنوع تمشي لقدّام.">؟</button></span><b id=r4>100%</b></div>
    <div class=tile><span>الاتصال</span><b id=r5>-- ms</b></div>
    <div class=tile><span>شغّالة من</span><b id=r6>0:00</b></div>
  </div>
  <div class=hd style="margin-top:10px"><span class=t>موتور شمال</span><span class=num id=lv>0%</span></div><div class=bar><i id=lb></i></div>
  <div class=hd style="margin-top:8px"><span class=t>موتور يمين</span><span class=num id=rv>0%</span></div><div class=bar><i id=rb></i></div>
  <p class=cap>الرقم تحت ٣٠٪ مش بيظهر أبدًا: العربية مش بتتحرك تحته، فبنقفز من صفر لـ ٣٠٪. (قراءة السونار -- = مفيش صدى).</p>
</section>

<section class=card id=c-log>
  <h2><i>08 · LOG</i>رسايل العربية</h2>
  <ul id=log><li><span>…</span><span>لسه مفيش رسايل.</span></li></ul>
</section>

<section class=card id=c-set>
  <h2><i>09 · SETUP</i>الإعدادات<small>بتتحفظ في العربية</small></h2>
  <p class=cap style="margin:0 0 6px">حرّك السلايدر وسيبه: بيتغيّر فورًا وبيتحفظ لوحده. ↺ = الرقم الأصلي.</p>
  <div id=ks></div>
</section>
<p class=foot id=foot>MOTIF SCOUT · Manual Mode · العربية بتوقف لوحدها لو الأوامر انقطعت.<br>ما اتجرّبش على العربية الحقيقية لحد دلوقتي — اختبره بحذر وفي مكان واسع.</p>
</main>
<script>
(()=>{
 'use strict';
 const $=i=>document.getElementById(i), cl=(v,a,b)=>v<a?a:v>b?b:v;
 const T={ra:1,s:'OFF',as:1,f:0,sw:0,lk:0,d:-1,b:0,k:100,sa:90,sd:-1,sg:0,sr:1,l:0,r:0,tl:0,tr:0,dps:90,ts:65,cal:0,stp:30,slw:60,up:0,gap:0};
 const KN={};            // settings from the car
 let lastEv=0,inflight=false,urgent=false,rtt=0,lastOk=0,seq=0,link='lost',active=false,hold=false;
 const out={x:0,y:0};    // what we send
 let blockRelease=false; // after a link loss: ignore the stick until the finger lifts once

 /* ---------- messages (car code -> Arabic) ---------- */
 const MT=['','الشمال لوحده لقدّام','اليمين لوحده لقدّام','لفّة شمال (عكس عقارب الساعة)','لفّة يمين (مع عقارب الساعة)'];
 const MSG={
  armed_phone:()=>['✅','اتفعّل التحكم'],armed_switch:()=>['✅','اتفعّل التحكم من السويتش'],armed_serial:()=>['✅','اتفعّل التحكم'],
  stopped_phone:()=>T.ra?['⏹','التحكم اتقفل']:['⏹','وقفة طوارئ: رجّع العصا للنص وكمّل'],stopped_serial:()=>['⏹','التحكم اتقفل'],switch_off:()=>['⏹','السويتش اتقفل: العربية وقفت'],
  linklost:()=>['📡',T.ra?'الاتصال اتقطع أكتر من ٣ ثواني: التحكم اتقفل. اضغط «شغّل» تاني':'الاتصال اتقطع أكتر من ٣ ثواني: العربية وقفت. لما يرجع رجّع العصا للنص وكمّل'],
  failsafe:()=>['🛑','الأوامر وقفت توصل: العربية وقفت لوحدها (أمان)'],
  boot:a=>a===9?['🔋','العربية عملت إعادة تشغيل بسبب هبوط الكهربا (Brownout). الموتورات بتسحب أكتر من اللي البطارية أو مصدر الـ٥ فولت بيستحمله']:a===1||a===2||a===3?['🔌','العربية اشتغلت من جديد (تشغيل عادي)']:['⚠️','العربية عملت إعادة تشغيل (كود '+a+'): برنامجها اتعطّل أو اتجمّد'],
  stall:()=>['⚠️','برنامج العربية علّق لحظة: الحارس قطع الموتورات'],
  assist_stop:a=>['🧱','المساعد وقّف العربية عند '+a+' سم'],assist_slow:a=>['🐢','المساعد بيهدّي: '+a+' سم قدّام'],
  assist_blind:()=>['🙈','السونار مش سامع صدى قدّام: بمشي ببطء (ممكن سطح مايل أو مكان واسع)'],
  assist_on:()=>['🛡','Collision Assist شغّال'],assist_off:()=>['⚠️','Collision Assist مقفول: أنت المسؤول عن الفرملة'],
  fast_on:()=>['⚡','FAST شغّال'],fast_off:()=>['🐢','FAST مقفول'],
  turn:a=>['⟳','لفّة '+Math.abs(a)+'° '+(a>0?'يمين':'شمال')],turn_done:()=>['✔️','خلّصت اللفّة'],turn_cancel:()=>['✋','اتلغت اللفّة: لمست العصا'],
  turntest:()=>['🧪','اختبار لفّة ٩٠°: قيس كام درجة لفّت بجد'],turntest_done:()=>['📐','خلّص الاختبار: اكتب الزاوية الحقيقية في «ضبط اللفّة» واضغط سجّل'],
  cal:a=>['✅','اتسجّلت: turn_dps = '+a],cmdfail:()=>['🚫',T.ra?'الأمر ما اتنفّذش: شغّل التحكم الأول أو استنى العربية تخلّص اللي بتعمله':'الأمر ما اتنفّذش: استنى العربية تخلّص اللي بتعمله'],
  mt:a=>['🔧','الخطوة '+a+': '+(MT[a]||'')],mt_done:()=>['✔️','خلّص فحص الموتورات'],mt_cancel:()=>['✋','اتلغى فحص الموتورات']
 };
 const log=[];
 const addMsg=(id,code,arg)=>{
  const f=MSG[code]; const m=f?f(arg):['•',code];
  log.unshift({ic:m[0],tx:m[1],t:Date.now()}); if(log.length>40)log.pop();
  $('mi').textContent=m[0]; $('mt').textContent=m[1]; drawLog();
 };
 const drawLog=()=>{
  const ul=$('log'); ul.innerHTML='';
  if(!log.length){ul.innerHTML='<li><span>…</span><span>لسه مفيش رسايل.</span></li>';return}
  log.slice(0,25).forEach(e=>{const li=document.createElement('li');const a=document.createElement('span');a.textContent=e.ic;const b=document.createElement('span');b.textContent=e.tx;
   const t=document.createElement('time');const s=Math.round((Date.now()-e.t)/1000);t.textContent=s<2?'دلوقتي':s<90?'قبل '+s+' ث':'قبل '+Math.round(s/60)+' د';li.append(a,b,t);ul.append(li)});
 };

 /* ---------- network ---------- */
 const apply=j=>{ Object.assign(T,j); };
 const tick=async()=>{
  if(inflight)return; inflight=true; const t0=performance.now(); const ctl=new AbortController(); const to=setTimeout(()=>ctl.abort(),1200);
  try{
   const o=getOut();
   const r=await fetch('/d?x='+o.x+'&y='+o.y+'&e='+lastEv+'&t='+(seq++),{cache:'no-store',signal:ctl.signal});
   const j=await r.json(); rtt=Math.round(performance.now()-t0); lastOk=Date.now();
   if(T.up!==undefined&&j.up+1<T.up){lastEv=0} const prevSg=T.sg; apply(j); (j.ev||[]).forEach(e=>{ if(e[0]>lastEv){lastEv=e[0];addMsg(e[0],e[1],e[2])} });
   onTel(prevSg);
  }catch(e){ /* the link check below reports it */ }
  clearTimeout(to); inflight=false;
  if(urgent){urgent=false;tick()}
 };
 const cmd=async(c,v)=>{
  try{const r=await fetch('/cmd?c='+c+(v!==undefined?'&v='+v:'')+'&t='+(seq++),{cache:'no-store'});const j=await r.json();if(j.ok){apply(j);onTel(T.sg)}else{addMsg(0,'cmdfail')}return j.ok}catch(e){return 0}
 };
 const loop=()=>{ tick(); setTimeout(loop,(active||hold)?70:220); };
 const getOut=()=>{
  let x=0,y=0;
  if(!blockRelease){
   if(src==='stick'){ if(js.on){x=js.x;y=js.y}else{x=kb.x;y=kb.y} }
   else if(hold){x=gyo.x;y=gyo.y}
  }
  out.x=Math.round(cl(x,-100,100)); out.y=Math.round(cl(y,-100,100)); active=(out.x!==0||out.y!==0); return out;
 };
 const kick=()=>{ if(inflight)urgent=true; else tick() };

 /* ---------- joystick ---------- */
 let src='stick';
 const js={x:0,y:0,on:false,id:null}; const pad=$('pad'),knob=$('knob');
 const setKnob=(dx,dy)=>{knob.style.transform='translate('+dx+'px,'+dy+'px)'};
 const padMove=e=>{
  const b=pad.getBoundingClientRect(),R=b.width/2,k=knob.getBoundingClientRect().width/2,max=R-k*0.55;
  let dx=e.clientX-(b.left+R),dy=e.clientY-(b.top+R); const d=Math.hypot(dx,dy); if(d>max){dx*=max/d;dy*=max/d}
  js.x=Math.round(dx/max*100); js.y=Math.round(-dy/max*100); setKnob(dx,dy); showXY(js.x,js.y);
 };
 const padEnd=()=>{ if(!js.on)return; js.on=false;js.id=null;js.x=js.y=0;knob.classList.remove('drag');setKnob(0,0);showXY(0,0);blockRelease=false;kick() };
 pad.addEventListener('pointerdown',e=>{ if(js.on)return; js.on=true;js.id=e.pointerId;pad.setPointerCapture(e.pointerId);knob.classList.add('drag');e.preventDefault();padMove(e);kick() });
 pad.addEventListener('pointermove',e=>{ if(js.on&&e.pointerId===js.id){e.preventDefault();padMove(e)} });
 ['pointerup','pointercancel','lostpointercapture'].forEach(n=>pad.addEventListener(n,e=>{ if(e.pointerId===js.id||n==='lostpointercapture')padEnd() }));
 const showXY=(x,y)=>{$('xv').textContent=x;$('yv').textContent=y};
 /* keyboard (laptop) */
 const kb={x:0,y:0,keys:{}};
 const kbUpd=()=>{ const k=kb.keys;kb.y=((k.ArrowUp||k.w)?100:0)-((k.ArrowDown||k.s)?100:0);kb.x=((k.ArrowRight||k.d)?100:0)-((k.ArrowLeft||k.a)?100:0);if(kb.x&&kb.y){kb.x*=.7;kb.y*=.7}showXY(Math.round(kb.x),Math.round(kb.y));if(!kb.x&&!kb.y&&!js.on)blockRelease=false};
 addEventListener('keydown',e=>{ if(/input|textarea/i.test((e.target.tagName||'')))return; const k=e.key.length===1?e.key.toLowerCase():e.key; if(['ArrowUp','ArrowDown','ArrowLeft','ArrowRight','w','a','s','d'].includes(k)){kb.keys[k]=1;kbUpd();e.preventDefault();kick()}});
 addEventListener('keyup',e=>{const k=e.key.length===1?e.key.toLowerCase():e.key;if(kb.keys[k]){delete kb.keys[k];kbUpd();kick()}});
 /* safety: page hidden / lost focus = release everything */
 const releaseAll=()=>{ kb.keys={};kbUpd();padEnd();holdEnd();kick() };
 document.addEventListener('visibilitychange',()=>{ if(document.hidden)releaseAll() }); addEventListener('blur',releaseAll); addEventListener('pagehide',releaseAll);

 /* ---------- gyroscope (phone tilt) ---------- */
 const gyo={on:false,x:0,y:0,p:0,r:0,p0:0,r0:0,have:false,evs:0,fx:0,fy:0};
 const FULL=25,DZ=5;
 const angleNow=()=>{ if(window.__angle)return window.__angle(); const a=(screen.orientation&&screen.orientation.angle!=null)?screen.orientation.angle:(window.orientation||0); return ((a%360)+360)%360 };
 const onOri=e=>{
  if(e.beta==null||e.gamma==null)return; gyo.evs++;
  const b=e.beta*Math.PI/180,g=e.gamma*Math.PI/180;
  // gravity direction in the phone's own axes, then in the SCREEN's axes (so landscape also works)
  const gx=Math.sin(g)*Math.cos(b),gy=-Math.sin(b),gz=-Math.cos(b)*Math.cos(g); let sx,sy; const a=angleNow();
  if(a===90){sx=-gy;sy=gx}else if(a===180){sx=-gx;sy=-gy}else if(a===270){sx=gy;sy=-gx}else{sx=gx;sy=gy}
  gyo.p=Math.atan2(-gz,-sy)*180/Math.PI;           // + = top of the screen tilted away from you
  gyo.r=Math.atan2(sx,Math.hypot(sy,gz))*180/Math.PI; // + = tilted to the right
  gyo.have=true; if(!gyo.set){gyo.p0=gyo.p;gyo.r0=gyo.r;gyo.set=true}
  gyoCalc();
 };
 const curve=d=>{const a=Math.abs(d);if(a<DZ)return 0;const t=Math.min(1,(a-DZ)/(FULL-DZ));return Math.sign(d)*Math.pow(t,1.2)*100};
 const gyoCalc=()=>{
  let dp=gyo.p-gyo.p0,dr=gyo.r-gyo.r0; const ty=curve(dp),tx=curve(dr);
  gyo.fx+=(tx-gyo.fx)*.45; gyo.fy+=(ty-gyo.fy)*.45;
  gyo.x=Math.round(gyo.fx);gyo.y=Math.round(gyo.fy);
  $('gtv').textContent=Math.round(dr)+'°/'+Math.round(dp)+'°';
  $('gxv').textContent=hold?gyo.x:0;$('gyv').textContent=hold?gyo.y:0;
 };
 const gstat=(t,k)=>{const g=$('gst');g.textContent=t;g.className=k||''};
 const secMsg=()=>gstat('المتصفح مش بيدّي حسّاس الميل لصفحة http عادية (لازم HTTPS). ده قيد من المتصفح مش عطل في العربية.\nعلى أندرويد Chrome: افتح chrome://flags/#unsafely-treat-insecure-origin-as-secure ← فعّله ← اكتب http://192.168.4.1 ← Relaunch ← ارجع للصفحة.\nعلى iPhone مفيش حل بسيط: استخدم العصا.','badm');
 const diagnose=()=>{
  if(gyo.evs>0)return;
  if(!window.isSecureContext) secMsg();
  else gstat('الحسّاس ما بعتش قراءات. اتأكد إن الموبايل فيه جيروسكوب وإن إذن «الحركة والاتجاه» مسموح للمتصفح.','badm');
 };
 $('gyOn').onclick=async()=>{
  const D=window.DeviceOrientationEvent;
  if(!D){ if(!window.isSecureContext){secMsg();return} gstat('المتصفح ده ما بيدعمش حسّاس الميل. استخدم العصا.','badm');return }
  try{ if(typeof D.requestPermission==='function'){ const r=await D.requestPermission(); if(r!=='granted'){gstat('رفضت الإذن. افتح إعدادات المتصفح وسمح بـ «الحركة والاتجاه» وحاول تاني.','badm');return} } }
  catch(e){ if(!window.isSecureContext)secMsg(); else gstat('الإذن اترفض. افتح إعدادات المتصفح وسمح بـ «الحركة والاتجاه» وحاول تاني، أو استخدم العصا.','badm'); return }
  if(!gyo.on){gyo.on=true;addEventListener('deviceorientation',onOri)}
  gyo.evs=0;gyo.set=false; gstat('بنستنى قراءات الحسّاس…'); setTimeout(()=>{ if(gyo.evs>0){gstat('الحسّاس شغّال ✔ امسك الموبايل مريح واضغط «ثابت»، وبعدين اضغط واثبت على المربع.','good');$('gyZero').disabled=false}else diagnose() },1500);
 };
 $('gyZero').onclick=()=>{gyo.p0=gyo.p;gyo.r0=gyo.r;gyo.set=true;gyo.fx=gyo.fy=0;gstat('تمام. دي بقت الوضع الثابت. اضغط واثبت على المربع وميّل.','good')};
 const hb=$('hold');
 const holdStart=e=>{ if(!gyo.have||hold)return; hold=true;hb.classList.add('on');hb.setPointerCapture&&hb.setPointerCapture(e.pointerId);e.preventDefault();kick() };
 const holdEnd=()=>{ if(!hold)return; hold=false;hb.classList.remove('on');gyo.fx=gyo.fy=0;gyo.x=gyo.y=0;$('gxv').textContent=0;$('gyv').textContent=0;blockRelease=false;kick() };
 hb.addEventListener('pointerdown',holdStart);['pointerup','pointercancel','lostpointercapture'].forEach(n=>hb.addEventListener(n,holdEnd));
 $('tabs').addEventListener('click',e=>{ const b=e.target.closest('button');if(!b)return; src=b.dataset.m; releaseAll();
  [...$('tabs').children].forEach(x=>x.classList.toggle('on',x===b)); $('stickBox').style.display=src==='stick'?'':'none'; $('gyBox').classList.toggle('show',src==='gyro');
  $('ctlhint').textContent=src==='stick'?'قدّام = فوق':'ميّل لقدّام = تمشي'; });

 /* ---------- buttons ---------- */
 $('arm').onclick=()=>{ blockRelease=false; cmd(T.ra&&T.s==='OFF'?'arm':'stop') };
 const segBtn=(id,c)=>{ $(id).addEventListener('click',e=>{const b=e.target.closest('button');if(b)cmd(c,b.dataset.v)}) };
 segBtn('swF','fast');segBtn('swA','assist');segBtn('swS','sweep');
 document.querySelectorAll('[data-turn]').forEach(b=>b.onclick=()=>cmd('turn',b.dataset.turn));
 document.querySelectorAll('[data-lk]').forEach(b=>b.onclick=()=>{$('lk').value=b.dataset.lk;lookSend()});
 $('tt').onclick=()=>cmd('turntest'); $('mtest').onclick=()=>cmd('motortest');
 $('sv').onclick=async()=>{ try{const j=await (await fetch('/cal?d='+encodeURIComponent($('dg').value))).json(); if(j.ok){addMsg(0,'cal',j.v);$('dg').value=90;KN.turn_dps&&(KN.turn_dps.v=j.v);buildKs()} else{ $('calc').textContent='اعمل «اختبار لفّة ٩٠°» الأول، وبعدين اكتب الزاوية.' } }catch(e){} };
 let lkT=0,lkPend=false; const lookSend=()=>{ const v=+$('lk').value; $('lkv').textContent=v===0?'قدّام':(v>0?'يمين ':'شمال ')+Math.abs(v)+'°'; const now=Date.now(); if(now-lkT<120){ if(!lkPend){lkPend=true;setTimeout(()=>{lkPend=false;lookSend()},130)} return } lkT=now; cmd('look',v) };
 $('lk').addEventListener('input',lookSend);
 let spT; $('spd').addEventListener('input',()=>{ $('spdv').textContent=$('spd').value+'%'; clearTimeout(spT); spT=setTimeout(()=>setKnobV('speed',+$('spd').value),200) });
 $('vseg').addEventListener('click',e=>{const b=e.target.closest('button');if(!b)return;V.mode=b.dataset.v;[...$('vseg').children].forEach(x=>x.classList.toggle('on',x===b))});
 document.addEventListener('click',e=>{ const q=e.target.closest('.q'); if(!q)return; const hd=q.closest('.hd')||q.closest('b')||q.parentElement; const nx=hd.nextElementSibling; if(nx&&nx.classList.contains('tip')){nx.remove();return} const t=document.createElement('div');t.className='tip';t.textContent=q.dataset.t;hd.after(t) });

 /* ---------- settings ---------- */
 const G=[['السرعة',['speed','fast_speed','ramp_up','ramp_down','ramp_stop','fast_ramp']],['الدفة',['turn_gain','pivot_gain','deadzone']],['Collision Assist',['assist_slow','assist_stop','blind_speed']],['لفّة ٩٠°',['turn_speed','turn_dps']],['ظبط العربية',['trim_left','trim_right','swap_sides','servo_flip']],['أمان ورادار',['lease_ms','sweep_range','sweep_step']]];
 const AR={speed:['حد السرعة %','أقصى قوة والعصا لآخرها'],fast_speed:['أقصى سرعة في FAST %',''],ramp_up:['نعومة البدء','أقل = أنعم وأقل انزلاق'],ramp_down:['سرعة التخفيف','أعلى = أسرع'],ramp_stop:['سرعة الوقوف عند ترك العصا','أعلى = وقوف أقصر وأعنف'],fast_ramp:['نعومة البدء في FAST',''],
  turn_gain:['قوة اللفّ وأنت ماشي %','أعلى = لفّة أحدّ'],pivot_gain:['قوة اللفّ حوالين نفسها %',''],deadzone:['المنطقة الميتة %','رعشة الإصبع ما تحرّكش'],
  assist_slow:['يبدأ يهدّي عند (سم)','أكبر = أبكر'],assist_stop:['يقف عند (سم)','أكبر = أأمن'],blind_speed:['سرعة الحذر لما مفيش صدى %','أرض واسعة فاضية؟ زوّدها لحد ١٠٠'],
  turn_speed:['قوة اللفّة الدقيقة %','لو غيّرتها اعمل ضبط اللفّة تاني'],turn_dps:['درجة/ثانية (turn_dps)','الأفضل تضبطه من «ضبط اللفّة»'],
  trim_left:['تعديل الشمال %','العربية بتجرّ يمين؟ قلّله'],trim_right:['تعديل اليمين %','بتجرّ شمال؟ قلّله'],swap_sides:['قلب الموتورات يمين/شمال','1 لو اللفّ معكوس'],servo_flip:['قلب السيرفو','1 لو «يمين» بيبص شمال'],
  lease_ms:['مهلة الأمان (ms)','بعدها العربية تقف لو الأوامر وقفت'],sweep_range:['مدى الرادار °',''],sweep_step:['خطوة الرادار °','أصغر = أبطأ']};
 const setKnobV=async(n,v)=>{ try{const j=await (await fetch('/set?n='+n+'&v='+v)).json(); if(j.ok){KN[n].v=j.v;syncKnob(n)}}catch(e){} };
 const syncKnob=n=>{ const k=KN[n]; if(!k)return; const r=document.querySelector('[data-kn="'+n+'"]'); if(r){r.value=k.v;r.nextElementSibling&&0} const vv=document.querySelector('[data-kv="'+n+'"]'); if(vv)vv.textContent=k.v; if(n==='speed'){$('spd').value=k.v;$('spdv').textContent=k.v+'%'} };
 const buildKs=async()=>{
  try{ const ks=await (await fetch('/k')).json(); ks.forEach(k=>KN[k.n]=k); }catch(e){ return }
  const box=$('ks'); box.innerHTML='';
  G.forEach(g=>{ const h=document.createElement('div');h.className='gt';h.textContent=g[0].toUpperCase&&/[a-z]/i.test(g[0])?g[0].toUpperCase():g[0];box.append(h);
   g[1].forEach(n=>{ const k=KN[n]; if(!k)return; const d=document.createElement('div');d.className='k';
    d.innerHTML='<div class=hd><b></b><span><span class=num data-kv="'+n+'"></span><button class=rs title="الرقم الأصلي">↺</button></span></div><input type=range><p class=cap></p>';
    d.querySelector('b').textContent=(AR[n]?AR[n][0]:n)+'  ('+n+')'; d.querySelector('.cap').textContent=AR[n]?AR[n][1]:'';
    const r=d.querySelector('input');r.min=k.lo;r.max=k.hi;r.value=k.v;r.dataset.kn=n; d.querySelector('[data-kv]').textContent=k.v;
    r.oninput=()=>d.querySelector('[data-kv]').textContent=r.value; r.onchange=()=>setKnobV(n,+r.value); d.querySelector('.rs').onclick=()=>setKnobV(n,k.def); box.append(d) }) });
  syncKnob('speed');
 };

 /* ---------- UI from telemetry ---------- */
 const SN={OFF:'مقفول',READY:'جاهزة',DRIVE:'بتمشي',TURN:'بتلف',TEST:'فحص موتورات'};
 const sw=(id,v)=>[...$(id).children].forEach(b=>{b.classList.toggle('on',+b.dataset.v===v);b.classList.toggle('r',+b.dataset.v===0&&v===0&&id==='swA')});
 const fmtUp=s=>Math.floor(s/60)+':'+String(s%60).padStart(2,'0');
 const onTel=prevSg=>{
  const off=T.s==='OFF';
  $('arm').textContent=T.ra?(off?'▶ شغّل التحكم':'■ وقّف'):'■ وقفة طوارئ'; $('arm').classList.toggle('on',!off); $('vbox').classList.toggle('isoff',off);
  $('cA').classList.toggle('on',!!T.as); $('cF').classList.toggle('on',!!T.f); $('cB').style.display=(T.as&&T.b&&(T.s==='DRIVE'||Math.abs(T.sa-90)<=12))?'':'none'; $('cB').classList.add('warn');
  sw('swF',T.f);sw('swA',T.as);sw('swS',T.sw);
  if(document.activeElement!==$('lk')){$('lk').value=T.lk}
  $('lkv').textContent=T.lk===0?'قدّام':(T.lk>0?'يمين ':'شمال ')+Math.abs(T.lk)+'°';
  $('stt').textContent=SN[T.s]||T.s; $('stt2').textContent=T.s==='DRIVE'?(T.k<100&&T.as&&!T.b?'المساعد بيهدّي':''):'';
  const d=T.d; $('dist').textContent=d>0?d:'--'; const big=$('big'); big.className='ov big'+(d>0&&d<=T.stp+5?' near':d>0&&d<=T.slw?' mid':'');
  $('distc').textContent=d>0?(T.as?'المساعد: يقف عند '+T.stp+' سم':'قدّام السونار'):(T.b&&T.as?'السونار مش سامع صدى':'مفيش صدى قدّام');
  $('r1').textContent=d>0?d+' cm':'--'; $('r2').textContent=T.sa+'°'; $('r3').textContent=SN[T.s]||T.s; $('r4').textContent=(T.as?T.k:'—')+(T.as?'%':''); $('r5').textContent=rtt?rtt+' ms':'--'; $('r6').textContent=fmtUp(T.up);
  $('lv').textContent=T.tl+'%'; $('rv').textContent=T.tr+'%'; const bar=(el,v)=>{el.style.left=v>=0?'50%':(50+v/2)+'%';el.style.width=Math.abs(v)/2+'%'}; bar($('lb'),T.tl);bar($('rb'),T.tr);
  $('dpsv').textContent=T.dps+'°/s'; $('ageb').textContent='gap '+T.gap+'ms';
  $('asc').textContent='بيهدّي من '+(T.slw)+' سم ويقف عند '+(T.stp)+' سم'+(T.f?' (FAST: أبكر ١٠ سم)':'')+'.';
  $('spdc').textContent=T.f?'FAST شغّال: السرعة القصوى بقت '+(KN.fast_speed?KN.fast_speed.v:100)+'%':'أقصى سرعة لما العصا لآخرها.';
  $('spd').disabled=!!T.f; $('spd').style.opacity=T.f?.4:1;
  $('calc').textContent=T.cal?'خلّص الاختبار. اكتب الزاوية الحقيقية واضغط «سجّل».':'';
  if(T.cal) $('cal').open=true;
  if(T.sg!==prevSg) addPing();
 };
 const linkCheck=()=>{
  const age=Date.now()-lastOk; const st=age<700?'ok':age<1500?'slow':'bad';
  if(st!==link){ link=st; $('dot').className='dot '+st; $('lost').classList.toggle('show',st==='bad'); if(st==='bad'){blockRelease=js.on||hold||active; releaseSoft()} }
 };
 const releaseSoft=()=>{ /* the car will stop by itself; we also stop sending a push */ };
 setInterval(linkCheck,250); setInterval(()=>{ if(log.length)drawLog() },5000);

 /* ---------- the virtual view (canvas, no libraries) ---------- */
 const V={mode:'3d',t:0,x:0,y:0,h:0,trail:[],pts:[],ray:null,last:0};
 const CAMS={'3d':{pitch:31,b:82,h:64},top:{pitch:90,b:-26,h:160}};
 const cv=$('cv'),cx=cv.getContext('2d'); let W=640,H=480,FOC=600;
 const fit=()=>{ const r=cv.getBoundingClientRect(),dpr=Math.min(2,window.devicePixelRatio||1); W=Math.max(200,Math.round(r.width*dpr));H=Math.max(150,Math.round(r.height*dpr)); if(cv.width!==W||cv.height!==H){cv.width=W;cv.height=H} FOC=W*0.95 };
 const CMS=60,CAR={L:26,W:15,SY:11};
 const camNow=()=>{ const a=CAMS['3d'],b=CAMS.top,t=V.t; const l=(x,y)=>x+(y-x)*t; return {pitch:l(a.pitch,b.pitch),b:l(a.b,b.b),h:l(a.h,b.h)} };
 const toCar=(wx,wy)=>{ const dx=wx-V.x,dy=wy-V.y,s=Math.sin(V.h),c=Math.cos(V.h); return [dx*c-dy*s,dx*s+dy*c] };
 const toWorld=(X,Y)=>{ const s=Math.sin(V.h),c=Math.cos(V.h); return [V.x+X*c+Y*s,V.y-X*s+Y*c] };
 let cam=null;
 const P=(X,Y,Z)=>{ const rx=X,ry=Y+cam.b,rz=Z-cam.h,p=cam.pitch*Math.PI/180,cp=Math.cos(p),sp=Math.sin(p); return {rx,dp:ry*cp-rz*sp,up:ry*sp+rz*cp} };
 const S=p=>[W/2+FOC*p.rx/p.dp,H*0.62-FOC*p.up/p.dp];
 const NEAR=4;
 const seg=(a,b,cb)=>{ // clip a line (camera space) to the near plane, then draw
  if(a.dp<NEAR&&b.dp<NEAR)return; let A=a,B=b;
  if(A.dp<NEAR){const t=(NEAR-A.dp)/(B.dp-A.dp);A={rx:A.rx+(B.rx-A.rx)*t,up:A.up+(B.up-A.up)*t,dp:NEAR}}
  if(B.dp<NEAR){const t=(NEAR-B.dp)/(A.dp-B.dp);B={rx:B.rx+(A.rx-B.rx)*t,up:B.up+(A.up-B.up)*t,dp:NEAR}}
  const s1=S(A),s2=S(B); cb(s1,s2,Math.min(A.dp,B.dp));
 };
 const line3=(p,q,col,w,al)=>{ seg(P(p[0],p[1],p[2]||0),P(q[0],q[1],q[2]||0),(a,b,dp)=>{cx.globalAlpha=al*cl(1.15-dp/420,.05,1);cx.strokeStyle=col;cx.lineWidth=w;cx.beginPath();cx.moveTo(a[0],a[1]);cx.lineTo(b[0],b[1]);cx.stroke()}) };
 const poly3=(pts,fill,al)=>{ // polygon (all points in front of the near plane)
  const q=pts.map(p=>P(p[0],p[1],p[2]||0)); if(q.some(v=>v.dp<NEAR))return; cx.globalAlpha=al;cx.fillStyle=fill;cx.beginPath();q.forEach((v,i)=>{const s=S(v);i?cx.lineTo(s[0],s[1]):cx.moveTo(s[0],s[1])});cx.closePath();cx.fill() };
 const shade=(hex,f)=>{ const n=parseInt(hex.slice(1),16),r=(n>>16)&255,g=(n>>8)&255,b=n&255; return 'rgb('+Math.round(r*f)+','+Math.round(g*f)+','+Math.round(b*f)+')' };
 const box=(c,sz,col,yaw)=>{ // box centred at c=[X,Y,Z], size [sx,sy,sz], optional yaw (deg, clockwise)
  const hx=sz[0]/2,hy=sz[1]/2,hz=sz[2]/2,cs=Math.cos((yaw||0)*Math.PI/180),sn=Math.sin((yaw||0)*Math.PI/180);
  const V8=[];for(let i=0;i<8;i++){const x=(i&1?hx:-hx),y=(i&2?hy:-hy),z=(i&4?hz:-hz);V8.push([c[0]+x*cs+y*sn,c[1]-x*sn+y*cs,c[2]+z])}
  const F=[[[0,1,3,2],0.55,'b'],[[4,5,7,6],1.15,'t'],[[0,1,5,4],.8,'s'],[[2,3,7,6],.95,'f'],[[0,2,6,4],.7,'l'],[[1,3,7,5],.62,'r']]; // bottom,top,back,front,left,right
  const pr=V8.map(v=>P(v[0],v[1],v[2])); if(pr.some(p=>p.dp<NEAR))return;
  F.map(f=>{const d=f[0].reduce((s,i)=>s+pr[i].dp,0)/4;return {f,d}}).sort((a,b)=>b.d-a.d).forEach(o=>{ if(o.f[2]==='b')return;
   cx.globalAlpha=1;cx.fillStyle=shade(col,o.f[1]);cx.strokeStyle='#000a';cx.lineWidth=1;cx.beginPath();o.f[0].forEach((i,k)=>{const s=S(pr[i]);k?cx.lineTo(s[0],s[1]):cx.moveTo(s[0],s[1])});cx.closePath();cx.fill();cx.stroke() });
 };
 const addPing=()=>{
  const yaw=(90-T.sa)*Math.PI/180; const r=T.sd>0?T.sd:null;
  V.ray={yaw,r,t:performance.now(),ang:T.sa};
  if(r!==null){ const X=r*Math.sin(yaw),Y=CAR.SY+r*Math.cos(yaw); const w=toWorld(X,Y); V.pts.push({x:w[0],y:w[1],t:performance.now()}); if(V.pts.length>140)V.pts.shift() }
 };
 const frame=ts=>{
  requestAnimationFrame(frame); const dt=Math.min(.1,(ts-V.last)/1000||0.016); V.last=ts; fit();
  // camera blend + virtual motion (from the motor numbers)
  V.t+=((V.mode==='top'?1:0)-V.t)*Math.min(1,dt*7); cam=camNow();
  if(link!=='bad'){ const l=T.tl,r=T.tr; const v=(l+r)/2/100*CMS, w=((l-r)/2)/Math.max(30,T.ts)*T.dps; // cm/s and deg/s (clockwise = +)
   V.h+=w*Math.PI/180*dt; V.x+=v*Math.sin(V.h)*dt; V.y+=v*Math.cos(V.h)*dt; if((l||r)&&(!V.trail.length||Math.hypot(V.x-V.trail[V.trail.length-1][0],V.y-V.trail[V.trail.length-1][1])>3)){V.trail.push([V.x,V.y]);if(V.trail.length>220)V.trail.shift()} }
  // background
  const g=cx.createLinearGradient(0,0,0,H);g.addColorStop(0,'#07090b');g.addColorStop(.5,'#10141a');g.addColorStop(1,'#171c22');cx.globalAlpha=1;cx.fillStyle=g;cx.fillRect(0,0,W,H);
  // floor grid (world-fixed so you can SEE the car move)
  const gs=20,R=320; const gx0=Math.floor((V.x-R)/gs),gx1=Math.ceil((V.x+R)/gs),gy0=Math.floor((V.y-R)/gs),gy1=Math.ceil((V.y+R)/gs);
  for(let i=gx0;i<=gx1;i++){const maj=i%5===0;const a=toCar(i*gs,V.y-R),b=toCar(i*gs,V.y+R);line3([a[0],a[1],0],[b[0],b[1],0],maj?'#ffd21f':'#5b6573',maj?1.4:1,maj?.34:.22)}
  for(let j=gy0;j<=gy1;j++){const maj=j%5===0;const a=toCar(V.x-R,j*gs),b=toCar(V.x+R,j*gs);line3([a[0],a[1],0],[b[0],b[1],0],maj?'#ffd21f':'#5b6573',maj?1.4:1,maj?.34:.22)}
  // trail
  for(let i=1;i<V.trail.length;i++){const a=toCar(V.trail[i-1][0],V.trail[i-1][1]),b=toCar(V.trail[i][0],V.trail[i][1]);line3([a[0],a[1],.2],[b[0],b[1],.2],'#ffd21f',2.5,.2+.5*i/V.trail.length)}
  // Assist lines: where the car will slow / stop (measured from the sonar)
  if(T.as){ const w=14; line3([-w,CAR.SY+T.slw,.1],[w,CAR.SY+T.slw,.1],'#ffb020',2,.55); line3([-w,CAR.SY+T.stp,.1],[w,CAR.SY+T.stp,.1],'#ff4a3a',3,.8); poly3([[-w,CAR.SY+T.stp,0],[w,CAR.SY+T.stp,0],[w,CAR.SY+T.slw,0],[-w,CAR.SY+T.slw,0]],'#ff4a3a',.07) }
  // sonar cone + ray
  const now=performance.now(); const yawS=(90-T.sa)*Math.PI/180;
  const so=[0,CAR.SY,5.5]; const reach=(V.ray&&V.ray.r)?V.ray.r:(T.d>0?T.d:90); const L=Math.min(reach,250);
  const wedge=a=>[Math.sin(yawS+a)*L,CAR.SY+Math.cos(yawS+a)*L,5.5];
  const hit=T.sd>0;
  poly3([so,wedge(-.14),wedge(0),wedge(.14)],hit?'#ffd21f':'#62b6ff',.13);
  line3(so,wedge(0),hit?'#ffd21f':'#62b6ff',1.6,.85);
  // remembered obstacle points (fade after 12 s)
  V.pts=V.pts.filter(p=>now-p.t<12000);
  const pp=V.pts.map(p=>{const c=toCar(p.x,p.y);return {X:c[0],Y:c[1],a:1-(now-p.t)/12000}}).sort((a,b)=>b.Y-a.Y);
  pp.forEach(p=>{ const near=Math.hypot(p.X,p.Y-CAR.SY)<T.stp+4; line3([p.X,p.Y,0],[p.X,p.Y,7],near?'#ff4a3a':'#ffd21f',2.2,.85*p.a); const t=P(p.X,p.Y,7); if(t.dp>NEAR){const s=S(t);cx.globalAlpha=p.a;cx.fillStyle=near?'#ff4a3a':'#fff3b0';cx.beginPath();cx.arc(s[0],s[1],Math.max(2,FOC*1.3/t.dp),0,7);cx.fill()} });
  // the car (blocks)
  const hw=CAR.W/2; const wy=6;
  [[-1,-1],[1,-1],[-1,1],[1,1]].forEach(o=>box([o[0]*(hw+0.4),o[1]*wy,3.25],[2.6,6.6,6.5],'#e9b814'));
  box([0,0,6.2],[CAR.W-3.4,CAR.L,4.4],'#3b4048');
  box([0,-3,10.4],[CAR.W-6,13,3.8],'#2a2f35');
  box([0,0,8.5],[3,CAR.L-1,.5],'#ffd21f');
  box([0,CAR.L/2-2.2,9],[CAR.W-5,3,1.4],'#20252b');
  box([0,CAR.SY,9.5],[3.4,3.4,2.2],'#171a1e');
  box([0,CAR.SY,12],[6.2,2.4,2.8],'#14171a',90-T.sa); // the sonar head turns with the servo
  // headlights (eyes of the sonar)
  [-1.5,1.5].forEach(e=>{ const yw=(90-T.sa)*Math.PI/180; const X=e*Math.cos(yw)+1.3*Math.sin(yw),Y=CAR.SY+(-e*Math.sin(yw)+1.3*Math.cos(yw)); const p=P(X,Y,12); if(p.dp>NEAR){const s=S(p);cx.globalAlpha=1;cx.fillStyle='#9fb4c4';cx.beginPath();cx.arc(s[0],s[1],Math.max(1.5,FOC*.95/p.dp),0,7);cx.fill()} });
  // end ring where the sonar hit
  if(hit){ const r=T.sd; const X=r*Math.sin(yawS),Y=CAR.SY+r*Math.cos(yawS); const ring=[];for(let i=0;i<=20;i++){const a=i/20*Math.PI*2;ring.push(P(X+Math.cos(a)*3,Y+Math.sin(a)*3,.2))} if(!ring.some(p=>p.dp<NEAR)){cx.globalAlpha=.95;cx.strokeStyle='#ffd21f';cx.lineWidth=2;cx.beginPath();ring.forEach((p,i)=>{const s=S(p);i?cx.lineTo(s[0],s[1]):cx.moveTo(s[0],s[1])});cx.stroke()} }
  cx.globalAlpha=1;
 };
 window.MS={T,V,KN,get link(){return link},get hold(){return hold},gyo,tick,cmd,out:()=>out,log};
 fit();requestAnimationFrame(frame);
 buildKs();loop();
})();
</script></body></html>)HTML";
// <<PAGE-END>>

// ---- the answers the car gives ------------------------------------------------
void sendJson(const String& body) {
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", body.c_str());
}
void sendBad() { sendJson("{\"ok\":0}"); }   // 200 + ok:0 (a 4xx would put red errors in the phone's console)

// The live numbers (answer of /d and /cmd). Short key names keep it small and fast.
String liveJson(unsigned long lastSeen, bool ok) {
  String j = "{\"ok\":"; j += ok ? 1 : 0;
  j += ",\"s\":\""; j += stateName(); j += "\"";
  j += ",\"as\":"; j += assistOn ? 1 : 0;
  j += ",\"f\":"; j += fastOn ? 1 : 0;
  j += ",\"ra\":"; j += REQUIRE_ARM ? 1 : 0;
  j += ",\"sw\":"; j += sweepOn ? 1 : 0;
  j += ",\"lk\":"; j += lookDeg;
  j += ",\"d\":"; j += (fwdCm > 0 && (millis() - fwdAt) < 600) ? (int)(fwdCm + 0.5f) : -1;
  j += ",\"b\":"; j += assistBlind ? 1 : 0;
  j += ",\"k\":"; j += (int)(assistK * 100 + 0.5f);
  j += ",\"sa\":"; j += servoAngle;
  j += ",\"sd\":"; j += (sonarCm > 0) ? (int)(sonarCm + 0.5f) : -1;
  j += ",\"sg\":"; j += (unsigned long)sonarSeq;
  j += ",\"sr\":"; j += servoReady(millis()) ? 1 : 0;
  j += ",\"l\":"; j += unitToPercent(curL);
  j += ",\"r\":"; j += unitToPercent(curR);
  j += ",\"tl\":"; j += rawOn ? rawL : unitToPercent(curL);
  j += ",\"tr\":"; j += rawOn ? rawR : unitToPercent(curR);
  j += ",\"dps\":"; j += TURN_DPS;
  j += ",\"ts\":"; j += TURN_SPEED;
  j += ",\"cal\":"; j += calWait ? 1 : 0;
  j += ",\"stp\":"; j += ASSIST_STOP_CM + (fastOn ? FAST_EXTRA_CM : 0);
  j += ",\"slw\":"; j += ASSIST_SLOW_CM + (fastOn ? FAST_EXTRA_CM : 0);
  j += ",\"up\":"; j += (unsigned long)(millis() / 1000);
  j += ",\"gap\":"; j += (int)(loopGapMax + 0.5f); loopGapMax = 0;
  j += ",\"ev\":[";
  int sent = 0;
  unsigned long first = (evNext > (unsigned long)EV_MAX) ? evNext - EV_MAX : 1;
  if (lastSeen + 1 > first) first = lastSeen + 1;
  for (unsigned long id = first; id < evNext && sent < 6; id++, sent++) {
    const CarEvent& e = events[id % EV_MAX];
    if (sent) j += ",";
    j += "["; j += (unsigned long)e.id; j += ",\""; j += e.code; j += "\","; j += e.arg; j += "]";
  }
  j += "]}";
  return j;
}
void pageRoot() { server.send_P(200, "text/html; charset=utf-8", PAGE); }
void pageDrive() {                                 // /d?x=..&y=..&e=<last message id seen>
  String x = server.arg("x"), y = server.arg("y"), e = server.arg("e");
  x.trim(); y.trim(); e.trim();
  String out;
  {                                                // the lock is held only while the car's variables are touched, never while the network is used
    Lock lk;
    const uint32_t now = millis();
    lastLinkAt = now; linkSeen = true;
    if (isNumber(x) && isNumber(y)) setDriveCmd((int)x.toInt(), (int)y.toInt(), now);
    out = liveJson(isNumber(e) ? (unsigned long)e.toInt() : 0, true);
  }
  sendJson(out);
}
void pageKnobs() {                                 // /k : the settings list
  String j = "[";
  Lock lk;
  for (int i = 0; i < KNOB_COUNT; i++) {
    if (i) j += ",";
    j += "{\"n\":\""; j += knobs[i].name;
    j += "\",\"v\":"; j += *knobs[i].value;
    j += ",\"lo\":"; j += knobs[i].lo;
    j += ",\"hi\":"; j += knobs[i].hi;
    j += ",\"def\":"; j += knobs[i].def; j += "}";
  }
  j += "]";
  sendJson(j);                                     // (small: the settings list is only read once when the page opens)
}
void pageSet() {                                   // /set?n=name&v=number
  String v = server.arg("v"), name = server.arg("n"); v.trim();
  int oldV = 0, newV = 0; bool good;
  {
    Lock lk;
    lastLinkAt = millis(); linkSeen = true;
    good = isNumber(v) && setKnob(name, (int)v.toInt(), oldV, newV);
    if (good) { Serial.print(F("[PHONE] ")); Serial.print(name); Serial.print(F(": ")); Serial.print(oldV); Serial.print(F(" -> ")); Serial.println(newV); }
  }
  if (!good) { sendBad(); return; }
  sendJson(String("{\"ok\":1,\"v\":") + newV + "}");
}
void pageCal() {                                   // /cal?d=80  ("the 90 degree test really turned 80 degrees")
  String d = server.arg("d"); d.trim();
  int oldV = 0, newV = 0; bool good;
  {
    Lock lk;
    lastLinkAt = millis(); linkSeen = true;
    good = isNumber(d) && setTurnCal((int)d.toInt(), oldV, newV);
    if (good) { Serial.print(F("[PHONE] turn_dps: ")); Serial.print(oldV); Serial.print(F(" -> ")); Serial.println(newV); }
  }
  if (!good) { sendBad(); return; }
  sendJson(String("{\"ok\":1,\"v\":") + newV + "}");
}
void pageCmd() {                                   // /cmd?c=arm|stop|turn|turntest|motortest|assist|fast|sweep|look&v=..
  const String c = server.arg("c");
  String vs = server.arg("v"); vs.trim();
  const bool hasV = isNumber(vs);
  const int v = hasV ? (int)vs.toInt() : 0;
  String out;
  {
  Lock lk;
  const uint32_t now = millis();
  lastLinkAt = now; linkSeen = true;
  bool ok = true;
  if (c == "arm")            armCar(now, "armed_phone");
  else if (c == "stop")      disarmCar(now, "stopped_phone");
  else if (c == "turn")      ok = hasV && (abs(v) == 90 || abs(v) == 180) && startTurn(v, false, now);
  else if (c == "turntest")  ok = startTurn(90, true, now);
  else if (c == "motortest") ok = startMotorTest(now);
  else if (c == "assist")    { if (hasV) { assistOn = (v != 0); addEvent(assistOn ? "assist_on" : "assist_off"); } else ok = false; }
  else if (c == "fast")      { if (hasV) { fastOn = (v != 0); addEvent(fastOn ? "fast_on" : "fast_off"); } else ok = false; }
  else if (c == "sweep")     { if (hasV) sweepOn = (v != 0); else ok = false; }
  else if (c == "look")      { if (hasV) setLook(v); else ok = false; }
  else ok = false;
  out = liveJson(0xFFFFFFFFUL / 2, ok);            // events are fetched by /d only: here we ask for none
  }
  sendJson(out);
}

void webTask(void* arg) {
  (void)arg;
  for (;;) { server.handleClient(); vTaskDelay(1); }
}
void wifiBegin() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP(WIFI_NAME, WIFI_PASS, WIFI_CHANNEL, 0, 2);   // visible, at most 2 phones
  WiFi.setSleep(false);                             // no Wi-Fi power-saving naps: the phone answers faster
  if (WIFI_LOW_POWER) WiFi.setTxPower(WIFI_POWER_11dBm);   // optional gentler radio (see WIFI_LOW_POWER)
  server.on("/", HTTP_GET, pageRoot);
  server.on("/d", HTTP_GET, pageDrive);
  server.on("/k", HTTP_GET, pageKnobs);
  server.on("/set", HTTP_GET, pageSet);
  server.on("/cal", HTTP_GET, pageCal);
  server.on("/cmd", HTTP_GET, pageCmd);
  server.begin();
#if WEB_IN_TASK
  xTaskCreatePinnedToCore(webTask, "web", 8192, NULL, 1, NULL, 0);   // the phone is served on core 0, driving stays on core 1
#endif
  Serial.print(F("[WIFI] join '")); Serial.print(WIFI_NAME); Serial.print(F("' then open http://"));
  Serial.println(WiFi.softAPIP().toString());
}
#if WEB_IN_TASK
void wifiServe(uint32_t) {}                        // the web task does it
#else
void wifiServe(uint32_t now) {                     // called from loop() ONLY when WEB_IN_TASK is 0
  static uint32_t last = 0;
  if (now - last < (uint32_t)WIFI_SERVE_MS) return;
  last = now;
  server.handleClient();
}
#endif
#else
void wifiBegin() {}
void wifiServe(uint32_t) {}
#endif
