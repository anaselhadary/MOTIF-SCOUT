// ============================================================================
//  MOTIF SCOUT  -  LINE FOLLOWER  (clean, simple version)
//
//  Board : ESP32          Driver : L298N (EN = speed, IN1/IN2 = direction)
//  Sensors: 3 x IR (left, centre, right)        No sonar code at all in this file.
//
//  THE WHOLE IDEA (read this once, then the code is easy):
//
//     The 3 sensors give a pattern. 1 = the sensor sees the black line.
//
//        left centre right
//          0     1     0     -> line is in the middle  -> go STRAIGHT
//          1     1     0     -> line drifts to the left  -> turn left, softly
//          0     1     1     -> line drifts to the right -> turn right, softly
//          1     0     0     -> line is far left   -> turn left, HARD
//          0     0     1     -> line is far right  -> turn right, HARD
//          0     0     0     -> line lost -> keep turning toward the side where
//                               we saw the line last, until we find it again
//          1     1     1     -> black everywhere   -> keep doing what we did
//                               (it is also the finish bar, see section 2)
//
//     The car keeps turning until the pattern is 0 1 0 again, then it drives
//     straight. That is all. No PID, no maths.
//
//  HOW TO CHANGE THINGS: only edit SECTION 1 (numbers at the top).
//  You can also change most of them WITHOUT uploading: open the Serial Monitor
//  (115200) and type  name value  (example:  straight 60 ). Type  help.
// ============================================================================

#include <Arduino.h>

// ============================================================================
//  SECTION 1 - SETTINGS YOU MAY CHANGE
//  Speeds are in PERCENT of full motor power (0 to 100).
//  A NEGATIVE speed means that wheel turns BACKWARDS (needed for sharp turns).
// ============================================================================

// ---- Speed on the straight -------------------------------------------------
int SPEED_STRAIGHT  = 55;  // pattern 010. Higher = faster lap, but the car loses the
                           // line more easily. Lower = calmer. Try 45...70.

// ---- Soft turn (pattern 110 or 011): the line is only slightly off ----------
int TURN_SOFT_OUTER = 55;  // the wheel on the OUTSIDE of the turn
int TURN_SOFT_INNER = 30;  // the wheel on the INSIDE (smaller = turns more)

// ---- Hard turn (pattern 100 or 001, or line lost) ---------------------------
int TURN_HARD_OUTER = 45;  // outside wheel (forward)
int TURN_HARD_INNER = -38; // inside wheel. Negative = goes backwards = the car
                           // spins on the spot. Closer to 0 = wider, lazier turn.

// ---- If a hard turn takes too long, push harder -----------------------------
int BOOST_AFTER_MS  = 250; // hard turning for longer than this (milliseconds)...
int BOOST_OUTER     = 65;  // ...switches to this outside speed
int BOOST_INNER     = -55; // ...and this inside speed (stronger spin)

// ---- Safety: give up if the line is not found ------------------------------
int LOST_STOP_MS    = 2500;// line lost for this long (ms) -> stop and show red LED

// ---- Smoothness -------------------------------------------------------------
int RAMP_PER_SEC    = 1500; // how fast a wheel may change speed (percent per second).
                           // LOWER = smoother, no jerks, less wheel slip, but a
                           // slower reaction. HIGHER = sharper reaction, more jerk.
int MIN_MOVE        = 30;  // motors do not move under about 28 %. Any speed that is
                           // not 0 is raised to at least this number.

// ---- Fix a car that drifts to one side on a straight (percent, 100 = normal) -
int TRIM_LEFT       = 100; // left motors faster than right?  lower this (e.g. 97)
int TRIM_RIGHT      = 100; // right motors faster than left?  lower this (e.g. 97)

// ---- Things that depend on how the car is built (change only if needed) -----
const bool BLACK_IS_HIGH   = true;  // true : sensor gives HIGH on black line (our car)
                                    // false: sensor gives LOW  on black line
const bool REVERSE_LEFT    = true;  // true = left motors were wired so that
const bool REVERSE_RIGHT   = true;  //        "forward" must be flipped (our car)
                                    // If a side drives BACKWARDS, flip that one.
const bool GO_IS_SWITCH    = true;  // true : GO pin is an ON/OFF switch (our car)
                                    // false: GO pin is a push button (press = start/stop)
const int  SERVO_ANGLE     = 90;    // the sonar servo is only held straight ahead

// ---- Finish line (see section 2 for how it works) ---------------------------
const bool STOP_AT_FINISH  = true;  // false = never stop by itself at a black bar
const int  FINISH_ARM_MS   = 2000;  // ignore finish rules during the first 2 seconds
const int  HAND_STOP_MS    = 600;   // all three black for this long = stop
                                    // (a quick test: hold black paper under the car)

// ---- Reading the sensors ----------------------------------------------------
const int  LOOP_MS         = 5;     // the car "thinks" every 5 ms
const int  FILTER_READS    = 2;     // a pattern must be seen this many times in a row
const int  PRINT_MS        = 250;   // status line on Serial, 0 = off

// ============================================================================
//  SECTION 2 - HOW THE CAR STOPS
//    * Line ends after a black bar (1 1 1 then 0 0 0)  = finish line  -> stop, green.
//    * All three black for HAND_STOP_MS               = stop.
//    * Line lost for LOST_STOP_MS (and no bar before) = "lost"       -> stop, red.
//    * Switch OFF (or button pressed again)           = stop at once.
//  To start again: switch OFF, then ON.  (With a push button: press once to clear, press again to start.)
// ============================================================================


// ============================================================================
//  SECTION 3 - PINS (same wiring as before - do not change)
// ============================================================================
const uint8_t PIN_ENA = 25, PIN_IN1 = 26, PIN_IN2 = 27;   // LEFT  motors (front + rear together)
const uint8_t PIN_ENB = 13, PIN_IN3 = 32, PIN_IN4 = 33;   // RIGHT motors (front + rear together)
const uint8_t PIN_IR_L = 34, PIN_IR_C = 35, PIN_IR_R = 39;// IR sensors
const uint8_t PIN_GO = 21;                                // ON/OFF switch to GND
const uint8_t PIN_SERVO = 18;
const uint8_t PIN_LED_GREEN = 16, PIN_LED_RED = 17;
const uint8_t PIN_BUZZER = 19;                            // kept silent
const uint8_t BUZZER_OFF_LEVEL = HIGH;                    // our buzzer module is "active LOW"


// ============================================================================
//  SECTION 4 - THE CODE.  You do not need to change anything below this line.
// ============================================================================

// The 4 situations the car can be in. (Declared up here on purpose: the Arduino IDE
// needs types before the first function that uses them.)
enum State { IDLE, RUNNING, FINISHED, LOST };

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

// Drive one side. percent: +100 forward ... -100 backward, 0 = stop.
void driveSide(uint8_t en, uint8_t ch, uint8_t in1, uint8_t in2, int percent, bool reversed) {
  if (reversed) percent = -percent;
  const bool forward = percent > 0;
  int a = abs(percent); if (a > 100) a = 100;
  if (a == 0) {                                   // stop: both direction pins LOW, no power
    digitalWrite(in1, LOW); digitalWrite(in2, LOW); pwmWrite(en, ch, 0); return;
  }
  digitalWrite(in1, forward ? HIGH : LOW);
  digitalWrite(in2, forward ? LOW : HIGH);
  pwmWrite(en, ch, (uint32_t)(a * ((1 << MOTOR_BITS) - 1) / 100));
}

// What the motors are really doing right now (moves slowly toward the target).
float nowLeft = 0, nowRight = 0;      // percent
int   targetLeft = 0, targetRight = 0;// percent, set by the line logic

int fixSpeed(float v, int trim) {     // trim + "motors don't move under MIN_MOVE"
  v = v * trim / 100.0f;
  if (v > 0 && v < MIN_MOVE) v = MIN_MOVE;
  if (v < 0 && v > -MIN_MOVE) v = -MIN_MOVE;
  if (v > 100) v = 100;
  if (v < -100) v = -100;
  return (int)(v + (v >= 0 ? 0.5f : -0.5f));
}

void motorsStopNow() {
  nowLeft = nowRight = 0; targetLeft = targetRight = 0;
  driveSide(PIN_ENA, 2, PIN_IN1, PIN_IN2, 0, REVERSE_LEFT);
  driveSide(PIN_ENB, 3, PIN_IN3, PIN_IN4, 0, REVERSE_RIGHT);
}

// Called every LOOP_MS: move the real speed a small step toward the target.
// This is what makes the car smooth (no sudden jumps, less wheel slip).
void motorsUpdate() {
  const float step = RAMP_PER_SEC * LOOP_MS / 1000.0f;
  float dl = targetLeft  - nowLeft;   if (dl >  step) dl =  step; if (dl < -step) dl = -step;
  float dr = targetRight - nowRight;  if (dr >  step) dr =  step; if (dr < -step) dr = -step;
  nowLeft += dl; nowRight += dr;
  const int l = (nowLeft  == 0) ? 0 : fixSpeed(nowLeft,  TRIM_LEFT);
  const int r = (nowRight == 0) ? 0 : fixSpeed(nowRight, TRIM_RIGHT);
  driveSide(PIN_ENA, 2, PIN_IN1, PIN_IN2, l, REVERSE_LEFT);
  driveSide(PIN_ENB, 3, PIN_IN3, PIN_IN4, r, REVERSE_RIGHT);
}

// ---- 4.2  Sensors ------------------------------------------------------------
// Returns the pattern as a number 0..7:  left=4, centre=2, right=1
//   010 -> 2     110 -> 6     011 -> 3     100 -> 4     001 -> 1     000 -> 0     111 -> 7
bool seesBlack(uint8_t pin) { return (digitalRead(pin) == HIGH) == BLACK_IS_HIGH; }

int readPattern() {
  return (seesBlack(PIN_IR_L) ? 4 : 0) | (seesBlack(PIN_IR_C) ? 2 : 0) | (seesBlack(PIN_IR_R) ? 1 : 0);
}

int stablePattern = 0;               // the pattern we trust (seen FILTER_READS times in a row)
int lastRead = 0, sameCount = 0;
void updatePattern() {
  const int p = readPattern();
  if (p == lastRead) { if (sameCount < 1000) sameCount++; } else { lastRead = p; sameCount = 1; }
  if (sameCount >= FILTER_READS) stablePattern = p;
}

// ---- 4.3  Start / stop switch ------------------------------------------------
bool goStable = false, goLast = false; uint32_t goChange = 0; bool goPressedEvent = false;
bool buttonLatch = false;            // only used when GO_IS_SWITCH = false

void updateGo(uint32_t now) {        // reads GO with a 30 ms debounce
  goPressedEvent = false;
  const bool raw = (digitalRead(PIN_GO) == LOW);         // closed to GND = ON / pressed
  if (raw != goLast) { goLast = raw; goChange = now; }
  if (raw != goStable && now - goChange >= 30) { goStable = raw; if (raw) goPressedEvent = true; }
}
bool wantRun() {                     // does the person want the car to run?
  if (GO_IS_SWITCH) return goStable;
  if (goPressedEvent) buttonLatch = !buttonLatch;
  return buttonLatch;
}

// ---- 4.4  The line logic -----------------------------------------------------
State state = IDLE;
bool armed = false;                  // true after we saw the switch OFF (so power-up with switch ON does not start)

int  lastSide = 0;                   // -1 = line was last seen on the left, +1 = on the right
uint32_t runStart = 0;
uint32_t goodSince = 0;              // last time the pattern was 010, 110 or 011 (a "good" pattern)
uint32_t lostSince = 0;              // when pattern became 000 (0 = not lost now)
uint32_t barSince = 0;               // when pattern became 111 (0 = not now)
uint32_t lineSince = 0;              // when a normal line pattern started (0 = not now)
bool sawBar = false;                 // a black bar was seen and nothing else since
const char* action = "-";            // text shown on Serial

void setTarget(int l, int r, const char* what) { targetLeft = l; targetRight = r; action = what; }

void stopRun(State why, const char* text) {
  motorsStopNow();
  state = why;
  armed = false;                     // to start again: switch OFF, then ON (button: press to clear, press to start)
  digitalWrite(PIN_LED_GREEN, why == FINISHED ? HIGH : LOW);
  digitalWrite(PIN_LED_RED,   why == LOST     ? HIGH : LOW);
  Serial.print(F("[STOP] ")); Serial.println(text);
}

void goIdle() {
  motorsStopNow(); state = IDLE;
  digitalWrite(PIN_LED_GREEN, LOW); digitalWrite(PIN_LED_RED, LOW);
}

void startRun(uint32_t now) {
  if (stablePattern == 0) {          // no line under the car: do not start
    stopRun(LOST, "no line under the sensors - put the car on the line, then switch OFF and ON");
    return;
  }
  state = RUNNING; runStart = now; goodSince = now; lostSince = 0; barSince = 0; lineSince = 0; sawBar = false;
  lastSide = 0; nowLeft = nowRight = 0;
  setTarget(SPEED_STRAIGHT, SPEED_STRAIGHT, "START");
  digitalWrite(PIN_LED_GREEN, HIGH); digitalWrite(PIN_LED_RED, LOW);
  Serial.println(F("[START]"));
}

// The brain. Looks at the pattern and sets the wheel targets.
void followLine(uint32_t now) {
  const int p = stablePattern;
  const bool armedFinish = STOP_AT_FINISH && (now - runStart >= (uint32_t)FINISH_ARM_MS);

  // ----- bar bookkeeping (all three black) -----
  if (p == 7) {
    if (barSince == 0) barSince = now;
    if (now - barSince >= 30) sawBar = true;
    if (armedFinish && now - barSince >= (uint32_t)HAND_STOP_MS) { stopRun(FINISHED, "all three sensors black"); return; }
  } else {
    barSince = 0;
  }
  // If a normal line pattern comes back and STAYS for 30 ms, the line goes on after the
  // black part: it was a corner, not the finish. (One short flicker does not count.)
  if (p == 2 || p == 6 || p == 3 || p == 4 || p == 1) {
    if (lineSince == 0) lineSince = now;
    if (now - lineSince >= 30) sawBar = false;
  } else {
    lineSince = 0;
  }

  // ----- lost bookkeeping -----
  if (p == 0) { if (lostSince == 0) lostSince = now; } else lostSince = 0;
  if (p == 2 || p == 6 || p == 3) goodSince = now;    // good patterns: the turn is under control

  switch (p) {
    case 2:  // 010  line in the middle
      setTarget(SPEED_STRAIGHT, SPEED_STRAIGHT, "STRAIGHT");
      break;

    case 6:  // 110  line a little to the LEFT -> soft left (left wheel slower)
      lastSide = -1;
      setTarget(TURN_SOFT_INNER, TURN_SOFT_OUTER, "SOFT-LEFT");
      break;
    case 3:  // 011  line a little to the RIGHT -> soft right
      lastSide = +1;
      setTarget(TURN_SOFT_OUTER, TURN_SOFT_INNER, "SOFT-RIGHT");
      break;

    case 4:  // 100  line far LEFT -> hard left
      lastSide = -1;
      if (now - goodSince >= (uint32_t)BOOST_AFTER_MS) setTarget(BOOST_INNER, BOOST_OUTER, "BOOST-LEFT");
      else                                              setTarget(TURN_HARD_INNER, TURN_HARD_OUTER, "HARD-LEFT");
      break;
    case 1:  // 001  line far RIGHT -> hard right
      lastSide = +1;
      if (now - goodSince >= (uint32_t)BOOST_AFTER_MS) setTarget(BOOST_OUTER, BOOST_INNER, "BOOST-RIGHT");
      else                                              setTarget(TURN_HARD_OUTER, TURN_HARD_INNER, "HARD-RIGHT");
      break;

    case 0:  // 000  nothing under the sensors
      if (STOP_AT_FINISH && sawBar && armedFinish) { stopRun(FINISHED, "finish line (black bar, then nothing)"); return; }
      if (lastSide == 0) { stopRun(LOST, "line lost and no direction known"); return; }
      if (now - lostSince >= (uint32_t)LOST_STOP_MS) { stopRun(LOST, "line lost: not found again"); return; }
      // keep turning toward the side where the line was last seen
      if (now - goodSince >= (uint32_t)BOOST_AFTER_MS) {
        if (lastSide < 0) setTarget(BOOST_INNER, BOOST_OUTER, "SEARCH-BOOST-LEFT");
        else              setTarget(BOOST_OUTER, BOOST_INNER, "SEARCH-BOOST-RIGHT");
      } else {
        if (lastSide < 0) setTarget(TURN_HARD_INNER, TURN_HARD_OUTER, "SEARCH-LEFT");
        else              setTarget(TURN_HARD_OUTER, TURN_HARD_INNER, "SEARCH-RIGHT");
      }
      break;

    default: // 111 or 101: unusual -> keep doing what we were doing (targets stay as they are)
      action = "HOLD";
      break;
  }
}

// ---- 4.5  Serial commands (change settings without uploading) ----------------
struct Knob { const char* name; int* value; int lo, hi; };
Knob knobs[] = {
  {"straight",   &SPEED_STRAIGHT,  0, 100}, {"soft_out",  &TURN_SOFT_OUTER, 0, 100}, {"soft_in",   &TURN_SOFT_INNER, -100, 100},
  {"hard_out",   &TURN_HARD_OUTER, 0, 100}, {"hard_in",   &TURN_HARD_INNER, -100, 100},
  {"boost_ms",   &BOOST_AFTER_MS,  0, 5000},{"boost_out", &BOOST_OUTER,     0, 100}, {"boost_in",  &BOOST_INNER, -100, 100},
  {"lost_ms",    &LOST_STOP_MS,    200, 20000}, {"ramp",    &RAMP_PER_SEC,   50, 5000}, {"min_move", &MIN_MOVE, 0, 60},
  {"trim_left",  &TRIM_LEFT,       70, 100},  {"trim_right", &TRIM_RIGHT,    70, 100},
};
const int KNOB_COUNT = sizeof(knobs) / sizeof(knobs[0]);

void printSettings() {
  for (int i = 0; i < KNOB_COUNT; i++) { Serial.print(knobs[i].name); Serial.print(" = "); Serial.println(*knobs[i].value); }
}
void handleLine(String s) {
  s.trim(); s.toLowerCase();
  if (s.length() == 0) return;
  if (s == "help" || s == "?") {
    Serial.println(F("Type:  name value   (example: straight 60).  'show' lists all names and values."));
    Serial.println(F("Changes last until you reset the car. Write good numbers into the .ino to keep them."));
    return;
  }
  if (s == "show") { printSettings(); return; }
  const int sp = s.indexOf(' ');
  if (sp < 0) { Serial.println(F("? type: name value   or  help")); return; }
  const String name = s.substring(0, sp); const int v = s.substring(sp + 1).toInt();
  for (int i = 0; i < KNOB_COUNT; i++) {
    if (name == knobs[i].name) {
      const int old = *knobs[i].value;
      *knobs[i].value = constrain(v, knobs[i].lo, knobs[i].hi);
      Serial.print(name); Serial.print(": "); Serial.print(old); Serial.print(" -> "); Serial.println(*knobs[i].value);
      return;
    }
  }
  Serial.println(F("? unknown name. Type 'show'."));
}
String serialBuf = "";
void readSerial() {
  while (Serial.available()) {
    const char c = (char)Serial.read();
    if (c == '\n' || c == '\r') { handleLine(serialBuf); serialBuf = ""; }
    else if (serialBuf.length() < 40) serialBuf += c;
  }
}

// ---- 4.6  setup and loop -----------------------------------------------------
const char* stateName() {
  switch (state) { case IDLE: return "IDLE"; case RUNNING: return "RUN"; case FINISHED: return "FINISHED"; default: return "LOST"; }
}
void printStatus(uint32_t now) {
  static uint32_t last = 0;
  if (PRINT_MS == 0 || now - last < (uint32_t)PRINT_MS) return;
  last = now;
  const int p = stablePattern;
  Serial.print(F("IR=")); Serial.print((p >> 2) & 1); Serial.print((p >> 1) & 1); Serial.print(p & 1);
  Serial.print(F("  ")); Serial.print(stateName()); Serial.print(F("  ")); Serial.print(action);
  Serial.print(F("  L=")); Serial.print((int)nowLeft); Serial.print(F(" R=")); Serial.println((int)nowRight);
}

void setup() {
  Serial.begin(115200);
  delay(100);
  // pins
  pinMode(PIN_IN1, OUTPUT); pinMode(PIN_IN2, OUTPUT); pinMode(PIN_IN3, OUTPUT); pinMode(PIN_IN4, OUTPUT);
  pinMode(PIN_IR_L, INPUT); pinMode(PIN_IR_C, INPUT); pinMode(PIN_IR_R, INPUT);
  pinMode(PIN_GO, INPUT_PULLUP);
  goStable = goLast = (digitalRead(PIN_GO) == LOW);   // switch already ON at power-up? then do NOT start
  pinMode(PIN_LED_GREEN, OUTPUT); pinMode(PIN_LED_RED, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT); digitalWrite(PIN_BUZZER, BUZZER_OFF_LEVEL);
  // PWM: the servo gets its channel first (it uses its own timer), then the two motor sides
  pwmAttach(PIN_SERVO, 0, 50, 14);
  pwmAttach(PIN_ENA, 2, MOTOR_HZ, MOTOR_BITS);
  pwmAttach(PIN_ENB, 3, MOTOR_HZ, MOTOR_BITS);
  motorsStopNow();
  // hold the servo straight ahead (544..2400 microseconds = 0..180 degrees)
  const float us = 544 + (2400 - 544) * (SERVO_ANGLE / 180.0f);
  pwmWrite(PIN_SERVO, 0, (uint32_t)(us / 20000.0f * 16383 + 0.5f));
  Serial.println(F("\n[BOOT] MOTIF SCOUT line follower. Type 'help'."));
  Serial.println(F("Switch ON = go, OFF = stop. Check IR= below by moving the car over the line (1 = black)."));
}

void loop() {
  static uint32_t lastTick = 0;
  const uint32_t now = millis();
  readSerial();
  if (now - lastTick < (uint32_t)LOOP_MS) return;
  lastTick = now;

  updatePattern();
  updateGo(now);

  const bool run = wantRun();
  if (!run) {                                   // switch OFF
    armed = true;
    if (state != IDLE) goIdle();
  } else if (state == IDLE && armed) {          // switch just turned ON
    startRun(now);
  }

  if (state == RUNNING) { followLine(now); motorsUpdate(); }
  printStatus(now);
}
