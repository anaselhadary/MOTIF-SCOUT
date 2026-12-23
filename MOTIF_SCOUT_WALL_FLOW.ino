// ============================================================================
//  MOTIF SCOUT  -  WALL FLOW  (Explore only: drives CONTINUOUSLY, steers by how close the walls are, no stop-and-scan)
//
//  Board : ESP32     Driver : L298N (EN = speed, IN1/IN2 = direction)
//  Sensors: ONE ultrasonic (HC-SR04) on a servo.  NO line sensors.
//
//  THE IDEA (the car "feels" the corridor instead of stopping to think):
//     1. The servo keeps SWEEPING all the time: right, right-ahead, ahead, left-ahead, left, and back (5 directions).
//        Every reading is kept with its direction, so one sonar works like five sonars that refresh in turn.
//     2. From the 5 readings we get: how far is the way ahead, how close is the wall on the LEFT, how close on the RIGHT.
//     3. STEERING = the difference between the two sides.  Closer wall on the left -> push a little to the right, and the
//        closer it is, the harder we push. A centred car goes straight. The push is made with the SPEED DIFFERENCE of the
//        two sides (outer side keeps the speed, inner side slows, stops or reverses for a sharp turn).
//     4. SPEED drops as the way ahead gets short. We never wait, we never "scan and decide".
//     5. If the way ahead is closed (less than STOP_CM) the car SPINS toward the more open side and keeps spinning until the way
//        ahead is open again, plus a small extra angle (so its corner clears the wall). That extra angle uses TURN_DPS.
//
//  THE NUMBERS YOU NEED:
//     SPEED_FWD : cruising speed.           STEER_GAIN : how hard it pushes away from a wall (100 = normal).
//     SWEEP_DEG : how far the servo looks to each side from the middle (30..75).
//     TURN_DPS  : makes the spin angles real (use  turncal ). Everything else is already set.
//  All numbers can be changed WITHOUT uploading: Serial Monitor (115200) -> type  name value  (example: speed 45 ), or use the
//  phone page (SECTION 5). They are saved in the car's flash.
// ============================================================================

#include <Arduino.h>
#include <Preferences.h>

// ============================================================================
//  SECTION 1 - SETTINGS YOU MAY CHANGE
//  Speeds are PERCENT of full motor power (0..100). Distances are in cm.
// ============================================================================
int SPEED_FWD   = 50;   // أقصى سرعة مشي. أعلى = أسرع لكن رد الفعل أقل وقت. [35 .. 80]
int STEER_GAIN  = 100;  // قوة الابتعاد عن الحيطة (100 = عادي). لو بتحك في الحيطان زوّدها، لو بتتهزّ يمين وشمال قلّلها. [30 .. 200]
int SWEEP_DEG   = 60;   // أقصى زاوية يبصّها السيرفو لكل جهة من النص. أكبر = يشوف أوسع لكن التحديث أبطأ. [30 .. 75]
int LOOK_MS     = 30;   // كام ملّي ثانية يستنّى السيرفو في كل زاوية قبل القراءة (المشي ما بيقفش). أكبر = قراءة أهدى وأدق لكن مسح أبطأ. [0 .. 300]
int SERVO_DMS   = 22;   // كام «عُشر ملّي ثانية» السيرفو محتاجها لكل درجة (22 = 2.2 مللي/درجة). لو السيرفو أبطأ (بيرجف أو بيتأخر): كبّرها. بتعدّل وقت الانتظار بعد كل حركة. [10 .. 100]
int TURN_DPS    = 90;   // درجات/ثانية فعلية وقت اللفّ في المكان. بتتضبط بالأمر turncal (شوف الدليل). [30 .. 400]

int STOP_CM     = 14;   // لو الطريق قدّام أقل من كده: لفّ في المكان ناحية الجهة الأوسع. [14 .. 40]
int SPEED_TURN  = 60;   // قوة اللفّ في المكان. لو غيّرتها اعمل turncal تاني. [55 .. 80]
int TRIM_LEFT   = 100;  // العربية بتجرّ لليمين؟ قلّل ده (مثلاً 97). [70 .. 100]
int TRIM_RIGHT  = 100;  // العربية بتجرّ لليسار؟ قلّل ده (مثلاً 97). [70 .. 100]
int SWAP_SIDES  = 1;    // 1 = قلب موتورات اليمين مع الشمال. [0 أو 1]
int SERVO_FLIP  = 0;    // 1 = قلب اتجاه السيرفو. [0 أو 1]
int RUN_LIMIT_S = 0;    // وقف تلقائي بعد كام ثانية. 0 = لا يقف. [0 .. 3600]

// ---- Fixed values (you do not need to touch them) ------------------------------
const int SPEED_SLOW     = 40;     // lowest cruising speed (below about 30 the car does not move)
const int SLOW_EXTRA_CM  = 45;     // we slow down from STOP_CM + this
const int RAMP_PER_SEC   = 900;    // smoothness of speed changes (percent per second)
const int SCAN_WAIT_MS   = 8;      // extra wait after the servo arrives (kept very short: the servo never stops sweeping)
const int NOECHO_CM      = 15;     // a direction without an echo (slanted wall) counts as only this far
const int TIP_HOLD_MS    = 600;    // after a side wall ends, keep straight this long (the car must pass the wall's tip before turning around it)
const int BIAS_CM        = 5;     // the push toward the open side starts only this close to the wall ahead (earlier = the car cuts the inner corner)
const int NEAR_CLIP_CM   = 22;     // a wall farther than this on a side is ignored by the steering
const float HALF_LANE_CM = 9.0f;   // a slanted ray counts as "blocking the way ahead" only if it is this close to the car's centre line (parallel side walls are the steering's job)
const int PIVOT_EXTRA_DEG= 0;      // after the way ahead opens, keep spinning this much more
const int WARM_SAMPLES   = 6;      // after a spin the old readings are wrong: collect this many fresh ones before steering hard

// ---- Things that depend on how the car is built (change only if needed) -------
const bool REVERSE_LEFT  = true;   // true = left motors wired so "forward" must be flipped (our car)
const bool REVERSE_RIGHT = true;   // same for the right side. If a side drives BACKWARDS flip it.
const bool GO_IS_SWITCH  = true;   // true : GO pin is an ON/OFF switch (our car); false: push button
const int  MIN_MOVE      = 30;     // motors do not move under about 28 %: any speed is raised to this

// ---- Phone panel over Wi-Fi (SECTION 5) ---------------------------------------
#define WIFI_PANEL 1                       // 1 = the car makes its own Wi-Fi + a page for the phone; 0 = off
const char* WIFI_NAME = "MOTIF-WALL";      // the Wi-Fi name you will see on the phone
const char* WIFI_PASS = "scout-2026";      // at least 8 characters. CHANGE IT for your own car.
const bool  WIFI_CAN_START = true;         // false = the phone can only WATCH and TUNE
const int   WIFI_SERVE_MS  = 10;           // answer the phone at most every 10 ms

// ---- Timing (rarely needed) ---------------------------------------------------
const int  LOOP_MS        = 5;      // the car "thinks" every 5 ms
const int  SONAR_MS       = 50;     // a distance reading every 50 ms while driving
const int  BRAKE_MS       = 400;    // stand still after braking (the car stops rolling)
const int  SETTLE_MS      = 300;    // stand still after a turn
const int  PRINT_MS       = 250;    // status line on Serial, 0 = off
const float SERVO_MS_PER_DEG = 2.2f;// how long the servo needs per degree (MG90S)
const int  SERVO_EXTRA_MS = 30;     // + this much extra to settle
const int  MIN_TURN_DEG   = 4;      // a turn smaller than this is skipped (the car cannot turn that exactly)

// ============================================================================
//  SECTION 2 - HOW THE CAR STOPS
//    * Switch OFF (or "stop" on the phone)             -> stops at once.
//    * RUN_LIMIT_S seconds passed (if not 0)           -> stops, green.
//    * Trapped: several scans in a row, each time almost no driving, and
//      three U-turns did not help                      -> stops, RED led.
//  To start again: switch OFF, then ON.
// ============================================================================

// ============================================================================
//  SECTION 3 - PINS (same wiring as the rest of the project - do not change)
// ============================================================================
const uint8_t PIN_ENA = 25, PIN_IN1 = 26, PIN_IN2 = 27;   // LEFT  motors (front + rear together)
const uint8_t PIN_ENB = 13, PIN_IN3 = 32, PIN_IN4 = 33;   // RIGHT motors (front + rear together)
const uint8_t PIN_TRIG = 23, PIN_ECHO = 22;               // ultrasonic (ECHO through the 1k/2k divider)
const uint8_t PIN_SERVO = 18;                             // servo that carries the sonar
const uint8_t PIN_GO = 21;                                // ON/OFF switch to GND
const uint8_t PIN_LED_GREEN = 16, PIN_LED_RED = 17;
const uint8_t PIN_BUZZER = 19;                            // kept silent
const uint8_t BUZZER_OFF_LEVEL = HIGH;                    // our buzzer module is "active LOW"

// ============================================================================
//  SECTION 4 - THE CODE.  You do not need to change anything below this line.
// ============================================================================

// The situations the car can be in. (Declared up here on purpose: the Arduino IDE
// needs types before the first function that uses them.)
enum State { IDLE, DRIVE, BRAKE, SCAN, TURN, SETTLE, STOPPED };

const int MAX_SCAN = 19;             // 180/10 + 1 : the most readings one scan can hold
const int   ECHO_TIMEOUT_US = 18000; // about 3 metres: no echo before this = NO_ECHO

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
// Short-circuit brake (L298N: both IN pins equal + EN on = "fast stop"). Much shorter
// rolling distance than just switching the power off.
void brakeSide(uint8_t en, uint8_t ch, uint8_t in1, uint8_t in2) {
  digitalWrite(in1, LOW); digitalWrite(in2, LOW); pwmWrite(en, ch, (1 << MOTOR_BITS) - 1);
}

float nowLeft = 0, nowRight = 0;      // what the motors really do now (percent)
int   targetLeft = 0, targetRight = 0;// what we want (percent)
bool  braking = false;                // true while the short-circuit brake is on

int fixSpeed(float v, int trim) {     // trim + "motors don't move under MIN_MOVE"
  v = v * trim / 100.0f;
  if (v > 0 && v < MIN_MOVE) v = MIN_MOVE;
  if (v < 0 && v > -MIN_MOVE) v = -MIN_MOVE;
  if (v > 100) v = 100;
  if (v < -100) v = -100;
  return (int)(v + (v >= 0 ? 0.5f : -0.5f));
}
void applyMotors() {
  if (braking) {
    brakeSide(PIN_ENA, 2, PIN_IN1, PIN_IN2);
    brakeSide(PIN_ENB, 3, PIN_IN3, PIN_IN4);
    return;
  }
  const int l = (nowLeft  == 0) ? 0 : fixSpeed(nowLeft,  TRIM_LEFT);
  const int r = (nowRight == 0) ? 0 : fixSpeed(nowRight, TRIM_RIGHT);
  if (SWAP_SIDES) {        // the "left" motors are really on the right pins (and the other way round)
    driveSide(PIN_ENB, 3, PIN_IN3, PIN_IN4, l, REVERSE_RIGHT);
    driveSide(PIN_ENA, 2, PIN_IN1, PIN_IN2, r, REVERSE_LEFT);
  } else {
    driveSide(PIN_ENA, 2, PIN_IN1, PIN_IN2, l, REVERSE_LEFT);
    driveSide(PIN_ENB, 3, PIN_IN3, PIN_IN4, r, REVERSE_RIGHT);
  }
}
void motorsFreeStop() { braking = false; nowLeft = nowRight = 0; targetLeft = targetRight = 0; applyMotors(); }
void motorsBrake()    { nowLeft = nowRight = 0; targetLeft = targetRight = 0; braking = true; applyMotors(); }
void driveNow(int l, int r) {         // set both sides at once, no ramp (used for turns)
  braking = false; nowLeft = targetLeft = l; nowRight = targetRight = r; applyMotors();
}
void setTarget(int l, int r) { braking = false; targetLeft = l; targetRight = r; }
void motorsUpdate() {                 // every LOOP_MS: move toward the target with a small step (smooth start)
  if (braking) return;
  const float step = RAMP_PER_SEC * LOOP_MS / 1000.0f;
  float dl = targetLeft  - nowLeft;   if (dl >  step) dl =  step; if (dl < -step) dl = -step;
  float dr = targetRight - nowRight;  if (dr >  step) dr =  step; if (dr < -step) dr = -step;
  nowLeft += dl; nowRight += dr;
  applyMotors();
}

// ---- 4.2  Servo + sonar -------------------------------------------------------
int servoAngle = 90;                  // where the servo is told to be (0 = right, 90 = ahead, 180 = left)
uint32_t servoReadyAt = 0;            // when the servo has arrived and stopped shaking
void servoGo(int angle, uint32_t now) {
  angle = constrain(angle, 0, 180);
  const int travel = abs(angle - servoAngle);
  const float us = 544 + (2400 - 544) * ((SERVO_FLIP ? 180 - angle : angle) / 180.0f);
  pwmWrite(PIN_SERVO, 0, (uint32_t)(us / 20000.0f * 16383 + 0.5f));
  servoReadyAt = now + (uint32_t)(travel * (constrain(SERVO_DMS, 10, 100) / 10.0f)) + (uint32_t)constrain(LOOK_MS, 0, 300) + (uint32_t)(travel > 0 ? SCAN_WAIT_MS : 0);
  servoAngle = angle;
}
bool servoReady(uint32_t now) { return (int32_t)(now - servoReadyAt) >= 0; }

uint32_t pingCount = 0;               // how many pings were sent (a number you can watch on Serial)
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

// ---- 4.3  Start / stop switch -------------------------------------------------
bool goStable = false, goLast = false; uint32_t goChange = 0; bool goPressedEvent = false;
bool buttonLatch = false;            // only used when GO_IS_SWITCH = false
bool remoteRun = false;              // the phone pressed START. Any change of the real switch clears it.

void updateGo(uint32_t now) {        // reads GO with a 30 ms debounce
  goPressedEvent = false;
  const bool raw = (digitalRead(PIN_GO) == LOW);         // closed to GND = ON / pressed
  if (raw != goLast) { goLast = raw; goChange = now; }
  if (raw != goStable && now - goChange >= 30) { goStable = raw; remoteRun = false; if (raw) goPressedEvent = true; }
}
bool wantRun() {
  if (!GO_IS_SWITCH && goPressedEvent) buttonLatch = !buttonLatch;
  const bool physical = GO_IS_SWITCH ? goStable : buttonLatch;
  return physical || remoteRun;
}

// ---- 4.4  What the sweeping servo remembers + what the car feels ------------------
const int NS = 5;                    // 5 directions: right, right-ahead, ahead, left-ahead, left
int   scanN = NS;
int   scanAng[MAX_SCAN];             // servo angle of each direction (0 = right, 90 = ahead, 180 = left)
float scanCm[MAX_SCAN];              // last distance in cm, -1 = no echo, -2 = not measured yet
uint32_t lastPingAt = 0;
int   cur = 2, seqPos = 0;           // the direction being measured, and the place in the back-and-forth order
const int SEQ[8] = {2, 1, 0, 1, 2, 3, 4, 3};
int   lastTurnDeg = 0;               // +90 = spinning left, -90 = spinning right, 0 = driving
float sideLeft = 0, sideRight = 0, sideAhead = 0;   // what the car feels (cm)
float steerNow = 0;                  // -1 .. +1 (+ = turning left), smoothed
int   warm = 0;                      // fresh readings still needed after a spin
bool  pivoting = false; int pivotDir = 0; uint32_t pivotSince = 0; float pivotExtraLeft = 0; bool pivotOpen = false;
uint32_t pivotOpenAt = 0; float pivFront = -1;

void setAngles() {
  const int mx = constrain(SWEEP_DEG, 30, 75);
  scanAng[0] = 90 - mx; scanAng[1] = 90 - mx / 2; scanAng[2] = 90; scanAng[3] = 90 + mx / 2; scanAng[4] = 90 + mx;
}
float readCm(int i) { return (scanCm[i] > 0) ? scanCm[i] : (scanCm[i] == -2 ? 60.0f : (float)NOECHO_CM); }

// ---- 4.5  The brain: states ---------------------------------------------------
State state = IDLE;
uint32_t stateSince = 0, runStart = 0, driveStart = 0, turnEnd = 0;
bool armed = false;                  // true after we saw the switch OFF (power-up with switch ON does not start)
float fwdCm = -1;                    // the way ahead (cm), for the Serial line
int   cycles = 0;                    // how many spins so far
int   testKind = 0;                  // 0 = normal run, 1 = 90-degree calibration turn, 2 = straight test
int   lastCalDeg = 0;                // the angle the last turncal test commanded
const char* lastResult = "-";        // how the last run ended (the phone page shows it)
uint32_t loopGapMax = 0;             // longest time between two thinking steps while running (ms); ~5 is perfect
bool  settingsDirty = false; uint32_t dirtySince = 0;

void enter(State s, uint32_t now) { state = s; stateSince = now; }

void stopRun(const char* text, bool trapped) {
  motorsBrake();
  state = STOPPED; stateSince = millis(); armed = false; testKind = 0; pivoting = false;
  digitalWrite(PIN_LED_GREEN, trapped ? LOW : HIGH);
  digitalWrite(PIN_LED_RED,   trapped ? HIGH : LOW);
  lastResult = text;
  Serial.print(F("[STOP] ")); Serial.println(text);
}
void goIdle(uint32_t now) {
  motorsFreeStop(); state = IDLE; testKind = 0; pivoting = false;
  servoGo(90, now);
  digitalWrite(PIN_LED_GREEN, LOW); digitalWrite(PIN_LED_RED, LOW);
}

void forgetReadings() { for (int i = 0; i < NS; i++) scanCm[i] = -2; warm = WARM_SAMPLES; }
void startDriving(uint32_t now) {
  setAngles(); forgetReadings(); steerNow = 0; pivoting = false; driveStart = now;
  cur = 2; seqPos = 0; lastPingAt = now;
  servoGo(scanAng[cur], now);
  enter(DRIVE, now);
}
void startRun(uint32_t now) {
  runStart = now; cycles = 0; lastTurnDeg = 0; loopGapMax = 0;
  testKind = 0; lastResult = "RUNNING";
  setAngles(); for (int i = 0; i < NS; i++) scanCm[i] = -2;
  servoGo(90, now);
  digitalWrite(PIN_LED_GREEN, HIGH); digitalWrite(PIN_LED_RED, LOW);
  Serial.println(F("[START]"));
  enter(SETTLE, now);                                   // wait for the servo, then DRIVE
}

// One reading of the sweeping servo, then move the servo to the next direction. While spinning the servo looks straight ahead only.
void senseStep(uint32_t now) {
  if (!servoReady(now) || now - lastPingAt < 15) return;
  lastPingAt = now;
  float cm;
  const bool ok = ping(cm);
  if (pivoting) { pivFront = ok ? cm : -1; return; }       // while spinning the servo stays ahead and measures fast
  scanCm[cur] = ok ? cm : -1;
  if (warm > 0) warm--;
  seqPos = (seqPos + 1) & 7; cur = SEQ[seqPos];
  servoGo(scanAng[cur], now);
}

int shapeWheel(float x) {                                // motors do not move under MIN_MOVE: tiny = 0, small = MIN_MOVE
  const float a = fabsf(x);
  if (a < MIN_MOVE * 0.45f) return 0;
  if (a < MIN_MOVE) return (x > 0) ? MIN_MOVE : -MIN_MOVE;
  return (int)(x + (x >= 0 ? 0.5f : -0.5f));
}

bool leftWasNear = false, rightWasNear = false; uint32_t leftHoldUntil = 0, rightHoldUntil = 0;
void driveLogic(uint32_t now) {
  if (RUN_LIMIT_S > 0 && now - runStart >= (uint32_t)RUN_LIMIT_S * 1000UL) { stopRun("time limit reached", false); return; }
  if (testKind == 2 && now - driveStart >= 3000) { stopRun("straight test finished", false); return; }
  senseStep(now);

  // ---- what the car feels ----
  float ahead = 200.0f, lc = NEAR_CLIP_CM, rc = NEAR_CLIP_CM, openL = 0, openR = 0; int nl = 0, nr = 0;
  for (int i = 0; i < NS; i++) {
    const float off = fabsf((float)(scanAng[i] - 90));
    const bool noEcho = (scanCm[i] == -1);
    const float d = readCm(i);
    const float th = off * 0.0174532925f;
    float lat = d * sinf(th), ahd = d * cosf(th);
    if (noEcho && off >= 45) { lat = (float)NOECHO_CM + 5.0f; ahd = 200.0f; }   // a far side ray that hears nothing = a wall at a slant: it is a side wall, not a blocked way ahead
    if (lat < HALF_LANE_CM) ahead = fminf(ahead, ahd);                    // blocks the lane of the car
    if (scanAng[i] > 90) { openL += d; nl++; } else if (scanAng[i] < 90) { openR += d; nr++; }
    if (fabsf((float)(scanAng[i] - 90)) >= 25) {                         // the outer readings tell the distance of the side walls
      if (scanAng[i] > 90) lc = fminf(lc, fminf(lat, (float)NEAR_CLIP_CM)); else rc = fminf(rc, fminf(lat, (float)NEAR_CLIP_CM));
    }
  }
  openL = nl ? openL / nl : 0; openR = nr ? openR / nr : 0;
  sideLeft = lc; sideRight = rc; sideAhead = ahead; fwdCm = ahead;

  // ---- way ahead closed: spin toward the more open side until it opens, plus a small extra angle ----
  if (!pivoting && ahead < STOP_CM && warm < WARM_SAMPLES - 2) {
    pivoting = true; pivotOpen = false; pivotSince = now;
    pivotDir = (openL >= openR) ? 1 : -1;
    lastTurnDeg = 90 * pivotDir; cycles++;
    servoGo(90, now); pivFront = -1;
    Serial.print(F("[SPIN] way ahead ")); Serial.print((int)ahead); Serial.print(F(" cm, left ")); Serial.print((int)openL);
    Serial.print(F(" right ")); Serial.print((int)openR); Serial.print(pivotDir > 0 ? F(" -> spin LEFT") : F(" -> spin RIGHT"));
    Serial.print(F("  [readings")); for (int i = 0; i < NS; i++) { Serial.print(F(" ")); Serial.print(scanAng[i]); Serial.print(F(":")); Serial.print((int)scanCm[i]); } Serial.println(F("]"));
  }
  if (pivoting) {
    const float f = pivFront;                              // fast front reading (servo ahead), -1 = no echo
    // the front reading must be open for 120 ms in a row, then we keep spinning for PIVOT_EXTRA_DEG more
    if (!pivotOpen) {
      if (f > STOP_CM + 14) { if (pivotOpenAt == 0) pivotOpenAt = now; if (now - pivotOpenAt >= 50) { pivotOpen = true; pivotExtraLeft = (float)PIVOT_EXTRA_DEG / (float)constrain(TURN_DPS, 20, 400) * 1000.0f; pivotOpenAt = now; } }
      else pivotOpenAt = 0;
    } else if (now - pivotOpenAt >= (uint32_t)pivotExtraLeft) {
      pivoting = false; pivotOpenAt = 0; motorsBrake(); forgetReadings(); lastTurnDeg = 0;
      cur = 2; seqPos = 0; servoGo(scanAng[cur], now); steerNow = 0;
      Serial.println(F("[FLOW] way is open again"));
      return;
    }
    if (now - pivotSince > 6000) { stopRun("trapped: spinning did not open a way", true); return; }
    const int p = SPEED_TURN;
    if (pivotDir > 0) driveNow(-p, +p); else driveNow(+p, -p);
    return;
  }

  // ---- steering: the difference between the two sides, plus a push toward the open side when the front gets short ----
  const float slowD = STOP_CM + SLOW_EXTRA_CM;
  float e = (lc - rc) / (lc + rc + 1.0f);                  // + = left wall is farther = steer left
  float bias = 0;
  if (ahead < STOP_CM + BIAS_CM) bias = ((openL >= openR) ? 1.0f : -1.0f) * (1.0f - (ahead - STOP_CM) / (float)BIAS_CM) * 0.9f;
  float sT = constrain(1.0f * STEER_GAIN / 100.0f * e + bias, -1.0f, 1.0f);
  // a wall that just ENDED on one side (a corner tip): do not turn toward that side until the car has driven past the tip
  const bool leftNear = lc < NEAR_CLIP_CM - 4, rightNear = rc < NEAR_CLIP_CM - 4;
  if (leftWasNear && !leftNear)   leftHoldUntil  = now + TIP_HOLD_MS;
  if (rightWasNear && !rightNear) rightHoldUntil = now + TIP_HOLD_MS;
  leftWasNear = leftNear; rightWasNear = rightNear;
  if ((int32_t)(leftHoldUntil - now) > 0 && sT > 0) sT = 0;
  if ((int32_t)(rightHoldUntil - now) > 0 && sT < 0) sT = 0;
  if (testKind == 2) sT = 0;
  if (warm > 0) sT *= 0.4f;                                 // fresh readings still coming in after a spin
  steerNow += (sT - steerNow) * 0.15f;
  float k = constrain((ahead - STOP_CM) / (slowD - STOP_CM), 0.0f, 1.0f);
  float v = SPEED_SLOW + (SPEED_FWD - SPEED_SLOW) * k;
  if (warm > 0) v = MIN_MOVE + 2;
  if (testKind == 2 && ahead < STOP_CM) { stopRun("straight test: wall ahead", false); return; }
  const float a = fabsf(steerNow);
  const float inner = v * (1.0f - 2.0f * a), outer = v;
  const float inn = fmaxf(inner, -0.6f * v);
  const int outI = shapeWheel(outer), inI = shapeWheel(inn);
  if (steerNow >= 0) setTarget(inI, outI); else setTarget(outI, inI);   // + = left: the LEFT wheels are the inner ones
}

void startTurn(int deg, uint32_t now) {                 // only the turncal test uses this
  servoGo(90, now);
  if (deg == 0) { enter(SETTLE, now); return; }
  float ms = fabs((float)deg) / (float)constrain(TURN_DPS, 20, 400) * 1000.0f;
  if (ms > 4000) ms = 4000;
  turnEnd = now + (uint32_t)ms;
  const int p = SPEED_TURN;
  if (deg > 0) driveNow(-p, +p); else driveNow(+p, -p);
  Serial.print(deg > 0 ? F("[TURN] (spin LEFT) ") : F("[TURN] (spin RIGHT) ")); Serial.print(deg); Serial.print(F(" deg for ")); Serial.print((int)ms); Serial.println(F(" ms"));
  enter(TURN, now);
}

void brain(uint32_t now) {
  switch (state) {
    case DRIVE:  driveLogic(now); break;
    case TURN:
      if ((int32_t)(now - turnEnd) >= 0) { motorsBrake(); enter(SETTLE, now); }
      break;
    case SETTLE:
      if (now - stateSince >= (uint32_t)SETTLE_MS && servoReady(now)) {
        motorsFreeStop();
        if (testKind == 1) {
          testKind = 0; lastCalDeg = 90;
          Serial.println(F("[CAL] done. Measure how many degrees the car REALLY turned, then type:  turncal <degrees>"));
          stopRun("turn test finished", false);
        } else startDriving(now);
      }
      break;
    default: break;
  }
}

// ---- 4.6  Serial commands (change settings without uploading) ----------------
struct Knob { const char* name; int* value; int lo, hi, def; };
Knob knobs[] = {
  {"speed",      &SPEED_FWD,     35, 100, 50},  {"steer",      &STEER_GAIN,    30, 200, 100}, {"sweep",      &SWEEP_DEG,     30, 75,  60},  {"look_ms",    &LOOK_MS,       0, 300,  30},  {"servo_dms",  &SERVO_DMS,     10, 100, 22},
  {"turn_dps",   &TURN_DPS,      20, 400, 90},  {"stop_cm",    &STOP_CM,       10, 60,  14},  {"turn_speed", &SPEED_TURN,    40, 100, 60},
  {"trim_left",  &TRIM_LEFT,     70, 100, 100}, {"trim_right", &TRIM_RIGHT,    70, 100, 100},
  {"swap_sides", &SWAP_SIDES,    0, 1,    0},   {"servo_flip", &SERVO_FLIP,    0, 1,    0},  {"run_s",      &RUN_LIMIT_S,   0, 3600, 0},
};
const int KNOB_COUNT = sizeof(knobs) / sizeof(knobs[0]);

Preferences prefs;
void saveSettings() {
  prefs.begin("wallflow", false);
  prefs.putUInt("ver", 1);
  for (int i = 0; i < KNOB_COUNT; i++) prefs.putInt(knobs[i].name, *knobs[i].value);
  prefs.end();
  settingsDirty = false;
  Serial.println(F("[SAVE] settings saved to flash"));
}
void loadSettings() {
  prefs.begin("wallflow", false);
  if (prefs.getUInt("ver", 0) == 1) {
    for (int i = 0; i < KNOB_COUNT; i++) *knobs[i].value = constrain(prefs.getInt(knobs[i].name, *knobs[i].value), knobs[i].lo, knobs[i].hi);
  }
  prefs.end();
}

void printSettings() {
  for (int i = 0; i < KNOB_COUNT; i++) { Serial.print(knobs[i].name); Serial.print(F(" = ")); Serial.println(*knobs[i].value); }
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
      *knobs[i].value = constrain(v, knobs[i].lo, knobs[i].hi);
      newV = *knobs[i].value;
      if (newV != oldV) { settingsDirty = true; dirtySince = millis(); }
      return true;
    }
  }
  return false;
}

// Turn test: the car spins LEFT for the time that belongs to 90 degrees (using TURN_DPS).
bool startTurnTest() {
  if (state != IDLE && state != STOPPED) return false;
  const uint32_t now = millis();
  motorsFreeStop(); armed = false;
  digitalWrite(PIN_LED_GREEN, HIGH); digitalWrite(PIN_LED_RED, LOW);
  testKind = 1; lastResult = "turn test";
  servoGo(90, now);
  Serial.println(F("[CAL] spinning LEFT for the time of 90 degrees. Watch how far it turns. If it spins RIGHT: type  swap_sides 1  (or servo_flip 1 if the car turns the wrong way only in the maze)."));
  startTurn(90, now);
  return true;
}
bool startStraightTest() {
  if (state != IDLE && state != STOPPED) return false;
  const uint32_t now = millis();
  motorsFreeStop(); armed = false; testKind = 2; lastResult = "straight test";
  digitalWrite(PIN_LED_GREEN, HIGH); digitalWrite(PIN_LED_RED, LOW);
  servoGo(90, now); runStart = now;
  Serial.println(F("[TEST] driving straight for 3 s (stops early at a wall). Check if it drifts, then use trim_left / trim_right."));
  enter(SETTLE, now);
  return true;
}
// Motor test: each side alone, then a spin each way (about 9 seconds). Put the car on a stand or in free space.
// It uses the same path as real driving (SWAP_SIDES, REVERSE_*), so it shows exactly what the turns will do.
bool startMotorTest() {
  if (state != IDLE && state != STOPPED) return false;
  motorsFreeStop(); armed = false; testKind = 0;
  digitalWrite(PIN_LED_GREEN, HIGH); digitalWrite(PIN_LED_RED, LOW);
  servoGo(90, millis());
  const int p = SPEED_TURN;
  struct Step { const char* text; int l, r; };
  const Step steps[] = {
    {"1) LEFT side FORWARD only (the left wheels should push the car FORWARD)", p, 0},
    {"2) RIGHT side FORWARD only (the right wheels should push the car FORWARD)", 0, p},
    {"3) SPIN LEFT (the car turns counter-clockwise, seen from above)", -p, p},
    {"4) SPIN RIGHT (the car turns clockwise, seen from above)", p, -p},
  };
  Serial.print(F("[MOTORTEST] swap_sides=")); Serial.print(SWAP_SIDES); Serial.print(F(" servo_flip=")); Serial.println(SERVO_FLIP);
  for (unsigned i = 0; i < sizeof(steps) / sizeof(steps[0]); i++) {
    Serial.println(steps[i].text);
    driveNow(steps[i].l, steps[i].r); delay(1200);
    motorsFreeStop(); delay(800);
  }
  Serial.println(F("[MOTORTEST] done. Tell me for each step what the car really did."));
  return true;
}
// Sonar test (about 12 s, Serial only): does the sonar hear anything, and in which directions?
// Part 1: 30 readings straight ahead (wave your hand in front: the number must follow your hand).
// Part 2: one full look around, 3 readings per direction, the same way the real scan does it.
bool startSonarTest() {
  if (state != IDLE && state != STOPPED) return false;
  motorsFreeStop(); armed = false; testKind = 0;
  Serial.println(F("[SONARTEST] part 1: straight ahead, 30 readings (put a hand or a box 20-60 cm in front)"));
  servoGo(90, millis()); delay(500);
  int good = 0;
  for (int i = 0; i < 30; i++) {
    float cm; const bool ok = ping(cm);
    if (ok) { good++; Serial.print((int)(cm + 0.5f)); Serial.print(F(" ")); } else Serial.print(F("-- "));
    delay(100);
  }
  Serial.println(F("")); Serial.print(F("[SONARTEST] answered ")); Serial.print(good); Serial.println(F(" of 30"));
  if (good < 15) Serial.println(F("[SONARTEST] too few answers: check ECHO wiring (1k/2k divider), the 5 V supply of the sonar, TRIG/ECHO pins 23/22, and that nothing is stuck to the sensor."));
  Serial.println(F("[SONARTEST] part 2: look around  (angle: answers of 3 / average cm)  180 = left, 0 = right"));
  for (int a = 180; a >= 0; a -= 15) {
    servoGo(a, millis()); delay(350);
    int g = 0; float sum = 0;
    for (int k = 0; k < 3; k++) { float cm; if (ping(cm)) { g++; sum += cm; } delay(60); }
    Serial.print(a); Serial.print(F(": ")); Serial.print(g); Serial.print(F("/3 "));
    if (g) { Serial.print((int)(sum / g + 0.5f)); Serial.println(F(" cm")); } else Serial.println(F("--"));
  }
  servoGo(90, millis());
  Serial.println(F("[SONARTEST] done."));
  return true;
}
// "turncal 80" = the 90-degree test really turned 80 degrees -> new TURN_DPS.
bool setTurnCal(int realDeg, int& oldV, int& newV) {
  if (lastCalDeg <= 0 || realDeg < 10 || realDeg > 400) return false;
  oldV = TURN_DPS;
  const float v = TURN_DPS * (float)realDeg / (float)lastCalDeg;
  TURN_DPS = constrain((int)(v + 0.5f), 20, 400);
  newV = TURN_DPS; settingsDirty = true; dirtySince = millis();
  return true;
}

void handleLine(String s) {
  s.trim(); s.toLowerCase();
  if (s.length() == 0) return;
  if (s == "help" || s == "?") {
    Serial.println(F("Type:  name value   (example: speed 45).  'show' lists all names and values."));
    Serial.println(F("turncal  -> spin-test 90 deg;  then  turncal <real degrees>  (example: turncal 80)"));
    Serial.println(F("motortest -> each motor side alone + a spin each way (shows if left/right are swapped)"));
    Serial.println(F("sonartest -> does the sonar answer? (30 readings ahead + a look around)"));
    Serial.println(F("fwdtest  -> drive straight 3 s (to see drift);  save  -> save now;  defaults -> factory numbers"));
    Serial.println(F("Changes are saved to flash automatically when the car is not running."));
    return;
  }
  if (s == "show") { printSettings(); return; }
  if (s == "save") { saveSettings(); return; }
  if (s == "defaults") { for (int i = 0; i < KNOB_COUNT; i++) *knobs[i].value = knobs[i].def; saveSettings(); return; }
  if (s == "fwdtest") { if (!startStraightTest()) Serial.println(F("? stop the car first")); return; }
  if (s == "sonartest") { if (!startSonarTest()) Serial.println(F("? stop the car first")); return; }
  if (s == "motortest") { if (!startMotorTest()) Serial.println(F("? stop the car first")); return; }
  if (s == "turncal") { if (!startTurnTest()) Serial.println(F("? stop the car first")); return; }
  const int sp = s.indexOf(' ');
  if (sp < 0) { Serial.println(F("? type: name value   or  help")); return; }
  const String name = s.substring(0, sp); String num = s.substring(sp + 1); num.trim();
  if (!isNumber(num)) { Serial.println(F("? the value must be a whole number, example: stop_cm 16")); return; }
  int oldV = 0, newV = 0;
  if (name == "turncal") {
    if (setTurnCal((int)num.toInt(), oldV, newV)) {
      Serial.print(F("turn_dps: ")); Serial.print(oldV); Serial.print(F(" -> ")); Serial.println(newV);
      Serial.println(F("Run  turncal  again: it should now turn exactly 90 deg. Repeat until it does."));
    } else Serial.println(F("? run  turncal  first (the spin test), then type the degrees it turned, e.g.  turncal 80"));
    return;
  }
  if (setKnob(name, (int)num.toInt(), oldV, newV)) {
    Serial.print(name); Serial.print(F(": ")); Serial.print(oldV); Serial.print(F(" -> ")); Serial.println(newV);
    if (name == "turn_speed") Serial.println(F("note: after changing turn_speed run  turncal  again."));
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

// ---- 4.7  setup and loop -----------------------------------------------------
void wifiBegin();                    // these two live in SECTION 5 at the very end
void wifiServe(uint32_t now);
const char* stateName() {
  switch (state) {
    case IDLE: return "IDLE";   case DRIVE: return "DRIVE"; case BRAKE: return "BRAKE";
    case SCAN: return "SCAN";   case TURN: return "TURN";   case SETTLE: return "SETTLE";
    default:   return "STOPPED";
  }
}
void printStatus(uint32_t now) {
  static uint32_t last = 0;
  if (PRINT_MS == 0 || now - last < (uint32_t)PRINT_MS) return;
  last = now;
  if (state == IDLE) return;
  Serial.print(F("t=")); Serial.print((int)((now - runStart) / 1000));
  Serial.print(F("s ")); Serial.print(stateName());
  Serial.print(F(" fwd=")); if (fwdCm > 0) Serial.print((int)(fwdCm + 0.5f)); else Serial.print(F("--"));
  Serial.print(F(" srv=")); Serial.print(servoAngle);
  Serial.print(F(" L=")); Serial.print((int)nowLeft); Serial.print(F(" R=")); Serial.print((int)nowRight);
  Serial.print(F(" cycles=")); Serial.print(cycles);
  Serial.print(F(" dps=")); Serial.println(TURN_DPS);
}

void setup() {
  Serial.begin(115200);
  delay(100);
  loadSettings();
  pinMode(PIN_IN1, OUTPUT); pinMode(PIN_IN2, OUTPUT); pinMode(PIN_IN3, OUTPUT); pinMode(PIN_IN4, OUTPUT);
  pinMode(PIN_TRIG, OUTPUT); digitalWrite(PIN_TRIG, LOW); pinMode(PIN_ECHO, INPUT);
  pinMode(PIN_GO, INPUT_PULLUP);
  goStable = goLast = (digitalRead(PIN_GO) == LOW);   // switch already ON at power-up? then do NOT start
  pinMode(PIN_LED_GREEN, OUTPUT); pinMode(PIN_LED_RED, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT); digitalWrite(PIN_BUZZER, BUZZER_OFF_LEVEL);
  // PWM: the servo gets its channel first (it uses its own timer), then the two motor sides
  pwmAttach(PIN_SERVO, 0, 50, 14);
  pwmAttach(PIN_ENA, 2, MOTOR_HZ, MOTOR_BITS);
  pwmAttach(PIN_ENB, 3, MOTOR_HZ, MOTOR_BITS);
  motorsFreeStop();
  servoAngle = 0; servoGo(90, millis());              // start from a known angle, then look straight ahead
  Serial.println(F("\n[BOOT] MOTIF SCOUT wall FLOW. Type 'help'."));
  Serial.println(F("Switch ON = go, OFF = stop. Put the car in the course, then switch ON."));
  wifiBegin();                                        // does nothing unless WIFI_PANEL is 1
}

void loop() {
  static uint32_t lastTick = 0;
  const uint32_t now = millis();
  readSerial();
  wifiServe(now);                               // does nothing unless WIFI_PANEL is 1
  if (now - lastTick < (uint32_t)LOOP_MS) return;
  const bool running = (state != IDLE && state != STOPPED);
  if (running && lastTick != 0 && now - lastTick > loopGapMax) loopGapMax = now - lastTick;
  lastTick = now;

  updateGo(now);
  const bool run = wantRun();
  if (!run) {                                   // switch OFF
    armed = true;
    if (state != IDLE && testKind == 0) goIdle(now);
    else if (state == STOPPED) { state = IDLE; }
  } else if (state == IDLE && armed && testKind == 0) {   // switch just turned ON
    startRun(now);
  }
  if (testKind != 0 && !run && state == IDLE) testKind = 0;

  if (state != IDLE && state != STOPPED) { brain(now); motorsUpdate(); }
  if (state == STOPPED && braking && now - stateSince > 500) motorsFreeStop();   // release the brake so the car can be pushed
  if (settingsDirty && !running && now - dirtySince > 1500) saveSettings();   // never write flash while driving
  printStatus(now);
}

// ============================================================================
//  SECTION 5 - PHONE PANEL OVER WI-FI  (only exists when WIFI_PANEL is 1)
//
//   1) ACCESS POINT : the car makes its OWN Wi-Fi (no router, no internet).
//   2) WEB SERVER   : the car answers web addresses like a tiny website:
//        /            -> the page (plain HTML text kept inside this file)
//        /s           -> the live numbers (state, distance, last scan...) as JSON text
//        /k           -> the settings list (the SAME table as the Serial Monitor)
//        /set?n=stop_cm&v=16  -> change one setting
//        /cmd?c=start | stop | turntest | fwdtest
//        /cal?d=80    -> "the 90 degree test really turned 80 degrees"
//   3) POLLING      : the page asks /s again every quarter of a second.
//  The car never needs the phone to drive. The real switch always wins.
//  Use: join Wi-Fi "MOTIF-WALL" on the phone, open  http://192.168.4.1/
// ============================================================================
#if WIFI_PANEL
#include <WiFi.h>
#include <WebServer.h>

WebServer server(80);

const char PAGE[] PROGMEM = R"HTML(<!doctype html><html lang=ar dir=rtl><head><meta charset=utf-8>
<meta name=viewport content="width=device-width,initial-scale=1"><title>MOTIF WALL FLOW</title>
<style>
body{margin:0;font-family:system-ui,sans-serif;background:#10141c;color:#e8edf5;padding:12px;max-width:560px;margin:auto}
h1{font-size:20px;margin:4px 0 10px;letter-spacing:1px}
.card{background:#1a212d;border-radius:14px;padding:12px;margin-bottom:10px}
#st{font-size:26px;font-weight:700;text-align:center;margin:6px 0 2px}
#sub{text-align:center;color:#9fb0c8;font-size:14px;min-height:20px}
canvas{width:100%;background:#0b0f15;border-radius:10px;display:block;margin-top:8px}
.row{display:flex;gap:10px;margin-top:10px}
button{flex:1;font-size:18px;padding:12px;border:0;border-radius:12px;color:#fff;font-weight:700;background:#33415a}
#go{background:#1f9d55}#no{background:#d64545}
h3{font-size:15px;margin:12px 0 2px;color:#8fb4ff}
.k{margin:8px 0}.k b{display:flex;justify-content:space-between;font-size:14px}
.k input{width:100%;direction:ltr}.k b span+span{direction:ltr}
.k small{display:block;color:#7d8ea8;font-size:12px}
small{color:#7d8ea8}
input.n{width:80px;font-size:18px;padding:8px;border-radius:8px;border:0;direction:ltr}
</style></head><body>
<h1>MOTIF SCOUT - WALL FLOW</h1>
<div class=card><div id=st>...</div><div id=sub></div>
<canvas id=cv width=520 height=300></canvas>
<div class=row><button id=go>ابدأ</button><button id=no>أوقف</button></div></div>
<div class=card><h3>ظبط اللفّة (مرة واحدة)</h3>
<small>1) اضغط "اختبار لفّة 90°" وشوف العربية لفّت كام درجة بجد. 2) اكتب الرقم واضغط "سجّل". كرّر لحد ما تلف 90° بالظبط.</small>
<div class=row><button id=tt>اختبار لفّة 90°</button><button id=ft>اختبار مشي مستقيم</button><button id=mt>اختبار الموتورات</button></div>
<div class=row><input class=n id=dg type=number value=90><button id=sv>سجّل</button></div></div>
<div class=card><small>الإعدادات (نفس جدول الـSerial). حرّك السلايدر وسيبه: بيتغيّر فورًا وبيتحفظ لوحده.</small><div id=ks></div></div>
<script>
const $=i=>document.getElementById(i);
const G=[['الأساسيات',['speed','steer','sweep','look_ms','turn_dps']],['اختياري',['stop_cm','trim_left','trim_right']]];
const AR={speed:['سرعة المشي','أعلى = أسرع لكن رد الفعل أقل وقت'],steer:['قوة الابتعاد عن الحيطة','أكبر = تتفادى أشدّ، لو بتتهزّ قلّله'],sweep:['زاوية بصّ السيرفو','أكبر = يشوف أوسع لكن التحديث أبطأ'],turn_dps:['درجات/ثانية للّفّ في المكان','الأفضل تضبطه بزرار اختبار اللفّة فوق'],stop_cm:['مسافة اللفّ في المكان (سم)','أكبر = تلفّ بدري'],trim_left:['تعديل اليسار %','تجرّ يمين؟ قلّله'],trim_right:['تعديل اليمين %','تجرّ شمال؟ قلّله']};
const cmd=c=>fetch('/cmd?c='+c).catch(()=>{});
$('go').onclick=()=>cmd('start');$('no').onclick=()=>cmd('stop');$('tt').onclick=()=>cmd('turntest');$('ft').onclick=()=>cmd('fwdtest');$('mt').onclick=()=>cmd('motortest');
$('sv').onclick=async()=>{try{const j=await (await fetch('/cal?d='+$('dg').value)).json();if(j.ok){alert('turn_dps = '+j.v+'  - اعمل الاختبار تاني');build()}else alert('اعمل اختبار اللفّة الأول')}catch(e){}};
const cv=$('cv'),cx=cv.getContext('2d');
const draw=j=>{
  const W=cv.width,H=cv.height,ox=W/2,oy=H-30,sc=(H-50)/150;
  cx.clearRect(0,0,W,H);cx.strokeStyle='#26324a';cx.fillStyle='#5b6b86';cx.font='12px sans-serif';
  [50,100,150].forEach(d=>{cx.beginPath();cx.arc(ox,oy,d*sc,Math.PI,2*Math.PI);cx.stroke();cx.fillText(d,ox+d*sc-16,oy-4)});
  cx.fillStyle='#e8edf5';cx.fillRect(ox-9,oy-3,18,26);
  const pt=(a,r)=>{const t=(a-90)*Math.PI/180;return[ox-Math.sin(t)*r*sc,oy-Math.cos(t)*r*sc]};
  (j.sc||[]).forEach((d,i)=>{const a=j.a0+i*j.step;if(d<0){const p=pt(a,j.nec);cx.fillStyle='#f59e0b';cx.fillRect(p[0]-3,p[1]-3,6,6)}else{const p=pt(a,Math.min(d,150));cx.strokeStyle='#4b5d7e';cx.beginPath();cx.moveTo(ox,oy);cx.lineTo(p[0],p[1]);cx.stroke();cx.fillStyle='#4ade80';cx.beginPath();cx.arc(p[0],p[1],4,0,7);cx.fill()}});
  if(j.fwd>0){const p=pt(j.srv,Math.min(j.fwd,150));cx.fillStyle='#38bdf8';cx.beginPath();cx.arc(p[0],p[1],6,0,7);cx.fill()}
  if(j.cyc>0&&j.turn!=0){const p=pt(90+Math.max(-90,Math.min(90,j.turn)),90);cx.strokeStyle='#facc15';cx.lineWidth=3;cx.beginPath();cx.moveTo(ox,oy);cx.lineTo(p[0],p[1]);cx.stroke();cx.lineWidth=1}
};
const poll=async()=>{
  try{
    const j=await (await fetch('/s',{cache:'no-store'})).json();
    $('st').textContent=j.state;
    $('st').style.color=j.state=='DRIVE'?'#4ade80':j.state=='STOPPED'?'#f87171':j.state=='SCAN'?'#38bdf8':'#e8edf5';
    $('sub').textContent='fwd='+(j.fwd>0?Math.round(j.fwd)+'cm':'--')+' | L='+j.l+' R='+j.r+' | cycles='+j.cyc+' | L='+j.rl+'cm R='+j.rr+'cm'+' | '+j.res+' | gap='+j.gap+'ms';
    draw(j);
  }catch(e){$('st').textContent='لا يوجد اتصال';$('st').style.color='#9fb0c8'}
  setTimeout(poll,250);
};
const build=async()=>{
  $('ks').innerHTML='';
  const ks=await (await fetch('/k')).json();const m={};ks.forEach(k=>m[k.n]=k);
  G.forEach(g=>{
    const h=document.createElement('h3');h.textContent=g[0];$('ks').append(h);
    g[1].forEach(n=>{const k=m[n];if(!k)return;
      const d=document.createElement('div');d.className='k';
      const b=document.createElement('b');const t=document.createElement('span');t.textContent=(AR[n]?AR[n][0]:n)+'  ('+n+')';
      const v=document.createElement('span');v.textContent=k.v;b.append(t,v);
      const r=document.createElement('input');r.type='range';r.min=k.lo;r.max=k.hi;r.value=k.v;
      r.oninput=()=>v.textContent=r.value;
      r.onchange=async()=>{try{const j=await (await fetch('/set?n='+n+'&v='+r.value)).json();if(j.ok){r.value=j.v;v.textContent=j.v}}catch(e){}};
      const s=document.createElement('small');s.textContent=AR[n]?AR[n][1]:'';
      d.append(b,r,s);$('ks').append(d)});
  });
};
build();poll();
</script></body></html>)HTML";

// ---- the answers the car gives ------------------------------------------------
void sendJson(const String& body) {
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", body.c_str());
}
void pageRoot() { server.send_P(200, "text/html; charset=utf-8", PAGE); }
void pageLive() {                                  // /s : the live numbers
  String j = "{\"state\":\""; j += stateName();
  j += "\",\"res\":\""; j += lastResult;
  j += "\",\"fwd\":"; j += (int)fwdCm;
  j += ",\"srv\":"; j += servoAngle;
  j += ",\"l\":"; j += (int)nowLeft;
  j += ",\"r\":"; j += (int)nowRight;
  j += ",\"cyc\":"; j += cycles;
  j += ",\"turn\":"; j += lastTurnDeg;
  j += ",\"a0\":"; j += scanAng[0];
  j += ",\"rl\":"; j += (int)sideLeft; j += ",\"rr\":"; j += (int)sideRight;
  j += ",\"step\":"; j += (scanAng[1] - scanAng[0]);
  j += ",\"nec\":"; j += NOECHO_CM;
  j += ",\"gap\":"; j += (unsigned long)loopGapMax;
  j += ",\"sc\":[";
  for (int i = 0; i < scanN; i++) { if (i) j += ","; j += (scanCm[i] > 0) ? (int)(scanCm[i] + 0.5f) : (scanCm[i] == -2 ? -2 : -1); }
  j += "]}";
  sendJson(j);
}
void pageKnobs() {                                 // /k : the settings list
  String j = "[";
  for (int i = 0; i < KNOB_COUNT; i++) {
    if (i) j += ",";
    j += "{\"n\":\""; j += knobs[i].name;
    j += "\",\"v\":"; j += *knobs[i].value;
    j += ",\"lo\":"; j += knobs[i].lo;
    j += ",\"hi\":"; j += knobs[i].hi; j += "}";
  }
  j += "]";
  sendJson(j);
}
void pageSet() {                                   // /set?n=name&v=number
  String v = server.arg("v"); v.trim();
  int oldV = 0, newV = 0;
  if (!isNumber(v) || !setKnob(server.arg("n"), (int)v.toInt(), oldV, newV)) { server.send(400, "application/json", "{\"ok\":0}"); return; }
  Serial.print(F("[PHONE] ")); Serial.print(server.arg("n")); Serial.print(F(": ")); Serial.print(oldV); Serial.print(F(" -> ")); Serial.println(newV);
  sendJson(String("{\"ok\":1,\"v\":") + newV + "}");
}
void pageCal() {                                   // /cal?d=80
  String d = server.arg("d"); d.trim();
  int oldV = 0, newV = 0;
  if (!isNumber(d) || !setTurnCal((int)d.toInt(), oldV, newV)) { server.send(400, "application/json", "{\"ok\":0}"); return; }
  Serial.print(F("[PHONE] turn_dps: ")); Serial.print(oldV); Serial.print(F(" -> ")); Serial.println(newV);
  sendJson(String("{\"ok\":1,\"v\":") + newV + "}");
}
void pageCmd() {                                   // /cmd?c=start|stop|turntest|fwdtest
  const String c = server.arg("c");
  const uint32_t now = millis();
  if (c == "start" && WIFI_CAN_START) {
    if (state != DRIVE && state != BRAKE && state != SCAN && state != TURN && state != SETTLE) { goIdle(now); remoteRun = true; armed = true; }
    sendJson("{\"ok\":1}");
  } else if (c == "stop") {
    remoteRun = false; armed = false;
    if (state != IDLE) lastResult = "stopped from the phone";
    goIdle(now);
    Serial.println(F("[PHONE] stop"));
    sendJson("{\"ok\":1}");
  } else if (c == "turntest" && WIFI_CAN_START) {
    sendJson(startTurnTest() ? "{\"ok\":1}" : "{\"ok\":0}");
  } else if (c == "motortest" && WIFI_CAN_START) {
    sendJson(startMotorTest() ? "{\"ok\":1}" : "{\"ok\":0}");
  } else if (c == "fwdtest" && WIFI_CAN_START) {
    sendJson(startStraightTest() ? "{\"ok\":1}" : "{\"ok\":0}");
  } else {
    server.send(400, "application/json", "{\"ok\":0}");
  }
}

void wifiBegin() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP(WIFI_NAME, WIFI_PASS);
  WiFi.setTxPower(WIFI_POWER_11dBm);               // gentler radio = smaller current spikes on the battery
  server.on("/", HTTP_GET, pageRoot);
  server.on("/s", HTTP_GET, pageLive);
  server.on("/k", HTTP_GET, pageKnobs);
  server.on("/set", HTTP_GET, pageSet);
  server.on("/cal", HTTP_GET, pageCal);
  server.on("/cmd", HTTP_GET, pageCmd);
  server.begin();
  Serial.print(F("[WIFI] join '")); Serial.print(WIFI_NAME); Serial.print(F("' then open http://"));
  Serial.println(WiFi.softAPIP().toString());
}
void wifiServe(uint32_t now) {                     // called from loop(), not more often than WIFI_SERVE_MS
  static uint32_t last = 0;
  if (now - last < (uint32_t)WIFI_SERVE_MS) return;
  last = now;
  server.handleClient();
}
#else
void wifiBegin() {}
void wifiServe(uint32_t) {}
#endif
