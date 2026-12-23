// ============================================================================
//  MOTIF SCOUT  -  ONE SKETCH, THREE MODES
//
//      MODE 1  LINE      follow the black line (3 IR sensors, NO sonar at all)
//      MODE 2  MANUAL    drive from the phone (joystick) with Collision Assist
//      MODE 3  EXPLORE   drive around an open space by itself (one sonar on a servo)
//
//  Board : ESP32          Driver : L298N (EN = speed, IN1/IN2 = direction)
//  Parts : 3 x IR (TCRT5000), 1 x ultrasonic (HC-SR04) on a servo (MG90S), 1 push button, 1 ON/OFF switch.
//
//  HOW YOU CHOOSE THE MODE
//     * Press the MODE push button (GPIO 4) while the car is STANDING STILL: LINE -> MANUAL -> EXPLORE -> LINE ...
//     * Pressing it while the car is moving only STOPS the car (it never changes mode under a moving car).
//     * The car tells you which mode it is in:   Serial Monitor  (115200)   "[MODE] ..."
//                                                  green LED     1 blink = LINE, 2 = MANUAL, 3 = EXPLORE
//                                                  underglow RGB flashes yellow = LINE, blue = MANUAL, purple = EXPLORE
//                                                  phone page    the bar at the top shows the mode (you can also tap a mode there)
//     * You can also type  mode line / mode manual / mode explore  in the Serial Monitor.
//     * The car always starts in the mode BOOT_MODE (SECTION 1).
//
//  HOW THE FILE IS BUILT (so each mode can be understood - and tuned - alone)
//     SECTION 1  settings that are the same for every mode (button, Wi-Fi, lights, wiring)
//     SECTION 2  LINE settings      (every name starts with LF_)   <- change LINE only here
//     SECTION 3  MANUAL settings    (every name starts with MN_)   <- change MANUAL only here
//     SECTION 4  EXPLORE settings   (every name starts with EX_)   <- change EXPLORE only here
//     SECTION 5  pins   SECTION 6 types   SECTION 7 shared parts (motors, servo, sonar, button, lights)
//     SECTION 8  the LINE code      (functions start with lf_)
//     SECTION 9  the MANUAL code    (functions start with mn_)
//     SECTION 10 the EXPLORE code   (functions start with ex_)
//     SECTION 11 the mode manager (button, switching, feedback, Serial)
//     SECTION 12 the Wi-Fi phone panel (ONE panel: it shows the page of the mode the car is in)
//     SECTION 13 setup() and loop()
//  A mode NEVER reads another mode's settings or variables. Changing LF_ numbers cannot change MANUAL or EXPLORE.
//
//  THE LEFT / RIGHT FIX: on this car the LEFT and RIGHT motor sides are swapped for MANUAL and EXPLORE only.
//  That is the ONE number  MN_SWAP_SIDES / EX_SWAP_SIDES  (default 1, can be changed live: type  swap_sides 0 ).
//  LINE has its OWN setting too: LF_SWAP_SIDES (default 1). On this car the motor sides are mirrored, and the LINE file that worked on the car
//  had that fixed by a pin swap in the owner's local copy - LF_SWAP_SIDES = 1 does the same thing here. If LINE turns the WRONG way
//  on the line, type  swap_sides 0  in the Serial Monitor (test) and then write 0 in SECTION 2.
//
//  WHAT HAS BEEN TESTED:  see TEST_REPORT_AR.md.  LINE was driven on the real car (30.3 s lap with the defaults below).
//  MANUAL and EXPLORE were tested on the computer only (never on the car yet): tune them on the car carefully.
// ============================================================================

#include <Arduino.h>
#include <Preferences.h>               // keeps MANUAL / EXPLORE settings and the LINE sensor calibration after a reset
#include <esp_system.h>                // esp_reset_reason(): tells us WHY the board last restarted
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>           // a lock, so the web task and loop() never touch the car state at the same moment


// ============================================================================
//  SECTION 1 - SETTINGS THAT ARE THE SAME FOR EVERY MODE
// ============================================================================

// ---- Which mode does the car start in? -----------------------------------------
#define BOOT_MODE 0                // 0 = LINE, 1 = MANUAL, 2 = EXPLORE

// ---- The MODE push button ---------------------------------------------------------
#define MODE_BUTTON 1              // 1 = the push button (GPIO 4) changes the mode.  0 = ignore the button (Serial / phone only)
const int BUTTON_DEBOUNCE_MS = 30; // a press must be stable for this long (ms) to count (removes contact bounce)

// ---- Things that depend on how the car is built (change only if needed) -----------
const bool REVERSE_LEFT    = true;   // true = left motors were wired so that "forward" must be flipped (our car)
const bool REVERSE_RIGHT   = true;   // same for the right side. If a side drives BACKWARDS, flip that one.
const bool GO_IS_SWITCH    = true;   // true : the GO pin (GPIO 21) is an ON/OFF switch (our car)
                                     // false: it is a push button (press = start/stop)
const int  MIN_MOVE        = 30;     // the motors do not move under about 28 %: any speed is raised to this

// ---- Phone panel over Wi-Fi (SECTION 12) ---------------------------------------------
#define WIFI_PANEL 1                       // 0 = OFF (nothing Wi-Fi is even compiled: use this for timed / competition runs)
                                           // 1 = the car makes its own Wi-Fi and ONE page for the phone
const char* WIFI_NAME = "MOTIF-SCOUT";     // the Wi-Fi name you will see on the phone
const char* WIFI_PASS = "scout-2026";      // at least 8 characters. CHANGE IT for your own car.
const int   WIFI_CHANNEL = 6;              // channel 1 is crowded in many homes
const bool  WIFI_LOW_POWER = true;         // true = gentler radio (11 dBm): smaller current spikes on the battery (used when LINE ran on the car)
                                           // false = normal radio power
const bool  WIFI_CAN_START = true;         // false = the phone can only WATCH and TUNE, it cannot start the car
#ifndef WEB_IN_TASK
#define WEB_IN_TASK 1                      // 1 = the web server runs in its OWN task: a slow phone can never freeze the driving loop
#endif                                     // 0 = loop() serves the phone itself (only used by the computer tests)
const int   WIFI_SERVE_MS = 10;            // (only when WEB_IN_TASK is 0) answer the phone at most every 10 ms

// ---- Lights (SECTION 7 explains the wiring)   They work in EVERY mode --------------
#define LIGHTS 1                           // 1 = the car has the lights.  0 = the code ignores every light.
int HEADLIGHTS = 0;                        // 2 white LEDs in front: 1 = on, 0 = off (also a button on the LINE phone page)
int RGB_MODE   = 1;                        // underglow: 0 = off, 1 = SCOUT (smooth yellow/amber/warm-white),
                                           //            2 = FLOW (slow smooth rainbow), 3 = SPEED (blue when still -> yellow -> red when fast)
int RGB_BRIGHT = 100;                      // underglow brightness, 0...100
const bool RGB_COMMON_ANODE = false;       // false: the longest leg of the RGB LED goes to GND (most common).  true: it goes to 3.3V
// The 2 red LEDs at the back are ON whenever the car is NOT moving, OFF while it drives.

// ---- Timing (rarely needed) ---------------------------------------------------------
const int  LOOP_MS         = 5;      // the car "thinks" every 5 ms (all modes)
const int  GUARD_MS        = 500;    // the guard dog: main loop frozen this long while the motors run -> motors cut
const int  LINK_LOST_MS    = 3000;   // MANUAL: no phone for this long -> the link counts as lost
const int  ECHO_TIMEOUT_US = 18000;  // about 3 m: no echo before this = NO ECHO (MANUAL and EXPLORE)


// ============================================================================
//  SECTION 2 - LINE FOLLOWER SETTINGS   (used ONLY by MODE 1 - the defaults are the ones tuned on the real car)
//  Speeds are in PERCENT of full motor power (0 to 100). A NEGATIVE speed means that wheel turns BACKWARDS.
//  Every number (except the ones marked const) can also be changed WITHOUT uploading:
//  Serial Monitor -> type  name value  (example:  straight 60 ),  or move the sliders on the phone page.
//
//  THE IDEA: the 3 sensors give a pattern (1 = sees the black line):
//        left centre right
//          0     1     0     -> line in the middle -> go STRAIGHT
//          1     1     0     -> line drifts left   -> soft turn left        0 1 1 -> soft turn right
//          1     0     0     -> line far left      -> HARD turn left        0 0 1 -> HARD turn right
//          0     0     0     -> line lost          -> keep turning toward the side where we saw it last
//          1     1     1     -> black everywhere   -> keep doing what we did (it is also the finish bar)
// ============================================================================

// ---- Speed on the straight (name on the phone page: straight / careful / cruise_ms / speed_up) ---
int LF_SPEED_STRAIGHT   = 95;   // the FAST speed on a straight (pattern 010). Higher = faster lap, harder to catch the next corner.
int LF_SPEED_CAREFUL    = 75;   // speed at the start and right after a hard turn
int LF_CRUISE_AFTER_MS  = 148;  // after a hard turn wait this long (ms), then start speeding up
int LF_SPEED_UP_PER_SEC = 598;  // how fast it speeds up again (percent per second). Lower = gentler.

// ---- Soft turn (pattern 110 or 011): the line is only slightly off ---------------------------------
int LF_TURN_SOFT_OUTER  = 90;   // the wheel on the OUTSIDE of the turn
int LF_TURN_SOFT_INNER  = 45;   // the wheel on the INSIDE (smaller = turns more)

// ---- Hard turn (pattern 100 or 001, or line lost) -----------------------------------------------------
int LF_TURN_HARD_OUTER  = 60;   // outside wheel (forward)
int LF_TURN_HARD_INNER  = -62;  // inside wheel. Negative = goes backwards = the car spins on the spot.

// ---- If a hard turn takes too long, push harder -------------------------------------------------------
int LF_BOOST_AFTER_MS   = 240;  // hard turning for longer than this (ms) switches to the two numbers below
int LF_BOOST_OUTER      = 85;
int LF_BOOST_INNER      = -70;

// ---- Safety: give up if the line is not found ---------------------------------------------------------
int LF_LOST_STOP_MS     = 2500; // line lost for this long (ms) -> stop and show the red LED

// ---- Smoothness ------------------------------------------------------------------------------------------
int LF_RAMP_PER_SEC     = 5000; // how fast a wheel may change speed (percent per second). LOWER = smoother, less wheel slip, slower reaction.
int LF_MIN_MOVE         = 30;   // motors do not move under about 28 %. Any speed that is not 0 is raised to at least this.

// ---- Fix a car that drifts to one side on a straight (percent, 100 = normal) ----------------------------
int LF_TRIM_LEFT        = 100;  // left motors faster than right?  lower this (e.g. 97)
int LF_TRIM_RIGHT       = 100;  // right motors faster than left?  lower this (e.g. 97)

// ---- Finish line (see "HOW THE CAR STOPS" below) -------------------------------------------------------
int LF_FINISH_ON        = 1;    // 1 = stop at the finish bar / when all three are black for a while.  0 = never stop for that.
int LF_BAR_FORGET_MS    = 12;   // after a black bar, a normal pattern that stays this long (ms) means "it was a corner, the line goes on".
                                // LOWER it if the car stops at a corner by mistake. Raise it (20) only if it never stops at the finish bar. (Not under 10.)
const int LF_FINISH_ARM_MS = 2000;  // ignore finish rules during the first 2 seconds
const int LF_HAND_STOP_MS  = 600;   // all three black for this long = stop (a quick test: hold black paper under the car)

// ---- ANALOG line sensors (OPTIONAL: needs the 3 signal wires moved from D0 to A0 - see the guide, section 12) ----
// 0 = the car reads the 3 DIGITAL sensor wires (D0) exactly as before.   1 = it reads the 3 ANALOG wires (A0): smoother, no wobble, can go faster.
// Needs: (a) wires on A0, (b) sensor boards powered from 3V3 (NOT 5V), (c) one calibration: type  cal  (or press the phone button) and slide the car over the line for 6 s.
int LF_ANALOG_IR        = 0;    // DEFAULT 0 = OFF
int LF_D_GAIN           = 4;    // analog mode: anticipation. 0 = off. 3...8 is normal.
int LF_E_SMOOTH_MS      = 12;   // analog mode: smoothing of the measured line position (ms). 0 = none.
const int LF_CAL_MS     = 6000; // how long the calibration lasts

// ---- Wiring facts of THIS car for the LINE mode (change only if needed) ----------------------------------
const bool LF_BLACK_IS_HIGH = true;   // true : the sensor gives HIGH on the black line (our car)   false: LOW on black
int  LF_SWAP_SIDES          = 1;      // 1 = swap left/right motors in LINE only (same car fault as MANUAL / EXPLORE). 0 = no swap. Live: type  swap_sides 0
const bool LF_SWAP_IR       = false;  // true = left and right IR sensors were wired the other way round
const int  LF_SERVO_ANGLE   = 90;     // the sonar servo is only held straight ahead in LINE mode
const int  LF_FILTER_READS  = 2;      // a pattern must be seen this many times in a row
const int  LF_PRINT_MS      = 250;    // status line on Serial, 0 = off

// HOW THE CAR STOPS (LINE):
//    * Line ends after a black bar (1 1 1 then 0 0 0)  = finish line  -> stop, green LED.
//    * All three black for LF_HAND_STOP_MS             = stop.
//    * Line lost for LF_LOST_STOP_MS (and no bar)      = "lost"       -> stop, red LED.
//    * Switch OFF (or the push button)                 = stop at once.
//  To start again: switch OFF, then ON.


// ============================================================================
//  SECTION 3 - MANUAL MODE SETTINGS   (used ONLY by MODE 2)
//  Speeds are PERCENT of full motor power (0..100). Distances are in cm.
//  Right of every line: what it does, and the safe range  [min .. max].
//  Every number can also be changed WITHOUT uploading: Serial Monitor -> type  name value  (example:  speed 60 ),
//  or use the settings on the phone page. Changes are saved in the car's flash memory.
// ============================================================================

// ---- A. Speed ------------------------------------------------------------------
int MN_SPEED_MAX    = 75;   // أقصى سرعة لما العصا تتحرك لآخرها (%). أعلى = أسرع وأصعب في التحكم. [35 .. 100]
int MN_FAST_MAX     = 100;  // أقصى سرعة لما تشغّل FAST (%). [60 .. 100]
int MN_RAMP_UP      = 200;  // نعومة البدء: العصا بتزيد بالسرعة دي (% في الثانية). أقل = أنعم وأقل انزلاق. [80 .. 1000]
int MN_RAMP_DOWN    = 600;  // سرعة الهدوء لما تخفّف العصا (من غير ما ترجّعها لنص). أعلى = أسرع. [200 .. 2000]
int MN_RAMP_STOP    = 1500; // سرعة الوقوف لما تسيب العصا خالص. أعلى = وقوف أقصر لكن أعنف. [400 .. 4000]
int MN_FAST_RAMP    = 450;  // نفس MN_RAMP_UP لكن في وضع FAST. [150 .. 1500]

// ---- B. Steering ---------------------------------------------------------------
int MN_TURN_GAIN    = 55;   // قوة اللفّ وأنت ماشي (%). أعلى = لفّة أحدّ. [20 .. 100]
int MN_PIVOT_GAIN   = 70;   // قوة اللفّ حوالين نفسها لما العصا يمين/شمال بس (%). [30 .. 100]
int MN_DEADZONE     = 10;   // المنطقة الميتة في نص العصا (%) عشان رعشة الإصبع ما تحرّكش العربية. [3 .. 30]

// ---- C. Collision Assist (needs the sonar looking AHEAD) -------------------------
int MN_ASSIST_SLOW_CM = 60; // أقرب من كده بيبدأ يهدّي. [30 .. 150]
int MN_ASSIST_STOP_CM = 30; // أقرب من كده بيرفض يمشي لقدّام (يرجع بس أو يلف). [10 .. 80]
int MN_BLIND_SPEED    = 40; // لو السونار مش شايف حاجة (مفيش صدى) نمشي بسرعة دي بس (%). [32 .. 100]

// ---- D. The 90-degree turn button ----------------------------------------------
int MN_TURN_SPEED   = 65;   // قوة اللفّة الدقيقة (%). لو غيّرتها اعمل اختبار اللفّة من جديد. [45 .. 90]
int MN_TURN_DPS     = 90;   // درجات/ثانية الفعلية عند MN_TURN_SPEED. بتتضبط من زرار "اختبار لفّة 90" (شوف الدليل). [30 .. 400]

// ---- E. Fixing a car that drifts or turns the wrong way -----------------------
int MN_TRIM_LEFT    = 100;  // العربية بتجرّ لليمين؟ قلّل ده (مثلاً 97). [70 .. 100]
int MN_TRIM_RIGHT   = 100;  // العربية بتجرّ لليسار؟ قلّل ده. [70 .. 100]
int MN_SWAP_SIDES   = 1;    // 1 = قلب الموتورات يمين/شمال (هو ده الوضع الصح لعربيتنا في MANUAL). [0 أو 1]
int MN_SERVO_FLIP   = 0;    // 1 = قلب اتجاه السيرفو (لو "يمين" على الشاشة بيبص شمال). [0 أو 1]

// ---- F. Safety and sonar sweep --------------------------------------------------
int MN_LEASE_MS     = 400;  // لو ما جاش أمر من الموبايل المدة دي (ms) العربية تقف. أقل = أأمن لكن أحسّ بالتقطيع. [250 .. 1000]
int MN_SWEEP_RANGE  = 60;   // وضع الرادار: السيرفو بيتحرك ± الزاوية دي. [20 .. 80]
int MN_SWEEP_STEP   = 10;   // خطوة الرادار (درجة). أصغر = تفاصيل أكتر وأبطأ. [5 .. 30]

// ---- Do you have to press START first? ---------------------------------------------
#define MN_REQUIRE_ARM 0 // 0 = the car is READY as soon as MANUAL starts: touch the stick and it drives (the ON/OFF switch is ignored).
                         // 1 = the old way: press START on the phone (or flip the switch) before the motors can move.
                         // Either way: stick released / phone lost = the car stops.

// ---- Fixed numbers (rarely needed) ---------------------------------------------------
const int   MN_SONAR_MS       = 60;     // one distance reading every 60 ms
const int   MN_PRINT_MS       = 500;    // status line on Serial, 0 = off
const int   MN_FAST_EXTRA_CM  = 10;     // FAST brakes later, so the assist distances grow by this
const float MN_STICK_EXPO     = 1.3f;   // 1 = linear. A bit above 1 = gentler near the centre of the stick
const float MN_SERVO_MS_PER_DEG = 2.2f; // how long the servo needs per degree (MG90S)
const int   MN_SERVO_EXTRA_MS = 45;     // + this much extra to settle
const int   MN_SERVO_LOOK_WAIT_MS = 60; // + this much before a reading (the sonar shakes with the servo)


// ============================================================================
//  SECTION 4 - EXPLORE MODE SETTINGS   (used ONLY by MODE 3)
//  This is the "WALL FLOW" explorer: it drives CONTINUOUSLY in open space and steers away from walls by how close they are.
//  THE IDEA (the car "feels" its way instead of stopping to think):
//     1. The servo keeps SWEEPING all the time: right, right-ahead, ahead, left-ahead, left, and back (5 directions).
//        Every reading is kept with its direction, so one sonar works like five sonars that refresh in turn.
//     2. From the 5 readings: how far is the way ahead, how close is the wall on the LEFT, how close on the RIGHT.
//     3. STEERING = the difference between the two sides. Closer wall on the left -> push a little to the right.
//        The push is made with the SPEED DIFFERENCE of the two sides.
//     4. SPEED drops as the way ahead gets short.
//     5. If the way ahead is closed (less than EX_STOP_CM) the car SPINS toward the more open side until the way ahead is open again.
//  Speeds are PERCENT of full motor power (0..100). Distances are in cm.
//  Every number can also be changed WITHOUT uploading: Serial Monitor -> type  name value  (example:  speed 45 ), or use the phone page.
// ============================================================================
int EX_SPEED_FWD   = 50;   // أقصى سرعة مشي. أعلى = أسرع لكن رد الفعل أقل وقت. [35 .. 80]
int EX_STEER_GAIN  = 100;  // قوة الابتعاد عن الحيطة (100 = عادي). لو بتحك في الحيطان زوّدها، لو بتتهزّ يمين وشمال قلّلها. [30 .. 200]
int EX_SWEEP_DEG   = 60;   // أقصى زاوية يبصّها السيرفو لكل جهة من النص. أكبر = يشوف أوسع لكن التحديث أبطأ. [30 .. 75]
int EX_LOOK_MS     = 30;   // كام ملّي ثانية يستنّى السيرفو في كل زاوية قبل القراءة (المشي ما بيقفش). أكبر = قراءة أهدى وأدق لكن مسح أبطأ. [0 .. 300]
int EX_SERVO_DMS   = 22;   // كام «عُشر ملّي ثانية» السيرفو محتاجها لكل درجة (22 = 2.2 مللي/درجة). لو السيرفو أبطأ (بيرجف أو بيتأخر): كبّرها. [10 .. 100]
int EX_TURN_DPS    = 90;   // درجات/ثانية فعلية وقت اللفّ في المكان. بتتضبط بالأمر turncal (شوف الدليل). [30 .. 400]

int EX_STOP_CM     = 14;   // لو الطريق قدّام أقل من كده: لفّ في المكان ناحية الجهة الأوسع. [14 .. 40]
int EX_SPEED_TURN  = 60;   // قوة اللفّ في المكان. لو غيّرتها اعمل turncal تاني. [55 .. 80]
int EX_TRIM_LEFT   = 100;  // العربية بتجرّ لليمين؟ قلّل ده (مثلاً 97). [70 .. 100]
int EX_TRIM_RIGHT  = 100;  // العربية بتجرّ لليسار؟ قلّل ده (مثلاً 97). [70 .. 100]
int EX_SWAP_SIDES  = 1;    // 1 = قلب موتورات اليمين مع الشمال (هو ده الوضع الصح لعربيتنا في EXPLORE). [0 أو 1]
int EX_SERVO_FLIP  = 0;    // 1 = قلب اتجاه السيرفو. [0 أو 1]
int EX_RUN_LIMIT_S = 0;    // وقف تلقائي بعد كام ثانية. 0 = لا يقف. [0 .. 3600]

// ---- Fixed values (you do not need to touch them) ------------------------------
const int EX_SPEED_SLOW     = 40;     // lowest cruising speed (below about 30 the car does not move)
const int EX_SLOW_EXTRA_CM  = 45;     // we slow down from EX_STOP_CM + this
const int EX_RAMP_PER_SEC   = 900;    // smoothness of speed changes (percent per second)
const int EX_SCAN_WAIT_MS   = 8;      // extra wait after the servo arrives (kept very short: the servo never stops sweeping)
const int EX_NOECHO_CM      = 15;     // a direction without an echo (slanted wall) counts as only this far
const int EX_TIP_HOLD_MS    = 600;    // after a side wall ends, keep straight this long (the car must pass the wall's tip before turning around it)
const int EX_BIAS_CM        = 5;      // the push toward the open side starts only this close to the wall ahead
const int EX_NEAR_CLIP_CM   = 22;     // a wall farther than this on a side is ignored by the steering
const float EX_HALF_LANE_CM = 9.0f;   // a slanted ray counts as "blocking the way ahead" only if it is this close to the car's centre line
const int EX_PIVOT_EXTRA_DEG= 0;      // after the way ahead opens, keep spinning this much more
const int EX_WARM_SAMPLES   = 6;      // after a spin the old readings are wrong: collect this many fresh ones before steering hard
const int EX_MAX_SCAN       = 19;     // the most readings the sweep can hold (5 are used)
const int EX_SETTLE_MS      = 300;    // stand still after a turn
const int EX_PRINT_MS       = 250;    // status line on Serial, 0 = off


// ============================================================================
//  SECTION 5 - PINS (same wiring as before - do not change)
// ============================================================================
const uint8_t PIN_ENA = 25, PIN_IN1 = 26, PIN_IN2 = 27;   // LEFT  motors (front + rear together)
const uint8_t PIN_ENB = 13, PIN_IN3 = 32, PIN_IN4 = 33;   // RIGHT motors (front + rear together)
const uint8_t PIN_IR_L = 34, PIN_IR_C = 35, PIN_IR_R = 39;// IR sensors (input-only pins; 34/35/39 also work as analog A0 inputs)
const uint8_t PIN_TRIG = 23, PIN_ECHO = 22;               // ultrasonic (ECHO through the 1k/2k divider) - never used in LINE mode
const uint8_t PIN_SERVO = 18;                             // servo that carries the sonar
const uint8_t PIN_GO = 21;                                // the ON/OFF switch to GND (starts / stops LINE and EXPLORE)
const uint8_t PIN_MODE_BTN = 4;                           // the MODE push button to GND (internal pull-up). Same pin as in the verified pin map.
const uint8_t PIN_LED_GREEN = 16, PIN_LED_RED = 17;
const uint8_t PIN_BUZZER = 19;                            // kept silent (the kit has no buzzer)
const uint8_t BUZZER_OFF_LEVEL = HIGH;                    // our buzzer module is "active LOW"
// Lights (free pins only). Every LED has its OWN resistor; two LEDs of one kind share one GPIO.
const uint8_t PIN_LIGHT_FRONT = 14;                       // 2 white LEDs  (100 ohm each)
const uint8_t PIN_LIGHT_REAR  = 12;                       // 2 red LEDs    (330 ohm each)
const uint8_t PIN_RGB_R = 15, PIN_RGB_G = 2, PIN_RGB_B = 5; // 2 RGB LEDs: R 330 ohm, G 100 ohm, B 100 ohm (each leg)

// ============================================================================
//  SECTION 6 - TYPES AND SHARED VARIABLES
//  (Types are declared up here on purpose: the Arduino IDE puts a copy of every function's first line
//   above the first function, so a type used by a function must already exist above it.)
// ============================================================================

enum Mode { MODE_LINE = 0, MODE_MANUAL = 1, MODE_EXPLORE = 2 };
const int MODE_COUNT = 3;

enum LineState    { LF_IDLE, LF_RUNNING, LF_FINISHED, LF_LOST };                       // LINE: the 4 situations
enum ManualState  { MN_OFF,  MN_READY, MN_DRIVE, MN_TURN, MN_TEST };                   // MANUAL: OFF = control off, READY = on and still, DRIVE, timed TURN, motor TEST
enum ExploreState { EX_IDLE, EX_DRIVE, EX_TURN, EX_SETTLE, EX_STOPPED, EX_TEST };      // EXPLORE

struct Knob     { const char* name; int* value; int lo, hi, def; };     // one setting (name, where it lives, range, factory value)
struct CarEvent { unsigned long id; const char* code; int arg; };      // MANUAL: one message from the car to the phone
struct TestStep { int l, r, ms; };                                      // one step of a motor test (-1/0/+1 per side)
struct Req      { String n, v, c, x, y, e, d; };                       // what a phone request carries (name, value, command, x, y, last event, degrees)
struct IrCal    { uint16_t magic; uint16_t lo[3]; uint16_t hi[3]; uint8_t blackHigh[3]; uint8_t ok; };   // LINE analog calibration

// The lock: the web task (phone requests) and loop() share the car's variables, so only one of them works on them at a time.
SemaphoreHandle_t stateLock = NULL;
struct Lock {
  Lock()  { if (stateLock) xSemaphoreTakeRecursive(stateLock, portMAX_DELAY); }
  ~Lock() { if (stateLock) xSemaphoreGiveRecursive(stateLock); }
};

Mode currentMode = MODE_LINE;        // the mode the car is in right now
uint32_t loopGap = 0;                // how many ms passed since the previous thinking step (about 5 is perfect)
int bootReason = 0;                  // why the board last restarted (1 = power on, 9 = brownout ...)


// ============================================================================
//  SECTION 7 - SHARED PARTS (used by all three modes)
//  Motors, servo, sonar, the GO switch, the MODE button and the lights live here ONCE.
//  You do not need to change anything below this line.
// ============================================================================

float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

bool isNumber(const String& t) {          // "60" or "-38" : only digits, maybe a minus in front
  if (t.length() == 0) return false;
  for (unsigned i = 0; i < t.length(); i++) {
    const char c = t[i];
    if (!((c >= '0' && c <= '9') || (i == 0 && c == '-' && t.length() > 1))) return false;
  }
  return true;
}

// ---- 7.1  PWM = how we set the speed (hides the difference between ESP32 core 2.x and 3.x) ----------
bool pwmAttach(uint8_t pin, uint8_t ch, uint32_t hz, uint8_t bits) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  return ledcAttachChannel(pin, hz, bits, ch);   // explicit channel: ch0 servo, ch2-3 motors, ch4-8 lights (a timer serves 2 neighbouring channels, they must not mix frequencies)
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

// ---- 7.2  Motors --------------------------------------------------------------------------------------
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
// Short-circuit brake (L298N: both IN pins equal + EN on = "fast stop"): a much shorter rolling distance than just switching the power off.
void brakeSide(uint8_t en, uint8_t ch, uint8_t in1, uint8_t in2) {
  digitalWrite(in1, LOW); digitalWrite(in2, LOW); pwmWrite(en, ch, (1 << MOTOR_BITS) - 1);
}

volatile bool motorsMoving = false;   // read by the guard dog task: are the motors powered right now?
volatile bool guardCut = false;       // set by the guard dog when it cut the power

// THE ONE PLACE where the two motor sides are switched on.  l, r = percent (+ = forward).
// swapSides = true: the "left" numbers go to the pins of the right side (and the other way round).
// Every mode passes ITS OWN swap setting here (LF_SWAP_SIDES / MN_SWAP_SIDES / EX_SWAP_SIDES).
void driveLR(int l, int r, bool swapSides) {
  if (guardCut) return;               // the guard dog cut the power: stay off until loop() has dealt with it
  motorsMoving = (l != 0 || r != 0);
  if (swapSides) {
    driveSide(PIN_ENB, 3, PIN_IN3, PIN_IN4, l, REVERSE_RIGHT);
    driveSide(PIN_ENA, 2, PIN_IN1, PIN_IN2, r, REVERSE_LEFT);
  } else {
    driveSide(PIN_ENA, 2, PIN_IN1, PIN_IN2, l, REVERSE_LEFT);
    driveSide(PIN_ENB, 3, PIN_IN3, PIN_IN4, r, REVERSE_RIGHT);
  }
}
void brakeBoth() {                    // short-circuit brake on both sides
  if (guardCut) return;
  brakeSide(PIN_ENA, 2, PIN_IN1, PIN_IN2);
  brakeSide(PIN_ENB, 3, PIN_IN3, PIN_IN4);
  motorsMoving = false;
}
void motorsOffNow() {                 // power off on both sides (free-wheel)
  driveSide(PIN_ENA, 2, PIN_IN1, PIN_IN2, 0, REVERSE_LEFT);
  driveSide(PIN_ENB, 3, PIN_IN3, PIN_IN4, 0, REVERSE_RIGHT);
  motorsMoving = false;
}

// ---- The guard dog -------------------------------------------------------------------------------------
// A tiny second task that runs next to loop(). loop() writes "I am alive" into loopBeat every pass.
// If it stops doing so (something froze) while the motors are running, the guard cuts the power.
// Even a frozen loop can then never leave the car driving.  (It protects ALL three modes.)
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
void delayBeat(int ms) {              // a delay() that keeps the guard dog happy (only for the slow Serial test commands)
  const uint32_t end = millis() + (uint32_t)ms;
  while ((int32_t)(millis() - end) < 0) { loopBeat = millis(); delay(5); }
}

// ---- 7.3  Servo + sonar ---------------------------------------------------------------------------------
int servoAngle = 90;                  // where the servo is told to be (0 = right, 90 = ahead, 180 = left)
uint32_t servoReadyAt = 0;            // when the servo has arrived and stopped shaking
void servoWriteAngle(int angle, bool flip) {          // 544..2400 microseconds = 0..180 degrees
  const float us = 544 + (2400 - 544) * ((flip ? 180 - angle : angle) / 180.0f);
  pwmWrite(PIN_SERVO, 0, (uint32_t)(us / 20000.0f * 16383 + 0.5f));
}
bool servoReady(uint32_t now) { return (int32_t)(now - servoReadyAt) >= 0; }

uint32_t pingCount = 0;               // how many pings were sent (LINE mode keeps this at 0: you can watch it on Serial)
// One distance reading. Returns true and the distance in cm, or false = NO ECHO
// (nothing came back: a wall at a slanted angle, or too far). NO ECHO is NEVER "free road".
// In LINE mode this function refuses to ping at all: the sonar is fully OFF there.
bool ping(float& cm) {
  if (currentMode == MODE_LINE) return false;
  digitalWrite(PIN_TRIG, LOW); delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(10); digitalWrite(PIN_TRIG, LOW);
  pingCount++;
  const unsigned long w = pulseIn(PIN_ECHO, HIGH, ECHO_TIMEOUT_US);   // microseconds the echo took
  if (w < 150) return false;                                          // shorter than 2.5 cm = garbage
  cm = w / 58.0f;
  if (cm < 3) cm = 3;
  return true;
}

// ---- 7.4  Inputs: the GO switch and the MODE push button -----------------------------------------------
bool goStable = false, goLast = false; uint32_t goChange = 0;
bool goPressedEvent = false;          // GO was just closed (switch ON / button pressed)
bool goChangedEvent = false;          // GO just changed (either way)
void updateGo(uint32_t now) {         // reads GO with a 30 ms debounce
  goPressedEvent = goChangedEvent = false;
  const bool raw = (digitalRead(PIN_GO) == LOW);         // closed to GND = ON / pressed
  if (raw != goLast) { goLast = raw; goChange = now; }
  if (raw != goStable && now - goChange >= 30) { goStable = raw; goChangedEvent = true; if (raw) goPressedEvent = true; }
}

bool btnStable = false, btnLast = false; uint32_t btnChange = 0;
bool btnPressEvent = false;           // the MODE button was just pressed (one event per press)
void updateModeButton(uint32_t now) { // reads the MODE button with a debounce
  btnPressEvent = false;
  if (!MODE_BUTTON) return;
  const bool raw = (digitalRead(PIN_MODE_BTN) == LOW);   // pressed = closed to GND
  if (raw != btnLast) { btnLast = raw; btnChange = now; }
  if (raw != btnStable && now - btnChange >= (uint32_t)BUTTON_DEBOUNCE_MS) {
    btnStable = raw;
    if (raw) { btnPressEvent = true; Serial.println(F("[BUTTON] MODE button pressed")); }
  }
}

// ---- 7.5  Settings tables (the same helpers serve the Serial Monitor and the phone page) -----------------
// Change one setting by its name. Returns false if the name does not exist. The value is kept inside its allowed range.
bool knobSet(const Knob* t, int n, const String& name, int v, int& oldV, int& newV) {
  for (int i = 0; i < n; i++) {
    if (name == t[i].name) {
      oldV = *t[i].value;
      *t[i].value = (int)clampf((float)v, (float)t[i].lo, (float)t[i].hi);
      newV = *t[i].value;
      return true;
    }
  }
  return false;
}
void knobsAppend(String& j, const Knob* t, int n) {       // adds  {"n":..,"v":..,"lo":..,"hi":..,"def":..}  for every knob
  for (int i = 0; i < n; i++) {
    if (j.length() > 1) j += ",";
    j += "{\"n\":\""; j += t[i].name;
    j += "\",\"v\":"; j += *t[i].value;
    j += ",\"lo\":"; j += t[i].lo;
    j += ",\"hi\":"; j += t[i].hi;
    j += ",\"def\":"; j += t[i].def; j += "}";
  }
}
void knobsPrint(const Knob* t, int n) {
  for (int i = 0; i < n; i++) { Serial.print(t[i].name); Serial.print(F(" = ")); Serial.println(*t[i].value); }
}

// The lights settings are shared by every mode.
Knob lightKnobs[] = {
  {"headlights", &HEADLIGHTS, 0, 1, 0}, {"rgb_mode", &RGB_MODE, 0, 3, 1}, {"rgb_bright", &RGB_BRIGHT, 0, 100, 100},
};
const int LIGHT_KNOB_COUNT = LIGHTS ? (int)(sizeof(lightKnobs) / sizeof(lightKnobs[0])) : 0;

// ---- 7.6  Lights (they work in every mode) --------------------------------------------------------------
// Front: 2 white LEDs (a switch).  Rear: 2 red LEDs (on when the car is not moving).
// Underglow: 2 RGB LEDs with a few smooth show modes.  Nothing here touches the driving:
// it only writes 5 LED pins, at most every 30 ms.   When the mode just changed, the underglow flashes the mode colour.
uint32_t modeFlashAt = 0;             // when the last mode change happened (0 = nothing to show)
const int FLASH_ON_MS = 160, FLASH_OFF_MS = 160;      // one blink = on 160 ms, off 160 ms. The number of blinks = the mode number (1, 2, 3)
bool modeFlashOn(uint32_t now) {      // is the mode-change blink "on" right now?  (also used by the green LED)
  if (modeFlashAt == 0) return false;
  const uint32_t t = now - modeFlashAt;
  const uint32_t slot = FLASH_ON_MS + FLASH_OFF_MS;
  const uint32_t blinks = (uint32_t)currentMode + 1;
  return (t < blinks * slot) && ((t % slot) < (uint32_t)FLASH_ON_MS);
}
bool modeFlashActive(uint32_t now) {  // is the mode-change signal still running?
  if (modeFlashAt == 0) return false;
  return (now - modeFlashAt) < ((uint32_t)currentMode + 1) * (uint32_t)(FLASH_ON_MS + FLASH_OFF_MS) + 300;
}
bool modeIsBusy();                    // SECTION 11
#if LIGHTS
const uint32_t LIGHT_HZ = 5000; const uint8_t LIGHT_BITS = 8;                 // LED brightness 0..255
const uint8_t CH_FRONT = 4, CH_REAR = 5, CH_R = 6, CH_G = 7, CH_B = 8;       // (channel numbers are only used by ESP32 core 2.x)

void lightsBegin() {
  pwmAttach(PIN_LIGHT_FRONT, CH_FRONT, LIGHT_HZ, LIGHT_BITS);
  pwmAttach(PIN_LIGHT_REAR,  CH_REAR,  LIGHT_HZ, LIGHT_BITS);
  pwmAttach(PIN_RGB_R, CH_R, LIGHT_HZ, LIGHT_BITS);
  pwmAttach(PIN_RGB_G, CH_G, LIGHT_HZ, LIGHT_BITS);
  pwmAttach(PIN_RGB_B, CH_B, LIGHT_HZ, LIGHT_BITS);
}
// A colour 0..255 -> LED duty. The square makes the fades look smooth to the eye.
int ledValue(int v, int bright) {
  v = constrain(v, 0, 255);
  int out = (v * v / 255) * bright / 100;
  return RGB_COMMON_ANODE ? 255 - out : out;
}
void setRgb(int r, int g, int b, int bright) {
  const int br = constrain(bright, 0, 100);
  pwmWrite(PIN_RGB_R, CH_R, (uint32_t)ledValue(r, br));
  pwmWrite(PIN_RGB_G, CH_G, (uint32_t)ledValue(g, br));
  pwmWrite(PIN_RGB_B, CH_B, (uint32_t)ledValue(b, br));
}
int mix(int a, int b, float t) { return (int)(a + (b - a) * t + 0.5f); }
void hueToRgb(int h, int& r, int& g, int& b) {          // h 0..359, full colour
  h %= 360; const int x = (h % 60) * 255 / 60;
  switch (h / 60) {
    case 0: r = 255; g = x;       b = 0;       break;
    case 1: r = 255 - x; g = 255; b = 0;       break;
    case 2: r = 0;   g = 255;     b = x;       break;
    case 3: r = 0;   g = 255 - x; b = 255;     break;
    case 4: r = x;   g = 0;       b = 255;     break;
    default: r = 255; g = 0;      b = 255 - x; break;
  }
}
float lightsSpeedNow();               // average wheel speed of the active mode (0..100), SECTION 11

void lightsUpdate(uint32_t now) {
  static uint32_t last = 0;
  if (now - last < 30) return;                          // 30 ms is plenty for lights
  last = now;
  pwmWrite(PIN_LIGHT_FRONT, CH_FRONT, HEADLIGHTS ? 255 : 0);
  pwmWrite(PIN_LIGHT_REAR,  CH_REAR,  modeIsBusy() ? 0 : 255);       // brake-light idea: red when not moving
  if (modeFlashActive(now)) {                           // the mode just changed: blink the mode colour (1, 2 or 3 blinks)
    if (!modeFlashOn(now)) { setRgb(0, 0, 0, 100); return; }
    const int bright = RGB_BRIGHT < 40 ? 40 : RGB_BRIGHT;            // visible even when the underglow is dimmed down
    if (currentMode == MODE_LINE)        setRgb(255, 190, 0, bright);   // LINE    = yellow
    else if (currentMode == MODE_MANUAL) setRgb(0, 110, 255, bright);   // MANUAL  = blue
    else                                 setRgb(190, 0, 255, bright);   // EXPLORE = purple
    return;
  }
  int r = 0, g = 0, b = 0;
  if (RGB_MODE == 1) {                                  // SCOUT: yellow -> amber -> warm white -> yellow, 9 s per round
    static const int K[3][3] = { {255, 200, 0}, {255, 110, 0}, {255, 230, 150} };
    const float ph = (now % 9000) / 3000.0f;            // 0..3
    const int a = (int)ph % 3, c = (a + 1) % 3;
    float t = ph - (int)ph; t = t * t * (3 - 2 * t);    // smooth step
    r = mix(K[a][0], K[c][0], t); g = mix(K[a][1], K[c][1], t); b = mix(K[a][2], K[c][2], t);
  } else if (RGB_MODE == 2) {                           // FLOW: full rainbow, 12 s per round
    hueToRgb((int)((now % 12000) * 360UL / 12000UL), r, g, b);
  } else if (RGB_MODE == 3) {                           // SPEED: blue still -> yellow -> red at full speed
    float sp = lightsSpeedNow(); if (sp > 100) sp = 100;
    hueToRgb(240 - (int)(sp * 2.4f + 0.5f), r, g, b);   // 240 = blue ... 0 = red
  }
  setRgb(r, g, b, RGB_BRIGHT);
}
#endif


// ============================================================================
//  SECTION 8 - THE LINE MODE  (everything here starts with lf_ / LF_ and uses ONLY the LF_ settings)
//  It follows the black line with the 3 IR sensors. The sonar is never used here (ping() refuses in this mode).
// ============================================================================

// ---- 8.1  LINE motors ----------------------------------------------------------
// What the motors are really doing right now (moves slowly toward the target).
float lf_nowLeft = 0, lf_nowRight = 0;      // percent
int   lf_targetLeft = 0, lf_targetRight = 0;// percent, set by the line logic

int lf_fixSpeed(float v, int trim) {     // trim + "motors don't move under LF_MIN_MOVE"
  v = v * trim / 100.0f;
  if (v > 0 && v < LF_MIN_MOVE) v = LF_MIN_MOVE;
  if (v < 0 && v > -LF_MIN_MOVE) v = -LF_MIN_MOVE;
  if (v > 100) v = 100;
  if (v < -100) v = -100;
  return (int)(v + (v >= 0 ? 0.5f : -0.5f));
}

void lf_motorsStopNow() {
  lf_nowLeft = lf_nowRight = 0; lf_targetLeft = lf_targetRight = 0;
  driveLR(0, 0, LF_SWAP_SIDES != 0);
}

// Called every LOOP_MS: move the real speed a small step toward the target.
// This is what makes the car smooth (no sudden jumps, less wheel slip).
void lf_motorsUpdate() {
  const float step = LF_RAMP_PER_SEC * LOOP_MS / 1000.0f;
  float dl = lf_targetLeft  - lf_nowLeft;   if (dl >  step) dl =  step; if (dl < -step) dl = -step;
  float dr = lf_targetRight - lf_nowRight;  if (dr >  step) dr =  step; if (dr < -step) dr = -step;
  lf_nowLeft += dl; lf_nowRight += dr;
  const int l = (lf_nowLeft  == 0) ? 0 : lf_fixSpeed(lf_nowLeft,  LF_TRIM_LEFT);
  const int r = (lf_nowRight == 0) ? 0 : lf_fixSpeed(lf_nowRight, LF_TRIM_RIGHT);
  driveLR(l, r, LF_SWAP_SIDES != 0);
}

// the IR pins of the LINE mode: the shared ones, or swapped when LF_SWAP_IR is true
const uint8_t LF_PIN_IR_L = LF_SWAP_IR ? PIN_IR_R : PIN_IR_L, LF_PIN_IR_R = LF_SWAP_IR ? PIN_IR_L : PIN_IR_R;

// ---- 8.2  LINE sensors ------------------------------------------------------------
// Returns the pattern as a number 0..7:  left=4, centre=2, right=1
//   010 -> 2     110 -> 6     011 -> 3     100 -> 4     001 -> 1     000 -> 0     111 -> 7
bool lf_seesBlack(uint8_t pin) { return (digitalRead(pin) == HIGH) == LF_BLACK_IS_HIGH; }

int lf_readPattern() {
  return (lf_seesBlack(LF_PIN_IR_L) ? 4 : 0) | (lf_seesBlack(PIN_IR_C) ? 2 : 0) | (lf_seesBlack(LF_PIN_IR_R) ? 1 : 0);
}

// ---- 8.2b  LINE analog sensors (only used when ANALOG_IR is 1) ----------------------
// Each sensor gives a raw number 0..4095. Calibration finds, for each sensor, the number it gives on
// white and on black. Then  dark = 0 (white) ... 1 (black)  and the line position is the "centre of
// darkness":  e = (right - left) / (left + centre + right)   ->  -1 = line far left ... +1 = far right.
IrCal lf_cal = {0x1A5C, {0, 0, 0}, {4095, 4095, 4095}, {1, 1, 1}, 0};
Preferences lf_calStore;
const uint8_t lf_IR_PIN[3] = {LF_PIN_IR_L, PIN_IR_C, LF_PIN_IR_R};
int   lf_irRaw[3] = {0, 0, 0};
float lf_irDark[3] = {0, 0, 0};
float lf_lineE = 0, lf_lineEf = 0, lf_lineRate = 0, lf_lineEeff = 0;   // line position, smoothed, its speed, and the value used to steer
bool  lf_lineSeen = false;              // analog: is there any darkness under the sensors?
int   lf_analogPattern = 0;             // the same 0..7 pattern, made from the analog values (black if dark > 0.5)
uint32_t lf_calUntil = 0;               // 0 = not calibrating
int   lf_calN = 0; uint16_t lf_calHist[3][64];   // a histogram of the raw numbers seen while calibrating (64 steps of 64)
const char* lf_calMsg = "";             // shown on the phone page

int lf_readRaw(uint8_t pin) { long s = 0; for (int i = 0; i < 4; i++) s += analogRead(pin); return (int)(s / 4); }
bool lf_analogOn() { return LF_ANALOG_IR == 1 && lf_cal.ok; }

void lf_loadCal() {
  IrCal t;
  if (lf_calStore.begin("irc", true)) {
    if (lf_calStore.getBytesLength("c") == sizeof(t)) { lf_calStore.getBytes("c", &t, sizeof(t)); if (t.magic == 0x1A5C) lf_cal = t; }
    lf_calStore.end();
  }
}
void lf_saveCal() { if (lf_calStore.begin("irc", false)) { lf_calStore.putBytes("c", &lf_cal, sizeof(lf_cal)); lf_calStore.end(); } }

void lf_startCal() {
  if (lf_calUntil != 0) return;
  for (int i = 0; i < 3; i++) for (int b = 0; b < 64; b++) lf_calHist[i][b] = 0;
  lf_calN = 0; lf_calUntil = millis() + LF_CAL_MS; if (lf_calUntil == 0) lf_calUntil = 1;
  lf_calMsg = "CALIBRATING: slide the car over the line, left-right and forward, for 6 s";
  digitalWrite(PIN_LED_GREEN, HIGH); digitalWrite(PIN_LED_RED, HIGH);   // both LEDs on = calibrating
  Serial.println(F("[CAL] for 6 seconds slide the car over the line (left-right and forward-back). Every sensor must see BOTH white floor and the black line. Mostly white floor please."));
}
void lf_calSample() {
  for (int i = 0; i < 3; i++) { const int v = lf_readRaw(lf_IR_PIN[i]); lf_irRaw[i] = v; lf_calHist[i][constrain(v, 0, 4095) >> 6]++; }
  if (lf_calN < 30000) lf_calN++;
}
void lf_calFinish() {
  lf_calUntil = 0;
  digitalWrite(PIN_LED_GREEN, LOW); digitalWrite(PIN_LED_RED, LOW);
  bool good = (lf_calN > 50);
  int highCount = 0;
  for (int i = 0; i < 3 && lf_calN > 0; i++) {
    // WHITE level = the most common number (the floor is under the sensor most of the time),
    // BLACK level = the average of the highest/lowest few percent on the other side. (Robust against noise.)
    int m = 0; for (int b = 1; b < 64; b++) if (lf_calHist[i][b] > lf_calHist[i][m]) m = b;
    long wsum = 0, wcnt = 0;
    for (int b = (m > 0 ? m - 1 : 0); b <= (m < 63 ? m + 1 : 63); b++) { wsum += (long)lf_calHist[i][b] * (b * 64 + 32); wcnt += lf_calHist[i][b]; }
    const float white = (float)wsum / (wcnt ? wcnt : 1);
    int lowEnd = 0, highEnd = 63; while (lowEnd < 63 && lf_calHist[i][lowEnd] == 0) lowEnd++; while (highEnd > 0 && lf_calHist[i][highEnd] == 0) highEnd--;
    // black is the END that is farther away from the white level
    const bool bh = ((highEnd * 64 + 32) - white) > (white - (lowEnd * 64 + 32));   // far end is above the white level
    const long need = (lf_calN * 3L) / 100 > 3 ? (lf_calN * 3L) / 100 : 3;               // the extreme 3 percent of the samples
    long acc = 0, bsum = 0, bcnt = 0;
    for (int k = 0; k < 64 && acc < need; k++) { const int b = bh ? 63 - k : k; acc += lf_calHist[i][b]; bsum += (long)lf_calHist[i][b] * (b * 64 + 32); bcnt += lf_calHist[i][b]; }
    const float black = (float)bsum / (bcnt ? bcnt : 1);
    const float lo = bh ? white : black, hi = bh ? black : white;
    if (hi - lo < 300) good = false;                        // the sensor never saw both white and black (a range under 300 is too small to use)
    lf_cal.lo[i] = (uint16_t)lo; lf_cal.hi[i] = (uint16_t)hi; lf_cal.blackHigh[i] = bh ? 1 : 0; highCount += bh ? 1 : 0;
    Serial.print(F("[CAL] sensor ")); Serial.print(i == 0 ? F("L") : (i == 1 ? F("C") : F("R")));
    Serial.print(F(": white/black range ")); Serial.print((int)lo); Serial.print(F("..")); Serial.print((int)hi);
    Serial.print(F("  black = ")); Serial.println(bh ? F("HIGH number") : F("LOW number"));
  }
  bool disagree = false;
  if (good && highCount != 0 && highCount != 3) { Serial.println(F("[CAL] WARNING: the 3 sensors disagree about which end is black - slide again with mostly WHITE floor under them.")); good = false; disagree = true; }
  lf_cal.ok = good ? 1 : 0;
  if (disagree) { lf_calMsg = "calibration FAILED: the sensors disagree - slide again over mostly white floor"; }
  else if (good) { lf_saveCal(); lf_calMsg = "calibration OK (saved)"; Serial.println(F("[CAL] OK, saved. Set  analog 1  (or ANALOG_IR 1 in the code) to use it.")); }
  else { lf_calMsg = "calibration FAILED: check the A0 wires and slide again"; Serial.println(F("[CAL] FAILED: a sensor never saw both white and black. Are the wires on A0 (not D0)? Sensors powered from 3V3? Try again.")); }
}
void lf_updateAnalog() {
  float sum = 0;
  for (int i = 0; i < 3; i++) {
    lf_irRaw[i] = lf_readRaw(lf_IR_PIN[i]);
    const float span = (float)(lf_cal.hi[i] - lf_cal.lo[i]);
    float d = lf_cal.blackHigh[i] ? (lf_irRaw[i] - lf_cal.lo[i]) / span : (lf_cal.hi[i] - lf_irRaw[i]) / span;
    d = (d - 0.07f) / 0.86f;                                // a small dead band: floor noise and a pale tape edge count as 0 / 1
    lf_irDark[i] = constrain(d, 0.0f, 1.0f); sum += lf_irDark[i];
  }
  lf_analogPattern = (lf_irDark[0] > 0.5f ? 4 : 0) | (lf_irDark[1] > 0.5f ? 2 : 0) | (lf_irDark[2] > 0.5f ? 1 : 0);
  lf_lineSeen = (lf_irDark[0] > 0.25f || lf_irDark[1] > 0.25f || lf_irDark[2] > 0.25f);
  if (lf_lineSeen) lf_lineE = (lf_irDark[2] - lf_irDark[0]) / sum;     // else: keep the last position
  const float a = LOOP_MS / (float)(LF_E_SMOOTH_MS + LOOP_MS);
  const float prev = lf_lineEf;
  lf_lineEf += a * (lf_lineE - lf_lineEf);
  const float rate = (lf_lineEf - prev) / (LOOP_MS / 1000.0f);   // line position change per second
  lf_lineRate += (rate - lf_lineRate) * (LOOP_MS / (float)(20 + LOOP_MS));
  lf_lineEeff = constrain(lf_lineEf + LF_D_GAIN * 0.01f * lf_lineRate, -1.0f, 1.0f);
}

int lf_stablePattern = 0;               // the pattern we trust (seen FILTER_READS times in a row)
int lf_lastRead = 0, lf_sameCount = 0;
void lf_updatePattern() {
  if (lf_calUntil != 0) {               // calibrating: only collect numbers
    lf_calSample();
    if ((int32_t)(millis() - lf_calUntil) >= 0) lf_calFinish();
    return;
  }
  int p;
  if (lf_analogOn()) { lf_updateAnalog(); p = lf_analogPattern; } else p = lf_readPattern();
  if (p == lf_lastRead) { if (lf_sameCount < 1000) lf_sameCount++; } else { lf_lastRead = p; lf_sameCount = 1; }
  if (lf_sameCount >= LF_FILTER_READS) lf_stablePattern = p;
}

// ---- 8.3  Start / stop (the GO switch is read once for all modes in SECTION 7) ----------
bool lf_buttonLatch = false;            // only used when GO_IS_SWITCH = false
bool lf_remoteRun = false;              // the phone pressed START (only with WIFI_PANEL 1). The real switch always wins:
                                        // any change of the real switch/button clears it.
bool lf_wantRun() {                     // does the person want the car to run?
  if (goChangedEvent) lf_remoteRun = false;
  if (!GO_IS_SWITCH && goPressedEvent) lf_buttonLatch = !lf_buttonLatch;
  const bool physical = GO_IS_SWITCH ? goStable : lf_buttonLatch;
  return physical || lf_remoteRun;
}

// ---- 8.4  The line logic -----------------------------------------------------
LineState lf_state = LF_IDLE;
bool lf_armed = false;                  // true after we saw the switch OFF (so power-up with switch ON does not start)

int  lf_lastSide = 0;                   // -1 = line was last seen on the left, +1 = on the right
uint32_t lf_runStart = 0;
uint32_t lf_goodSince = 0;              // last time the pattern was 010, 110 or 011 (a "good" pattern)
uint32_t lf_lostSince = 0;              // when pattern became 000 (0 = not lost now)
float lf_straightNow = 0;               // the straight-line speed right now (climbs after a corner)
uint32_t lf_lastHard = 0;               // last time the car had to turn hard
uint32_t lf_barSince = 0;               // when pattern became 111 (0 = not now)
uint32_t lf_lineSince = 0;              // when a normal line pattern started (0 = not now)
bool lf_sawBar = false;                 // a black bar was seen and nothing else since
const char* lf_action = "-";            // text shown on Serial
const char* lf_lastResult = "-";        // how the last run ended (the phone page shows it)
uint32_t lf_lastRunMs = 0;              // how long the last run lasted (ms) - your LAP TIME when it ends at the finish bar
uint32_t lf_loopGapMax = 0;             // longest time between two thinking steps (ms) while running; ~5 is perfect

void lf_setTarget(int l, int r, const char* what) { lf_targetLeft = l; lf_targetRight = r; lf_action = what; }

void lf_stopRun(LineState why, const char* text) {
  if (lf_state == LF_RUNNING) lf_lastRunMs = millis() - lf_runStart;   // time of this run
  lf_motorsStopNow();
  lf_state = why;
  lf_armed = false;                     // to start again: switch OFF, then ON (button: press to clear, press to start)
  digitalWrite(PIN_LED_GREEN, why == LF_FINISHED ? HIGH : LOW);
  digitalWrite(PIN_LED_RED,   why == LF_LOST     ? HIGH : LOW);
  lf_lastResult = text;
  Serial.print(F("[STOP] ")); Serial.print(text);
  Serial.print(F("   time=")); Serial.print((int)(lf_lastRunMs / 1000)); Serial.print(F(".")); Serial.print((int)((lf_lastRunMs % 1000) / 100)); Serial.println(F(" s"));
}

void lf_goIdle() {
  lf_motorsStopNow(); lf_state = LF_IDLE;
  digitalWrite(PIN_LED_GREEN, LOW); digitalWrite(PIN_LED_RED, LOW);
}

void lf_startRun(uint32_t now) {
  if (LF_ANALOG_IR == 1 && !lf_cal.ok) {
    lf_stopRun(LF_LOST, "analog sensors are not calibrated - type  cal  (or the phone button), then try again");
    return;
  }
  if (lf_stablePattern == 0 && !(lf_analogOn() && lf_lineSeen)) {          // no line under the car: do not start
    lf_stopRun(LF_LOST, "no line under the sensors - put the car on the line, then switch OFF and ON");
    return;
  }
  lf_state = LF_RUNNING; lf_runStart = now; lf_goodSince = now; lf_lostSince = 0; lf_barSince = 0; lf_lineSince = 0; lf_sawBar = false;
  lf_lastSide = 0; lf_nowLeft = lf_nowRight = 0;
  lf_lastHard = now; lf_straightNow = (LF_SPEED_CAREFUL < LF_SPEED_STRAIGHT) ? LF_SPEED_CAREFUL : LF_SPEED_STRAIGHT;
  lf_setTarget((int)lf_straightNow, (int)lf_straightNow, "START");
  digitalWrite(PIN_LED_GREEN, HIGH); digitalWrite(PIN_LED_RED, LOW);
  lf_lastResult = "RUNNING"; lf_loopGapMax = 0; lf_lastRunMs = 0;
  Serial.println(F("[START]"));
}

// A hard turn or a lost line = a corner: go back to the careful speed.
void lf_slowForCorner(uint32_t now) {
  lf_lastHard = now;
  lf_straightNow = (LF_SPEED_CAREFUL < LF_SPEED_STRAIGHT) ? LF_SPEED_CAREFUL : LF_SPEED_STRAIGHT;
}

// ANALOG steering. e = line position (-1 far left ... 0 middle ... +1 far right).
// The wheel speeds slide smoothly between the same three settings you already tune:
//   e = 0    -> straight          (fast, fast)
//   e = 0.5  -> the soft turn     (soft_out outside, soft_in inside)      = where pattern 110 / 011 used to be
//   e = 1    -> the hard turn     (hard_out outside, hard_in inside)      = where pattern 100 / 001 used to be
void lf_analogSteer(uint32_t now, int fast, int softOuter) {
  const float e = lf_lineEeff, a = fabsf(e);
  if (e < -0.05f) lf_lastSide = -1; else if (e > 0.05f) lf_lastSide = +1;
  const bool boost = (now - lf_goodSince >= (uint32_t)LF_BOOST_AFTER_MS);
  const int hardOut = boost ? LF_BOOST_OUTER : LF_TURN_HARD_OUTER;
  const int hardIn  = boost ? LF_BOOST_INNER : LF_TURN_HARD_INNER;
  const int softIn = (LF_TURN_SOFT_INNER < fast - 10) ? LF_TURN_SOFT_INNER : fast - 10;   // the inside wheel must always be clearly slower than the straight speed
  float outer, inner;
  if (a <= 0.5f) { const float t = a / 0.5f;          outer = fast + (softOuter - fast) * t;              inner = fast + (softIn - fast) * t; }
  else           { const float t = (a - 0.5f) / 0.5f; outer = softOuter + (hardOut - softOuter) * t;      inner = softIn + (hardIn - softIn) * t; }
  if (a > 0.75f) lf_slowForCorner(now);
  const int o = (int)(outer + (outer >= 0 ? 0.5f : -0.5f)), n = (int)(inner + (inner >= 0 ? 0.5f : -0.5f));
  if (e < 0) lf_setTarget(n, o, a > 0.75f ? "A-HARD-LEFT"  : (a > 0.08f ? "A-LEFT"  : "A-STRAIGHT"));
  else       lf_setTarget(o, n, a > 0.75f ? "A-HARD-RIGHT" : (a > 0.08f ? "A-RIGHT" : "A-STRAIGHT"));
}

// The brain. Looks at the pattern and sets the wheel targets.
void lf_followLine(uint32_t now) {
  const int p = lf_stablePattern;
  const bool armedFinish = (LF_FINISH_ON == 1) && (now - lf_runStart >= (uint32_t)LF_FINISH_ARM_MS);

  // ----- speed on the straight: careful after a hard turn, then climbs back up -----
  if (now - lf_lastHard >= (uint32_t)LF_CRUISE_AFTER_MS) lf_straightNow += LF_SPEED_UP_PER_SEC * LOOP_MS / 1000.0f;
  if (lf_straightNow > LF_SPEED_STRAIGHT) lf_straightNow = LF_SPEED_STRAIGHT;
  const int fast = (int)(lf_straightNow + 0.5f);                                  // speed for pattern 010
  const int softOuter = (LF_TURN_SOFT_OUTER < fast) ? LF_TURN_SOFT_OUTER : fast;     // never faster than the straight

  // ----- bar bookkeeping (all three black) -----
  if (p == 7) {
    if (lf_barSince == 0) lf_barSince = now;
    if (now - lf_barSince >= 30) lf_sawBar = true;
    if (armedFinish && now - lf_barSince >= (uint32_t)LF_HAND_STOP_MS) { lf_stopRun(LF_FINISHED, "all three sensors black"); return; }
  } else {
    lf_barSince = 0;
  }
  // If a normal line pattern comes back and STAYS for BAR_FORGET_MS, the line goes on after the
  // black part: it was a corner, not the finish. (One short flicker does not count.)
  if (p == 2 || p == 6 || p == 3 || p == 4 || p == 1) {
    if (lf_lineSince == 0) lf_lineSince = now;
    if (now - lf_lineSince >= (uint32_t)LF_BAR_FORGET_MS) lf_sawBar = false;
  } else {
    lf_lineSince = 0;
  }

  // ----- lost bookkeeping -----
  const bool gone = (p == 0) && !(lf_analogOn() && lf_lineSeen);   // analog: a faint line still counts as seen
  if (gone) { if (lf_lostSince == 0) lf_lostSince = now; } else lf_lostSince = 0;
  if (p == 2 || p == 6 || p == 3) lf_goodSince = now;    // good patterns: the turn is under control

  // ----- ANALOG: steer in proportion to where the line is (instead of the 5 fixed steps below) -----
  if (lf_analogOn() && lf_lineSeen && p != 7 && p != 5 && !(p == 0 && lf_sawBar && armedFinish)) {
    lf_analogSteer(now, fast, softOuter);
    return;
  }

  switch (p) {
    case 2:  // 010  line in the middle
      lf_setTarget(fast, fast, "STRAIGHT");
      break;

    case 6:  // 110  line a little to the LEFT -> soft left (left wheel slower)
      lf_lastSide = -1;
      lf_setTarget(LF_TURN_SOFT_INNER, softOuter, "SOFT-LEFT");
      break;
    case 3:  // 011  line a little to the RIGHT -> soft right
      lf_lastSide = +1;
      lf_setTarget(softOuter, LF_TURN_SOFT_INNER, "SOFT-RIGHT");
      break;

    case 4:  // 100  line far LEFT -> hard left
      lf_lastSide = -1; lf_slowForCorner(now);
      if (now - lf_goodSince >= (uint32_t)LF_BOOST_AFTER_MS) lf_setTarget(LF_BOOST_INNER, LF_BOOST_OUTER, "BOOST-LEFT");
      else                                              lf_setTarget(LF_TURN_HARD_INNER, LF_TURN_HARD_OUTER, "HARD-LEFT");
      break;
    case 1:  // 001  line far RIGHT -> hard right
      lf_lastSide = +1; lf_slowForCorner(now);
      if (now - lf_goodSince >= (uint32_t)LF_BOOST_AFTER_MS) lf_setTarget(LF_BOOST_OUTER, LF_BOOST_INNER, "BOOST-RIGHT");
      else                                              lf_setTarget(LF_TURN_HARD_OUTER, LF_TURN_HARD_INNER, "HARD-RIGHT");
      break;

    case 0:  // 000  nothing under the sensors
      if (lf_sawBar && armedFinish) { lf_stopRun(LF_FINISHED, "finish line (black bar, then nothing)"); return; }
      if (lf_lastSide == 0) { lf_stopRun(LF_LOST, "line lost and no direction known"); return; }
      if (now - lf_lostSince >= (uint32_t)LF_LOST_STOP_MS) { lf_stopRun(LF_LOST, "line lost: not found again"); return; }
      lf_slowForCorner(now);
      // keep turning toward the side where the line was last seen
      if (now - lf_goodSince >= (uint32_t)LF_BOOST_AFTER_MS) {
        if (lf_lastSide < 0) lf_setTarget(LF_BOOST_INNER, LF_BOOST_OUTER, "SEARCH-BOOST-LEFT");
        else              lf_setTarget(LF_BOOST_OUTER, LF_BOOST_INNER, "SEARCH-BOOST-RIGHT");
      } else {
        if (lf_lastSide < 0) lf_setTarget(LF_TURN_HARD_INNER, LF_TURN_HARD_OUTER, "SEARCH-LEFT");
        else              lf_setTarget(LF_TURN_HARD_OUTER, LF_TURN_HARD_INNER, "SEARCH-RIGHT");
      }
      break;

    default: // 111 or 101: unusual -> keep doing what we were doing (targets stay as they are)
      lf_action = "HOLD";
      break;
  }
}

const char* lf_stateName() {
  switch (lf_state) { case LF_IDLE: return "IDLE"; case LF_RUNNING: return "RUN"; case LF_FINISHED: return "FINISHED"; default: return "LOST"; }
}
void lf_printStatus(uint32_t now) {
  static uint32_t last = 0;
  if (LF_PRINT_MS == 0 || now - last < (uint32_t)LF_PRINT_MS) return;
  last = now;
  const int p = lf_stablePattern;
  Serial.print(F("IR=")); Serial.print((p >> 2) & 1); Serial.print((p >> 1) & 1); Serial.print(p & 1);
  Serial.print(F("  ")); Serial.print(lf_stateName()); Serial.print(F("  ")); Serial.print(lf_action);
  if (lf_analogOn()) { Serial.print(F("  dark=")); Serial.print((int)(lf_irDark[0] * 100)); Serial.print(','); Serial.print((int)(lf_irDark[1] * 100)); Serial.print(','); Serial.print((int)(lf_irDark[2] * 100)); Serial.print(F(" e=")); Serial.print((int)(lf_lineEeff * 100)); }
  Serial.print(F("  L=")); Serial.print((int)lf_nowLeft); Serial.print(F(" R=")); Serial.print((int)lf_nowRight);
  Serial.print(F("  pings=")); Serial.println((unsigned long)pingCount);          // always 0 in LINE mode: the sonar is off
}

// ---- 8.5  LINE settings table + Serial commands ------------------------------------
// name on the phone page / Serial Monitor, where the number lives, lowest, highest, factory value
Knob lf_knobs[] = {
  {"straight",   &LF_SPEED_STRAIGHT,  0, 100, 95},   {"careful",   &LF_SPEED_CAREFUL,    0, 100, 75},  {"cruise_ms",  &LF_CRUISE_AFTER_MS, 0, 3000, 148},
  {"speed_up",   &LF_SPEED_UP_PER_SEC, 20, 2000, 598}, {"soft_out",  &LF_TURN_SOFT_OUTER, 0, 100, 90},  {"soft_in",    &LF_TURN_SOFT_INNER, -100, 100, 45},
  {"hard_out",   &LF_TURN_HARD_OUTER, 0, 100, 60},   {"hard_in",   &LF_TURN_HARD_INNER,  -100, 100, -62},
  {"boost_ms",   &LF_BOOST_AFTER_MS,  0, 5000, 240}, {"boost_out", &LF_BOOST_OUTER,      0, 100, 85},   {"boost_in",   &LF_BOOST_INNER, -100, 100, -70},
  {"finish",     &LF_FINISH_ON,       0, 1, 1},      {"bar_ms",    &LF_BAR_FORGET_MS,    0, 200, 12},
  {"lost_ms",    &LF_LOST_STOP_MS,    200, 20000, 2500}, {"ramp",  &LF_RAMP_PER_SEC,     50, 5000, 5000}, {"min_move",  &LF_MIN_MOVE, 0, 60, 30},
  {"trim_left",  &LF_TRIM_LEFT,       70, 100, 100}, {"trim_right", &LF_TRIM_RIGHT,       70, 100, 100}, {"swap_sides", &LF_SWAP_SIDES,       0, 1, 1},
  {"analog",     &LF_ANALOG_IR,       0, 1, 0},      {"d_gain",    &LF_D_GAIN,           0, 30, 4},      {"e_smooth",   &LF_E_SMOOTH_MS, 0, 60, 12},
};
const int LF_KNOB_COUNT = sizeof(lf_knobs) / sizeof(lf_knobs[0]);

void lf_help() {
  Serial.println(F("LINE commands:  name value  (example: straight 60)   show   defaults   cal (analog calibration)   raw (analog numbers)"));
  Serial.println(F("  Changes last until you reset the car. Write good numbers into the .ino (SECTION 2) to keep them."));
}
void lf_handleLine(String s) {           // s is already trimmed + lower case
  if (s == "show") { knobsPrint(lf_knobs, LF_KNOB_COUNT); knobsPrint(lightKnobs, LIGHT_KNOB_COUNT); return; }
  if (s == "defaults") { for (int i = 0; i < LF_KNOB_COUNT; i++) *lf_knobs[i].value = lf_knobs[i].def; Serial.println(F("[LINE] factory numbers restored")); return; }
  if (s == "cal") { if (lf_state == LF_RUNNING) Serial.println(F("[CAL] stop the car first")); else lf_startCal(); return; }
  if (s == "raw") {                      // the raw analog numbers (to check the A0 wires)
    for (int i = 0; i < 3; i++) { Serial.print(lf_readRaw(lf_IR_PIN[i])); Serial.print(i < 2 ? "  " : "\n"); }
    return;
  }
  const int sp = s.indexOf(' ');
  if (sp < 0) { Serial.println(F("? type: name value   or  help")); return; }
  const String name = s.substring(0, sp); String num = s.substring(sp + 1); num.trim();
  if (!isNumber(num)) { Serial.println(F("? the value must be a whole number, example: straight 60")); return; }
  int oldV = 0, newV = 0;
  if (knobSet(lf_knobs, LF_KNOB_COUNT, name, num.toInt(), oldV, newV) || knobSet(lightKnobs, LIGHT_KNOB_COUNT, name, num.toInt(), oldV, newV)) {
    Serial.print(name); Serial.print(": "); Serial.print(oldV); Serial.print(" -> "); Serial.println(newV);
  } else {
    Serial.println(F("? unknown name. Type 'show'."));
  }
}

// ---- 8.6  LINE: entering the mode, leaving it, stopping it, one thinking step ------------
bool lf_busy() { return lf_state == LF_RUNNING || lf_calUntil != 0; }     // true while the car runs (or the analog calibration is in progress)

void lf_stopNow(const char* why) {       // used by the MODE button, the guard dog and the phone: stop at once, back to IDLE
  if (lf_state == LF_RUNNING) lf_lastRunMs = millis() - lf_runStart;
  lf_calUntil = 0;
  lf_remoteRun = false; lf_armed = false;
  lf_lastResult = why;
  lf_goIdle();
  Serial.print(F("[STOP] ")); Serial.println(why);
}
void lf_enter(uint32_t now) {            // the car just switched TO the LINE mode
  (void)now;
  lf_calUntil = 0; lf_goIdle();
  lf_armed = false; lf_remoteRun = false; lf_buttonLatch = false;          // a switch that is already ON does NOT start the car: flip it OFF, then ON
  lf_lastResult = "-"; lf_action = "-"; lf_lastRunMs = 0; lf_loopGapMax = 0;
  servoAngle = LF_SERVO_ANGLE; servoWriteAngle(LF_SERVO_ANGLE, false);      // the sonar servo is only held straight ahead
  Serial.println(F("[LINE] Put the car on the black line, then switch ON = go, OFF = stop. The sonar is OFF in this mode."));
  if (LF_ANALOG_IR == 1) Serial.println(lf_cal.ok ? F("[ANALOG] mode ON, calibration loaded. 'raw' shows the numbers.") : F("[ANALOG] mode ON but NOT calibrated: type  cal  with the car over the line."));
}
void lf_leave() { lf_calUntil = 0; lf_goIdle(); }

void lf_tick(uint32_t now) {             // one thinking step (every LOOP_MS)
  if (lf_state == LF_RUNNING && loopGap > lf_loopGapMax) lf_loopGapMax = loopGap;   // how late were we?
  lf_updatePattern();
  const bool run = lf_wantRun();
  if (!run) {                            // switch OFF
    lf_armed = true;
    if (lf_state != LF_IDLE) lf_goIdle();
  } else if (lf_state == LF_IDLE && lf_armed && lf_calUntil == 0) {   // switch just turned ON
    lf_startRun(now);
  }
  if (lf_state == LF_RUNNING) { lf_followLine(now); lf_motorsUpdate(); }
  lf_printStatus(now);
}
float lf_speedNow() { return (fabsf(lf_nowLeft) + fabsf(lf_nowRight)) / 2.0f; }


#if WIFI_PANEL
// ---- 8.7  LINE: what the phone page can ask ---------------------------------------------------
String lf_apiS() {                                 // /s : the live numbers
  const int p = lf_stablePattern;
  String j = "{\"ir\":\"";
  j += (char)('0' + ((p >> 2) & 1)); j += (char)('0' + ((p >> 1) & 1)); j += (char)('0' + (p & 1));
  j += "\",\"state\":\""; j += lf_stateName();
  j += "\",\"act\":\""; j += lf_action;
  j += "\",\"res\":\""; j += lf_lastResult;
  j += "\",\"l\":"; j += (int)lf_nowLeft;
  j += ",\"r\":"; j += (int)lf_nowRight;
  j += ",\"gap\":"; j += (unsigned long)lf_loopGapMax;
  j += ",\"cal\":\""; j += lf_calMsg; j += "\"";
  if (lf_analogOn()) { j += ",\"a\":["; j += (int)(lf_irDark[0] * 100); j += ","; j += (int)(lf_irDark[1] * 100); j += ","; j += (int)(lf_irDark[2] * 100); j += "],\"e\":"; j += (int)(lf_lineEeff * 100); }
  j += ",\"t\":"; j += (unsigned long)((lf_state == LF_RUNNING) ? (millis() - lf_runStart) : lf_lastRunMs);
  j += "}";
  return j;
}
String lf_apiK() {                                 // /k : the settings list (the SAME table as the Serial Monitor)
  String j = "[";
  knobsAppend(j, lf_knobs, LF_KNOB_COUNT);
  knobsAppend(j, lightKnobs, LIGHT_KNOB_COUNT);
  j += "]";
  return j;
}
String lf_apiSet(const Req& q) {                   // /set?n=name&v=number
  String v = q.v; v.trim();
  int oldV = 0, newV = 0;
  if (!isNumber(v) || !(knobSet(lf_knobs, LF_KNOB_COUNT, q.n, v.toInt(), oldV, newV) || knobSet(lightKnobs, LIGHT_KNOB_COUNT, q.n, v.toInt(), oldV, newV))) return "{\"ok\":0}";
  Serial.print(F("[PHONE] ")); Serial.print(q.n); Serial.print(F(": ")); Serial.print(oldV); Serial.print(F(" -> ")); Serial.println(newV);
  return String("{\"ok\":1,\"v\":") + newV + "}";
}
String lf_apiCmd(const Req& q) {                   // /cmd?c=start | stop | cal
  const String& c = q.c;
  if (c == "start" && WIFI_CAN_START) {
    if (lf_state != LF_RUNNING) { lf_goIdle(); lf_remoteRun = true; lf_armed = true; }   // lf_tick() starts it on the next step
    return "{\"ok\":1}";
  }
  if (c == "cal") {
    if (lf_state != LF_RUNNING) lf_startCal();
    return lf_state != LF_RUNNING ? "{\"ok\":1}" : "{\"ok\":0}";
  }
  if (c == "stop") {
    lf_remoteRun = false; lf_armed = false;
    if (lf_state == LF_RUNNING) { lf_lastResult = "stopped from the phone"; lf_lastRunMs = millis() - lf_runStart; }
    lf_goIdle();
    Serial.println(F("[PHONE] stop"));
    return "{\"ok\":1}";
  }
  return "{\"ok\":0}";
}

// ---- 8.8  LINE: the page ---------------------------------------------------------------
const char PAGE_LINE[] PROGMEM = R"HTML(<!doctype html><html lang=ar dir=rtl><head><meta charset=utf-8>
<meta name=viewport content="width=device-width,initial-scale=1"><title>MOTIF SCOUT - LINE</title>
<style>
body{margin:0;font-family:system-ui,sans-serif;background:#10141c;color:#e8edf5;padding:12px;max-width:520px;margin:auto}
h1{font-size:20px;margin:4px 0 10px;letter-spacing:1px}
.card{background:#1a212d;border-radius:14px;padding:12px;margin-bottom:10px}
.ir{display:flex;justify-content:center;gap:18px;direction:ltr}
.ir i{width:46px;height:46px;border-radius:50%;background:#e8edf5;border:3px solid #39465c;display:block}
.ir i.b{background:#05070a}
#st{font-size:26px;font-weight:700;text-align:center;margin:8px 0 2px}
#sub{text-align:center;color:#9fb0c8;font-size:14px;min-height:20px}
.row{display:flex;gap:10px;margin-top:10px}
button{flex:1;font-size:20px;padding:14px;border:0;border-radius:12px;color:#fff;font-weight:700}
#go{background:#1f9d55}#no{background:#d64545}
.k{margin:10px 0}.k b{display:flex;justify-content:space-between;font-size:14px}
.k input{width:100%;direction:ltr}.k b span+span{direction:ltr}
small{color:#7d8ea8}
.tg{width:100%;flex:none;font-size:16px;padding:12px;margin:6px 0;border-radius:10px}
</style></head><body>
<!--MODEBAR-->
<h1>MOTIF SCOUT</h1>
<div class=card><div class=ir><i id=a></i><i id=b></i><i id=c></i></div>
<div id=st>...</div><div id=tm style="text-align:center;font-size:30px;font-weight:700;direction:ltr">0.0 s</div><div id=sub></div>
<div class=row><button id=go>ابدأ</button><button id=no>أوقف</button></div>
<div class=row><button id=cal style="background:#3b5bdb;font-size:15px;padding:10px">معايرة الحساسات (Analog)</button></div></div>
<div class=card id=lc style="display:none"><small>الإضاءة</small><div id=lt></div></div>
<div class=card><small>الإعدادات (نفس جدول الـSerial). حرّك وسيب إيدك وهتتغيّر فورًا:</small><div id=ks></div></div>
<script>
const $=i=>document.getElementById(i);
const AR={straight:'سرعة المستقيم',careful:'سرعة الحذر عند الكورنر',cruise_ms:'مهلة قبل التسريع (ms)',speed_up:'قوة التسريع',soft_out:'لفّة خفيفة - الخارجية',soft_in:'لفّة خفيفة - الداخلية',hard_out:'لفّة حادة - الخارجية',hard_in:'لفّة حادة - الداخلية',boost_ms:'بعد كام ms نزوّد القوة',boost_out:'تقوية - الخارجية',boost_in:'تقوية - الداخلية',finish:'التوقف عند خط النهاية (1/0)',bar_ms:'مهلة نسيان الشريط (ms)',lost_ms:'مهلة فقد الخط (ms)',ramp:'نعومة التغيير',min_move:'أقل قوة تحرّك',trim_left:'تعديل اليسار %',trim_right:'تعديل اليمين %',swap_sides:'عكس اليمين/الشمال (1/0)',headlights:'الكشافات الأمامية',rgb_mode:'إضاءة سفلية: 0 إيقاف · 1 سكاوت · 2 ألوان · 3 سرعة',rgb_bright:'سطوع الإضاءة السفلية',analog:'حساسات تناظرية (1/0)',d_gain:'توقّع الحركة (يخفف الهزة)',e_smooth:'تنعيم قراءة الخط (ms)'};
const LT=['headlights','rgb_mode','rgb_bright'];
const cmd=c=>fetch('/cmd?c='+c).catch(()=>{});
$('go').onclick=()=>cmd('start');$('no').onclick=()=>cmd('stop');$('cal').onclick=()=>cmd('cal');
const poll=async()=>{
  try{
    const j=await (await fetch('/s',{cache:'no-store'})).json();
    ['a','b','c'].forEach((id,n)=>{$(id).className=j.ir[n]=='1'?'b':'';if(j.a){const g=Math.round(232-227*j.a[n]/100);$(id).style.background='rgb('+g+','+g+','+(g+Math.round(13*(1-j.a[n]/100)))+')'}});
    $('st').textContent=j.state;
    $('st').style.color=j.state=='RUN'?'#4ade80':j.state=='LOST'?'#f87171':j.state=='FINISHED'?'#facc15':'#e8edf5';
    $('sub').textContent=j.act+'  |  L='+j.l+'  R='+j.r+'  |  '+j.res+'  |  gap='+j.gap+'ms'+(j.cal?'  |  '+j.cal:'');
    $('tm').textContent=(j.t/1000).toFixed(1)+' s';
  }catch(e){$('st').textContent='لا يوجد اتصال';$('st').style.color='#9fb0c8'}
  setTimeout(poll,250);
};
const build=async()=>{
  const ks=await (await fetch('/k')).json();
  ks.forEach(k=>{
    const d=document.createElement('div');d.className='k';
    const box=LT.includes(k.n)?$('lt'):$('ks');if(box===$('lt'))$('lc').style.display='block';
    if(k.hi-k.lo===1){
      const t=document.createElement('button');t.className='tg';
      const draw=()=>{t.textContent=(AR[k.n]||k.n)+': '+(k.v?'ON':'OFF');t.style.background=k.v?'#1f9d55':'#39465c'};
      t.onclick=async()=>{try{const j=await (await fetch('/set?n='+k.n+'&v='+(k.v?0:1))).json();if(j.ok){k.v=j.v;draw()}}catch(e){}};
      draw();box.append(t);return;
    }
    const b=document.createElement('b');const n=document.createElement('span');n.textContent=(AR[k.n]||k.n)+'  ('+k.n+')';
    const v=document.createElement('span');v.textContent=k.v;b.append(n,v);
    const r=document.createElement('input');r.type='range';r.min=k.lo;r.max=k.hi;r.value=k.v;
    r.oninput=()=>v.textContent=r.value;
    r.onchange=async()=>{try{const j=await (await fetch('/set?n='+k.n+'&v='+r.value)).json();if(j.ok){r.value=j.v;v.textContent=j.v}}catch(e){}};
    d.append(b,r);box.append(d);
  });
};
build();poll();
</script></body></html>)HTML";

#endif


// ============================================================================
//  SECTION 9 - THE MANUAL MODE  (everything here starts with mn_ / MN_ and uses ONLY the MN_ settings)
//  You drive from the phone (joystick) with Collision Assist. Safety: lease, guard dog, "needZero" after every start.
// ============================================================================

// ---- 9.1  MANUAL: variables and messages for the phone ------------------------
ManualState mn_state = MN_REQUIRE_ARM ? MN_OFF : MN_READY;

// What the phone last asked for (the "lease"): x = steer, y = forward, both -100..100
int  mn_cmdX = 0, mn_cmdY = 0;
uint32_t mn_cmdAt = 0;                 // when it arrived
uint32_t mn_lastLinkAt = 0;            // when ANY request from the phone last arrived
bool mn_linkSeen = false;              // has a phone ever talked to us?
bool mn_linkDown = false;              // (REQUIRE_ARM 0) the phone was silent for LINK_LOST_MS: the next stick must start from the middle
bool mn_cmdSeen = false;               // has any drive command arrived since power-up?
bool mn_needZero = !MN_REQUIRE_ARM;       // after switching ON (or power-up when REQUIRE_ARM is 0), wait until the stick is in the middle once

// Things the phone can switch (they start in a SAFE state at every power-up)
bool mn_assistOn = true;               // Collision Assist
bool mn_fastOn   = false;              // FAST
bool mn_sweepOn  = false;              // radar sweep of the sonar
int  mn_lookDeg  = 0;                  // where the sonar looks: 0 = ahead, + = right, - = left

float mn_loopGapMax = 0;               // the slowest pass of loop() (ms): a health number
bool mn_settingsDirty = false; uint32_t mn_dirtySince = 0;

// ---- messages from the car to the phone (a small ring of the last 16) ---------
const int MN_EV_MAX = 16;
CarEvent mn_events[MN_EV_MAX];
unsigned long mn_evNext = 1;

// ============================================================================
//  SECTION 4 - THE CODE.  You do not need to change anything below this line.
// ============================================================================

void mn_addEvent(const char* code, int arg) {
  CarEvent& e = mn_events[mn_evNext % MN_EV_MAX];
  e.id = mn_evNext; e.code = code; e.arg = arg;
  mn_evNext++;
  Serial.print(F("[MSG] ")); Serial.print(code); Serial.print(F(" ")); Serial.println(arg);
}

void mn_addEvent(const char* code) { mn_addEvent(code, 0); }   // (two functions instead of a default argument: the Arduino IDE would copy the default twice)

// ---- 9.2  MANUAL motors -------------------------------------------------------
// Two layers drive the motors:
//   * the STICK layer works in "stick units" -1..+1 and moves toward its target smoothly (ramp);
//   * the TIMED layer (turns, motor test) sets percents directly, with no ramp.
float mn_curL = 0, mn_curR = 0;             // where the stick layer is now (-1..+1)
float mn_tgtL = 0, mn_tgtR = 0;             // where it should go
bool  mn_rawOn = false;                  // true while the timed layer is in charge
int   mn_rawL = 0, mn_rawR = 0;             // percents of the timed layer
bool  mn_braking = false;                // true while the short-circuit brake is on
uint32_t mn_brakeUntil = 0;
bool  mn_wasMoving = false;
// Stick unit (0..1) -> motor percent. Anything that moves starts at MIN_MOVE, so a tiny push
// on the stick already moves the car and no value in between ever buzzes the motors.
int mn_unitToPercent(float u) {
  const float a = fabsf(u);
  if (a < 0.03f) return 0;
  const int top = mn_fastOn ? MN_FAST_MAX : MN_SPEED_MAX;
  const float p = MIN_MOVE + (top - MIN_MOVE) * (a > 1.0f ? 1.0f : a);
  return (u < 0 ? -1 : 1) * (int)(p + 0.5f);
}
int mn_fixSpeed(int v, int trim) {       // trim + "motors don't move under MIN_MOVE"
  float f = v * trim / 100.0f;
  if (f > 0 && f < MIN_MOVE) f = MIN_MOVE;
  if (f < 0 && f > -MIN_MOVE) f = -MIN_MOVE;
  if (f > 100) f = 100;
  if (f < -100) f = -100;
  return (int)(f + (f >= 0 ? 0.5f : -0.5f));
}
void mn_applyMotors() {
  if (guardCut) return;               // the guard dog cut the power: stay off until loop() has dealt with it
  if (mn_braking) { brakeBoth(); return; }
  int l = mn_rawOn ? mn_rawL : mn_unitToPercent(mn_curL);
  int r = mn_rawOn ? mn_rawR : mn_unitToPercent(mn_curR);
  if (l != 0) l = mn_fixSpeed(l, MN_TRIM_LEFT);
  if (r != 0) r = mn_fixSpeed(r, MN_TRIM_RIGHT);
  driveLR(l, r, MN_SWAP_SIDES != 0);     // SWAP_SIDES = 1: the "left" motors are really on the right pins (and the other way round)
}
// Stop NOW and brake for brakeMs. Used by every "stop" event.
void mn_hardStop(uint32_t now, int brakeMs) {
  mn_curL = mn_curR = mn_tgtL = mn_tgtR = 0; mn_rawOn = false; mn_wasMoving = false;
  mn_braking = true; mn_brakeUntil = now + (uint32_t)brakeMs;
  mn_applyMotors();
}
void mn_driveTimed(int l, int r) { mn_rawOn = true; mn_rawL = l; mn_rawR = r; mn_braking = false; mn_applyMotors(); }   // set both sides at once, no ramp

float mn_slew(float cur, float target, float upStep, float downStep) {   // move toward target by one small step
  const bool growing = (cur * target >= 0) && (fabsf(target) > fabsf(cur));
  const float step = growing ? upStep : downStep;
  if (target > cur + step) return cur + step;
  if (target < cur - step) return cur - step;
  return target;
}
void mn_motorsUpdate(uint32_t now) {     // every LOOP_MS: stick layer moves toward its target
  if (mn_rawOn) { mn_applyMotors(); return; }
  const bool wantStop = (mn_tgtL == 0 && mn_tgtR == 0);
  if (mn_braking && (!wantStop || (int32_t)(now - mn_brakeUntil) >= 0)) mn_braking = false;   // a new command ends the brake
  const float dt = LOOP_MS / 1000.0f;
  const float up = (mn_fastOn ? MN_FAST_RAMP : MN_RAMP_UP) / 100.0f * dt, down = (wantStop ? MN_RAMP_STOP : MN_RAMP_DOWN) / 100.0f * dt;   // stick released = stop quickly
  mn_curL = mn_slew(mn_curL, mn_tgtL, up, down);
  mn_curR = mn_slew(mn_curR, mn_tgtR, up, down);
  const bool moving = (mn_unitToPercent(mn_curL) != 0 || mn_unitToPercent(mn_curR) != 0);
  if (mn_wasMoving && !moving && wantStop) { mn_braking = true; mn_brakeUntil = now + 120; }   // stick released: a short brake, then free
  mn_wasMoving = moving;
  mn_applyMotors();
}

// ---- 9.3  MANUAL servo + sonar (the ping itself is shared, SECTION 7) ----------------
// ---- 4.2  Servo + sonar -------------------------------------------------------
void mn_servoGo(int angle, uint32_t now) {
  angle = (int)clampf((float)angle, 5.0f, 175.0f);
  const int travel = abs(angle - servoAngle);
  servoWriteAngle(angle, MN_SERVO_FLIP != 0);
  servoReadyAt = now + (uint32_t)(travel * MN_SERVO_MS_PER_DEG) + MN_SERVO_EXTRA_MS + (uint32_t)(travel > 0 ? MN_SERVO_LOOK_WAIT_MS : 0);
  servoAngle = angle;
}
// What the sonar knows. "sonar*" = the last reading in ANY direction (the page draws it);
// "fwd*" = the last reading while the sonar looked straight ahead (Collision Assist uses it).
float    mn_sonarCm = -1;                // -1 = NO ECHO
int      mn_sonarAng = 90;
uint32_t mn_sonarAt = 0, mn_lastPingAt = 0;
unsigned long mn_sonarSeq = 0;           // counts readings, so the page can tell a new one from an old one
float    mn_fwdCm = -1, mn_fwdPrev = -1;    // the last two good readings ahead
uint32_t mn_fwdAt = 0, mn_fwdPrevAt = 0;
int      mn_noEchoRun = 0;               // NO ECHO readings in a row, looking ahead
bool mn_pingedHere = false;              // did we already take a reading at this servo angle?

bool mn_lookingAhead() { return abs(servoAngle - 90) <= 12; }

void mn_sonarTask(uint32_t now) {
  if (!servoReady(now) || now - mn_lastPingAt < (uint32_t)MN_SONAR_MS) return;
  mn_lastPingAt = now;
  float cm = 0;
  const bool ok = ping(cm);
  mn_sonarCm = ok ? cm : -1; mn_sonarAng = servoAngle; mn_sonarAt = now; mn_sonarSeq++; mn_pingedHere = true;
  if (mn_lookingAhead()) {
    if (ok) {
      mn_fwdPrev = mn_fwdCm; mn_fwdPrevAt = mn_fwdAt;
      mn_fwdCm = cm; mn_fwdAt = now; mn_noEchoRun = 0;
    } else if (++mn_noEchoRun >= 3) { mn_fwdCm = -1; mn_fwdPrev = -1; }          // three silent pings in a row: we are blind
  }
}

// Sweep ("radar") mode: the servo steps left and right by itself, one reading per step.
int mn_sweepAng = 90, mn_sweepDir = 1;
int mn_nextSweepAngle() {
  const int lo = 90 - MN_SWEEP_RANGE, hi = 90 + MN_SWEEP_RANGE, step = MN_SWEEP_STEP;
  mn_sweepAng += mn_sweepDir * step;
  if (mn_sweepAng >= hi) { mn_sweepAng = hi; mn_sweepDir = -1; }
  if (mn_sweepAng <= lo) { mn_sweepAng = lo; mn_sweepDir = 1; }
  return mn_sweepAng;
}

// ---- 9.4  MANUAL arm / disarm -------------------------------------------------
void mn_armCar(uint32_t now, const char* why);
void mn_disarmCar(uint32_t now, const char* why);
void mn_endTimed(uint32_t now, int brakeMs);
void mn_updateSwitch(uint32_t now) {      // the GO switch is read once for all modes (SECTION 7); here we only react to a change
  if (!goChangedEvent) return;
  if (!MN_REQUIRE_ARM) {                  // always-ready mode: the switch never starts the car, but switching it OFF is a STOP
    if (GO_IS_SWITCH && !goStable) mn_disarmCar(now, "switch_off");
    return;
  }
  if (GO_IS_SWITCH) { if (goStable) mn_armCar(now, "armed_switch"); else mn_disarmCar(now, "switch_off"); }
  else if (goStable) { if (mn_state == MN_OFF) mn_armCar(now, "armed_switch"); else mn_disarmCar(now, "switch_off"); }   // push button: toggles
}

void mn_setDriveCmd(int x, int y, uint32_t now);

// ---- 4.4  Arm / disarm --------------------------------------------------------
void mn_armCar(uint32_t now, const char* why) {
  (void)now;
  if (mn_state != MN_OFF) return;
  mn_state = MN_READY; mn_needZero = true;     // a stick that is ALREADY pushed is ignored until it has been in the middle once
  mn_addEvent(why);
}
void mn_disarmCar(uint32_t now, const char* why) {
  if (mn_state == MN_OFF && MN_REQUIRE_ARM) return;
  if (mn_state == MN_TURN || mn_state == MN_TEST) { mn_endTimed(now, 250); }
  mn_hardStop(now, 300);                 // brake, then the motors are released by motorsUpdate
  mn_cmdX = mn_cmdY = 0;
  if (MN_REQUIRE_ARM) mn_state = MN_OFF;
  else { mn_state = MN_READY; mn_needZero = true; mn_cmdAt = 0; }   // always-ready mode: this is the "STOP NOW" button; drive again by returning the stick to the middle first
  mn_addEvent(why);
}

// The phone's drive command (also used by the Serial command "drive x y").
void mn_setDriveCmd(int x, int y, uint32_t now) {
  mn_cmdX = (int)clampf((float)x, -100, 100); mn_cmdY = (int)clampf((float)y, -100, 100); mn_cmdAt = now;
  mn_cmdSeen = true;
}


// ---- 9.5  MANUAL: from stick to wheels, Collision Assist, the brain -------------
// ---- 4.5  From stick to wheels -------------------------------------------------
// The stick gives x (right = +) and y (forward = +), both -100..100, inside a circle.
// 1) dead zone (a small circle in the middle does nothing), 2) expo (gentler near the middle).
void mn_stickShape(int x, int y, float& sv, float& ss) {
  float fx = x / 100.0f, fy = y / 100.0f;
  float r = sqrtf(fx * fx + fy * fy);
  if (r > 1.0f) { fx /= r; fy /= r; r = 1.0f; }
  const float dz = MN_DEADZONE / 100.0f;
  if (r < dz || r == 0) { sv = ss = 0; return; }
  const float k = ((r - dz) / (1.0f - dz)) / r;          // shrink toward the centre, keep the direction
  fx *= k; fy *= k;
  sv = (fy < 0 ? -1.0f : 1.0f) * powf(fabsf(fy), MN_STICK_EXPO);
  ss = (fx < 0 ? -1.0f : 1.0f) * powf(fabsf(fx), MN_STICK_EXPO);
}
// Left and right stick units from forward amount v and steer amount s.
// While standing still the car spins with PIVOT_GAIN; at full speed it turns with TURN_GAIN (smooth in between).
void mn_mixWheels(float v, float s, float& l, float& r) {
  const float a = fabsf(v) > 1.0f ? 1.0f : fabsf(v);
  const float w = s * ((MN_PIVOT_GAIN / 100.0f) * (1.0f - a) + (MN_TURN_GAIN / 100.0f) * a);   // w > 0 turns right
  l = v + w; r = v - w;
  const float m = fmaxf(fabsf(l), fabsf(r));
  if (m > 1.0f) { l /= m; r /= m; }                      // keep the turn, give up some speed
}

// ---- 4.6  Collision Assist -----------------------------------------------------
// Returns the largest forward amount (0..1) we allow right now. 1 = no limit.
// Assist only looks FORWARD: there is no sensor at the back, so reversing and spinning are never limited.
bool  mn_assistBlind = false;            // true when the sonar cannot see ahead right now
float mn_assistK = 1.0f;                 // 1 = free, 0 = blocked (also sent to the phone)
float mn_assistFwdCm() {                 // the distance ahead we trust (the nearer of the last two readings), or -1
  if (mn_fwdCm < 0) return -1;
  if (mn_fwdPrev > 0 && mn_fwdAt - mn_fwdPrevAt < 300 && mn_fwdPrev < mn_fwdCm) return mn_fwdPrev;
  return mn_fwdCm;
}
float mn_assistLimit(uint32_t now) {
  mn_assistBlind = false; mn_assistK = 1.0f;
  if (!mn_assistOn) return 1.0f;
  const int extra = mn_fastOn ? MN_FAST_EXTRA_CM : 0;
  const float stopCm = (float)(MN_ASSIST_STOP_CM + extra), slowCm = (float)(MN_ASSIST_SLOW_CM + extra);
  const float d = mn_assistFwdCm();
  const bool fresh = mn_lookingAhead() && servoReady(now) && d > 0 && (now - mn_fwdAt) <= 350;
  if (!fresh) {                       // we cannot see ahead (servo turned away, or NO ECHO): crawl
    mn_assistBlind = true;
    const int top = mn_fastOn ? MN_FAST_MAX : MN_SPEED_MAX;
    const float u = (top > MIN_MOVE) ? (float)(MN_BLIND_SPEED - MIN_MOVE) / (float)(top - MIN_MOVE) : 1.0f;
    mn_assistK = clampf(u, 0.05f, 1.0f);
    return mn_assistK;
  }
  mn_assistK = clampf((d - stopCm) / (slowCm - stopCm), 0.0f, 1.0f);
  return mn_assistK;
}

// ---- 4.7  The brain: one step every LOOP_MS ------------------------------------------
uint32_t mn_turnEnd = 0;                 // when the timed turn ends
int      mn_turnDegNow = 0;
bool     mn_calWait = false;             // a 90-degree test was done: waiting for the real angle
bool     mn_turnIsTest = false;          // the turn now running is the 90-degree test
int      mn_turnLegsLeft = 0;            // a 180 is done as TWO calibrated 90s (more accurate than one long turn)
bool     mn_turnPause = false;           // the short pause between the two legs
uint32_t mn_turnPauseUntil = 0, mn_turnLegMs = 0;
bool     mn_fwdIntent = false;           // the stick is pushed forward (the servo then looks ahead for Assist)
int      mn_lastCalDeg = 90;
int      mn_testStep = 0; uint32_t mn_testStepEnd = 0;
uint32_t mn_lastAssistMsg = 0, mn_assistMsgWait = 0;   // so the phone is not flooded with the same message
uint32_t mn_redUntil = 0;                // red LED stays on until this time (assist / failsafe)

const TestStep MN_TEST_STEPS[] = {       // motor test: each side alone, then a spin each way
  { 1, 0, 1000}, {0, 0, 600},
  { 0, 1, 1000}, {0, 0, 600},
  {-1, 1, 1000}, {0, 0, 600},
  { 1,-1, 1000}, {0, 0, 400}
};
const int MN_TEST_N = sizeof(MN_TEST_STEPS) / sizeof(MN_TEST_STEPS[0]);

// Start a timed turn. deg > 0 = right (clockwise seen from above), deg < 0 = left.
bool mn_startTurn(int deg, bool isTest, uint32_t now) {
  if (mn_state != MN_READY && mn_state != MN_DRIVE) return false;
  if (deg == 0) return false;
  const int a = abs(deg);
  const int leg = (a > 90) ? 90 : a;                     // a 180 = two legs of 90
  mn_turnLegsLeft = (a > 90) ? 1 : 0; mn_turnPause = false;
  mn_turnLegMs = (uint32_t)(leg * 1000.0f / (float)MN_TURN_DPS + 0.5f);
  mn_turnDegNow = deg; mn_turnEnd = now + mn_turnLegMs; mn_turnIsTest = isTest;
  mn_curL = mn_curR = mn_tgtL = mn_tgtR = 0; mn_wasMoving = false;
  mn_driveTimed(deg > 0 ? MN_TURN_SPEED : -MN_TURN_SPEED, deg > 0 ? -MN_TURN_SPEED : MN_TURN_SPEED);
  mn_state = MN_TURN;
  if (isTest) { mn_calWait = true; mn_lastCalDeg = a; mn_addEvent("turntest", deg); }
  else mn_addEvent("turn", deg);
  return true;
}
bool mn_startMotorTest(uint32_t now) {
  if (mn_state != MN_READY && mn_state != MN_DRIVE) return false;
  mn_curL = mn_curR = mn_tgtL = mn_tgtR = 0; mn_wasMoving = false;
  mn_testStep = 0; mn_testStepEnd = now + (uint32_t)MN_TEST_STEPS[0].ms;
  mn_driveTimed(MN_TEST_STEPS[0].l * MN_TURN_SPEED, MN_TEST_STEPS[0].r * MN_TURN_SPEED);
  mn_state = MN_TEST; mn_addEvent("mt", 1);
  return true;
}
// "The 90-degree test really turned <realDeg> degrees"  ->  new TURN_DPS.
bool mn_setTurnCal(int realDeg, int& oldV, int& newV) {
  if (!mn_calWait || realDeg < 10 || realDeg > 400) return false;
  oldV = MN_TURN_DPS;
  const float v = MN_TURN_DPS * (float)realDeg / (float)mn_lastCalDeg;
  MN_TURN_DPS = (int)clampf(v + 0.5f, 30.0f, 400.0f);
  newV = MN_TURN_DPS; mn_calWait = false; mn_settingsDirty = true; mn_dirtySince = millis();
  mn_addEvent("cal", newV);
  return true;
}
void mn_endTimed(uint32_t now, int brakeMs) {   // a turn or a test is over
  mn_rawOn = false; mn_curL = mn_curR = mn_tgtL = mn_tgtR = 0; mn_wasMoving = false;
  mn_braking = true; mn_brakeUntil = now + (uint32_t)brakeMs;
  mn_state = MN_READY; mn_applyMotors();
}

void mn_controlStep(uint32_t now) {
  // ---- failsafe 1: the phone's drive command is too old -> treat it as "stick released"
  const bool fresh = (now - mn_cmdAt) <= (uint32_t)MN_LEASE_MS;
  if (!fresh && (mn_cmdX != 0 || mn_cmdY != 0)) {
    mn_cmdX = mn_cmdY = 0;
    if (mn_state != MN_OFF) {
      mn_hardStop(now, 250); if (mn_state == MN_DRIVE) mn_state = MN_READY;
      mn_addEvent("failsafe"); mn_redUntil = now + 1500;
    }
  }
  // ---- failsafe 2: a timed turn / test must not go on if the phone disappeared
  if ((mn_state == MN_TURN || mn_state == MN_TEST) && mn_linkSeen && now - mn_lastLinkAt > (uint32_t)(MN_LEASE_MS * 2)) {
    mn_endTimed(now, 250); mn_addEvent("failsafe"); mn_redUntil = now + 1500;
  }
  // ---- failsafe 3: no phone at all for a while -> control switches OFF (you must press START again)
  if (MN_REQUIRE_ARM) {
    if (mn_state != MN_OFF && mn_linkSeen && now - mn_lastLinkAt > (uint32_t)LINK_LOST_MS) mn_disarmCar(now, "linklost");
  } else {                                                // always-ready: nothing switches OFF, but the next stick must start from the middle
    if (mn_linkSeen && now - mn_lastLinkAt > (uint32_t)LINK_LOST_MS) { if (!mn_linkDown) { mn_linkDown = true; mn_needZero = true; mn_addEvent("linklost"); } }
    else if (mn_linkSeen) mn_linkDown = false;
  }

  float sv, ss;
  mn_stickShape(mn_cmdX, mn_cmdY, sv, ss);
  const bool stickBusy = (sv != 0 || ss != 0);
  mn_fwdIntent = false;

  if (mn_state == MN_OFF) { mn_assistLimit(now); return; }          // the page still shows what the sonar sees
  if (mn_state == MN_TURN) {
    if (fabsf(sv) > 0.5f || fabsf(ss) > 0.5f) { mn_endTimed(now, 150); mn_addEvent("turn_cancel"); }   // grabbing the stick cancels a turn
    else if (mn_turnPause) {                                                     // between the two legs of a 180: brake, then go on
      if ((int32_t)(now - mn_turnPauseUntil) >= 0) {
        mn_turnPause = false; mn_turnEnd = now + mn_turnLegMs;
        mn_driveTimed(mn_turnDegNow > 0 ? MN_TURN_SPEED : -MN_TURN_SPEED, mn_turnDegNow > 0 ? -MN_TURN_SPEED : MN_TURN_SPEED);
      }
    }
    else if ((int32_t)(now - mn_turnEnd) >= 0) {
      if (mn_turnLegsLeft > 0) {
        mn_turnLegsLeft--; mn_turnPause = true; mn_turnPauseUntil = now + 200;
        mn_rawOn = false; mn_curL = mn_curR = mn_tgtL = mn_tgtR = 0; mn_braking = true; mn_brakeUntil = mn_turnPauseUntil; mn_applyMotors();
      } else {
        mn_endTimed(now, 200);
        mn_addEvent(mn_turnIsTest ? "turntest_done" : "turn_done", mn_turnDegNow);
      }
    }
    return;
  }
  if (mn_state == MN_TEST) {
    if (fabsf(sv) > 0.5f || fabsf(ss) > 0.5f) { mn_endTimed(now, 150); mn_addEvent("mt_cancel"); return; }
    if ((int32_t)(now - mn_testStepEnd) >= 0) {
      mn_testStep++;
      if (mn_testStep >= MN_TEST_N) { mn_endTimed(now, 150); mn_addEvent("mt_done"); return; }
      const TestStep& t = MN_TEST_STEPS[mn_testStep];
      mn_testStepEnd = now + (uint32_t)t.ms;
      mn_driveTimed(t.l * MN_TURN_SPEED, t.r * MN_TURN_SPEED);
      if (t.l != 0 || t.r != 0) mn_addEvent("mt", mn_testStep / 2 + 1);
    }
    return;
  }

  // ---- READY / DRIVE
  if (mn_needZero) {                                  // right after switching ON, ignore a stick that is already pushed
    if (!stickBusy && fresh && mn_cmdSeen) mn_needZero = false;   // only a FRESH command that says "middle" counts (not the empty command at power-up)
    sv = ss = 0;
  }
  // Collision Assist limits only the FORWARD part.
  mn_fwdIntent = (sv > 0);
  if (sv > 0) {
    const float k = mn_assistLimit(now);
    if (k < sv) sv = k;
    const bool blocked = mn_assistOn && !mn_assistBlind && mn_assistK <= 0.0f;
    if (blocked || mn_assistBlind) mn_redUntil = now + 300;
    if (now - mn_lastAssistMsg > mn_assistMsgWait) {
      if (blocked)                { mn_lastAssistMsg = now; mn_assistMsgWait = 1500; mn_addEvent("assist_stop", (int)mn_assistFwdCm()); }
      else if (mn_assistBlind)       { mn_lastAssistMsg = now; mn_assistMsgWait = 4000; mn_addEvent("assist_blind"); }
      else if (mn_assistK < 0.999f)  { mn_lastAssistMsg = now; mn_assistMsgWait = 2500; mn_addEvent("assist_slow", (int)mn_assistFwdCm()); }
    }
    if (blocked && (mn_curL + mn_curR) > 0.1f) mn_hardStop(now, 200);   // rolling toward the obstacle: brake hard
  } else mn_assistLimit(now);                         // keep assistK / assistBlind fresh for the phone
  float l, r;
  mn_mixWheels(sv, ss, l, r);
  mn_tgtL = l; mn_tgtR = r;
  mn_state = (mn_tgtL != 0 || mn_tgtR != 0) ? MN_DRIVE : MN_READY;
}


// ---- 4.8  The servo: who decides where it looks? ------------------------------------
void mn_servoTask(uint32_t now) {
  int target = 90 - mn_lookDeg;                       // where the phone asked the sonar to look
  if (mn_assistOn && mn_fwdIntent) target = 90;          // pushing forward with Assist: the sonar must look AHEAD
  else if (mn_sweepOn) {                              // radar: stay until one reading is taken here, then step on
    target = servoAngle;
    if (servoReady(now) && mn_pingedHere) target = mn_nextSweepAngle();
  }
  if (target != servoAngle) { mn_servoGo(target, now); mn_pingedHere = false; }
}


// ---- 9.6  MANUAL settings table (saved in flash) ------------------------------
// ---- 4.10  Settings (saved in the car's flash memory) ------------------------------
Knob mn_knobs[] = {
  {"speed",        &MN_SPEED_MAX,      35, 100, 75},   {"fast_speed",   &MN_FAST_MAX,       60, 100, 100},
  {"ramp_up",      &MN_RAMP_UP,        80, 1000, 200}, {"ramp_down",    &MN_RAMP_DOWN,      200, 2000, 600}, {"ramp_stop",    &MN_RAMP_STOP,      400, 4000, 1500}, {"fast_ramp",    &MN_FAST_RAMP,      150, 1500, 450},
  {"turn_gain",    &MN_TURN_GAIN,      20, 100, 55},   {"pivot_gain",   &MN_PIVOT_GAIN,     30, 100, 70},    {"deadzone",     &MN_DEADZONE,       3, 30, 10},
  {"assist_slow",  &MN_ASSIST_SLOW_CM, 30, 150, 60},   {"assist_stop",  &MN_ASSIST_STOP_CM, 10, 80, 30},     {"blind_speed",  &MN_BLIND_SPEED,    32, 100, 40},
  {"turn_speed",   &MN_TURN_SPEED,     45, 90, 65},    {"turn_dps",     &MN_TURN_DPS,       30, 400, 90},
  {"trim_left",    &MN_TRIM_LEFT,      70, 100, 100},  {"trim_right",   &MN_TRIM_RIGHT,     70, 100, 100},
  {"swap_sides",   &MN_SWAP_SIDES,     0, 1, 1},       {"servo_flip",   &MN_SERVO_FLIP,     0, 1, 0},
  {"lease_ms",     &MN_LEASE_MS,       250, 1000, 400},{"sweep_range",  &MN_SWEEP_RANGE,    20, 80, 60},     {"sweep_step",   &MN_SWEEP_STEP,     5, 30, 10},
};
const int MN_KNOB_COUNT = sizeof(mn_knobs) / sizeof(mn_knobs[0]);
const unsigned MN_SETTINGS_VERSION = 1;    // change this number if you ever change the list above: old saved values are then ignored

Preferences mn_prefs;      // stored under the name "u_man" (a new name on purpose: old MANUAL settings from the separate sketch are not reused)
void mn_saveSettings() {
  mn_prefs.begin("u_man", false);
  mn_prefs.putUInt("ver", MN_SETTINGS_VERSION);
  for (int i = 0; i < MN_KNOB_COUNT; i++) mn_prefs.putInt(mn_knobs[i].name, *mn_knobs[i].value);
  mn_prefs.end();
  mn_settingsDirty = false;
  Serial.println(F("[SAVE] settings saved to flash"));
}
void mn_loadSettings() {
  mn_prefs.begin("u_man", false);
  if (mn_prefs.getUInt("ver", 0) == MN_SETTINGS_VERSION) {
    for (int i = 0; i < MN_KNOB_COUNT; i++) *mn_knobs[i].value = (int)clampf((float)mn_prefs.getInt(mn_knobs[i].name, *mn_knobs[i].value), (float)mn_knobs[i].lo, (float)mn_knobs[i].hi);
  }
  mn_prefs.end();
}
// Change one setting by its name. Used by BOTH the Serial Monitor and the phone page.
bool mn_setKnob(const String& name, int v, int& oldV, int& newV) {
  if (!knobSet(mn_knobs, MN_KNOB_COUNT, name, v, oldV, newV)) return false;
  if (newV != oldV) { mn_settingsDirty = true; mn_dirtySince = millis(); }
  return true;
}
void mn_setLook(int deg) {                   // + = right, - = left
  mn_lookDeg = (int)clampf((float)deg, -80.0f, 80.0f);
  mn_sweepOn = false;
}


// ---- 9.7  MANUAL Serial commands ----------------------------------------------
void mn_printSettings() { knobsPrint(mn_knobs, MN_KNOB_COUNT); }
void mn_help() {
  Serial.println(F("MANUAL commands:  name value  (example: speed 60)   show   save   defaults"));
  Serial.println(F("  arm / stop      -> switch the control ON / OFF (the same as the phone button)"));
  Serial.println(F("  drive x y       -> like the stick: x steer, y forward, -100..100 (example: drive 0 60). Repeat it: it expires after lease_ms"));
  Serial.println(F("  turn 90 / turn -90 / turn 180 -> timed turn (+ = right).   turntest -> 90 test, then  turncal <real degrees>"));
  Serial.println(F("  motortest       -> each side alone + a spin each way (shows if left/right are swapped)"));
  Serial.println(F("  look <deg>      -> sonar direction (+ right, - left).   assist 0/1   fast 0/1   sweep 0/1"));
  Serial.println(F("  Changes are saved automatically when the car is not driving."));
}
void mn_handleLine(String s) {           // s is already trimmed + lower case
  const uint32_t now = millis();
  if (s == "show") { mn_printSettings(); knobsPrint(lightKnobs, LIGHT_KNOB_COUNT); return; }
  if (s == "save") { mn_saveSettings(); return; }
  if (s == "defaults") { for (int i = 0; i < MN_KNOB_COUNT; i++) *mn_knobs[i].value = mn_knobs[i].def; mn_saveSettings(); return; }
  if (s == "arm") { mn_armCar(now, "armed_serial"); return; }
  if (s == "stop") { mn_disarmCar(now, "stopped_serial"); return; }
  if (s == "motortest") { if (!mn_startMotorTest(now)) Serial.println(F("? type  arm  first")); return; }
  if (s == "turntest") { if (!mn_startTurn(90, true, now)) Serial.println(F("? type  arm  first")); return; }
  const int sp = s.indexOf(' ');
  if (sp < 0) { Serial.println(F("? type: name value   or  help")); return; }
  const String name = s.substring(0, sp); String rest = s.substring(sp + 1); rest.trim();
  if (name == "drive") {                                   // "drive x y"
    const int sp2 = rest.indexOf(' ');
    String a = sp2 < 0 ? rest : rest.substring(0, sp2), b = sp2 < 0 ? String("0") : rest.substring(sp2 + 1);
    a.trim(); b.trim();
    if (!isNumber(a) || !isNumber(b)) { Serial.println(F("? example: drive 0 60")); return; }
    mn_setDriveCmd((int)a.toInt(), (int)b.toInt(), now);
    return;
  }
  if (!isNumber(rest)) { Serial.println(F("? the value must be a whole number, example: speed 60")); return; }
  const int num = (int)rest.toInt();
  int oldV = 0, newV = 0;
  if (name == "turn") { if (!mn_startTurn(num, false, now)) Serial.println(F("? type  arm  first (and use a number like 90 or -90)")); return; }
  if (name == "turncal") {
    if (mn_setTurnCal(num, oldV, newV)) {
      Serial.print(F("turn_dps: ")); Serial.print(oldV); Serial.print(F(" -> ")); Serial.println(newV);
      Serial.println(F("Run  turntest  again: it should now turn exactly 90 deg. Repeat until it does."));
    } else Serial.println(F("? run  turntest  first, then type the degrees it really turned, e.g.  turncal 80"));
    return;
  }
  if (name == "look")   { mn_setLook(num); return; }
  if (name == "assist") { mn_assistOn = (num != 0); return; }
  if (name == "fast")   { mn_fastOn = (num != 0); return; }
  if (name == "sweep")  { mn_sweepOn = (num != 0); return; }
  if (mn_setKnob(name, num, oldV, newV)) {
    Serial.print(name); Serial.print(F(": ")); Serial.print(oldV); Serial.print(F(" -> ")); Serial.println(newV);
    if (name == "turn_speed") Serial.println(F("note: after changing turn_speed run  turntest  again."));
  } else {
    Serial.println(F("? unknown name. Type 'show'."));
  }
}

// ---- 9.8  MANUAL: status line, entering / leaving / stopping, one thinking step ------
const char* mn_stateName() {
  switch (mn_state) {
    case MN_OFF: return "OFF";     case MN_READY: return "READY"; case MN_DRIVE: return "DRIVE";
    case MN_TURN: return "TURN";   default: return "TEST";
  }
}
void mn_printStatus(uint32_t now) {
  static uint32_t last = 0;
  if (MN_PRINT_MS == 0 || now - last < (uint32_t)MN_PRINT_MS) return;
  last = now;
  if (mn_state == MN_OFF) return;
  Serial.print(F("t=")); Serial.print((int)(now / 1000));
  Serial.print(F("s ")); Serial.print(mn_stateName());
  Serial.print(F(" cmd=")); Serial.print(mn_cmdX); Serial.print(F(",")); Serial.print(mn_cmdY);
  Serial.print(F(" fwd=")); if (mn_fwdCm > 0) Serial.print((int)(mn_fwdCm + 0.5f)); else Serial.print(F("--"));
  Serial.print(F(" srv=")); Serial.print(servoAngle);
  Serial.print(F(" L=")); Serial.print(mn_unitToPercent(mn_curL)); Serial.print(F(" R=")); Serial.print(mn_unitToPercent(mn_curR));
  Serial.print(F(" assist=")); Serial.print(mn_assistOn ? 1 : 0); Serial.print(F(" fast=")); Serial.println(mn_fastOn ? 1 : 0);
}

bool mn_busy() { return mn_state == MN_DRIVE || mn_state == MN_TURN || mn_state == MN_TEST; }   // true while the car is moving by command
void mn_stopNow(const char* why) {       // used by the MODE button: the same as the phone's STOP
  mn_disarmCar(millis(), why);
}
void mn_guardStop(uint32_t now) {        // the guard dog cut the power: treat it like a stop
  mn_hardStop(now, 300);
  if (mn_state != MN_OFF) { mn_cmdX = mn_cmdY = 0; if (MN_REQUIRE_ARM) mn_state = MN_OFF; else { mn_state = MN_READY; mn_needZero = true; mn_cmdAt = 0; } mn_addEvent("stall"); }
}
void mn_enter(uint32_t now) {            // the car just switched TO the MANUAL mode
  mn_curL = mn_curR = mn_tgtL = mn_tgtR = 0; mn_rawOn = false; mn_braking = false; mn_wasMoving = false;
  motorsOffNow();
  mn_state = MN_REQUIRE_ARM ? MN_OFF : MN_READY;
  mn_cmdX = mn_cmdY = 0; mn_cmdAt = 0; mn_cmdSeen = false; mn_needZero = !MN_REQUIRE_ARM;
  mn_linkSeen = false; mn_linkDown = false;
  mn_assistOn = true; mn_fastOn = false; mn_sweepOn = false; mn_lookDeg = 0;                 // safe state at every start
  mn_fwdCm = mn_fwdPrev = -1; mn_noEchoRun = 0; mn_sonarCm = -1; mn_redUntil = 0; mn_calWait = false;
  mn_turnLegsLeft = 0; mn_turnPause = false;
  mn_servoGo(90, now);                   // the sonar looks straight ahead
  Serial.println(F("[MANUAL] Join the Wi-Fi, open http://192.168.4.1/ and drive with the joystick. The GO switch is not needed."));
}
void mn_leave() { mn_curL = mn_curR = mn_tgtL = mn_tgtR = 0; mn_rawOn = false; mn_braking = false; motorsOffNow(); if (mn_settingsDirty) mn_saveSettings(); }

void mn_tick(uint32_t now) {             // one thinking step (every LOOP_MS)
  if ((float)loopGap > mn_loopGapMax) mn_loopGapMax = (float)loopGap;
  mn_updateSwitch(now);
  mn_controlStep(now);
  mn_sonarTask(now);
  mn_servoTask(now);
  mn_motorsUpdate(now);
  digitalWrite(PIN_LED_GREEN, mn_state != MN_OFF ? HIGH : LOW);
  digitalWrite(PIN_LED_RED, (int32_t)(now - mn_redUntil) < 0 ? HIGH : LOW);
  if (mn_settingsDirty && mn_state != MN_DRIVE && mn_state != MN_TURN && mn_state != MN_TEST && now - mn_dirtySince > 1500) mn_saveSettings();   // never write flash while driving
  mn_printStatus(now);
}
float mn_speedNow() { return (fabsf((float)mn_unitToPercent(mn_curL)) + fabsf((float)mn_unitToPercent(mn_curR))) / 2.0f; }



#if WIFI_PANEL
// ---- 9.9  MANUAL: what the phone page can ask -----------------------------------
// The live numbers (answer of /d and /cmd). Short key names keep it small and fast.
String mn_liveJson(unsigned long lastSeen, bool ok) {
  String j = "{\"ok\":"; j += ok ? 1 : 0;
  j += ",\"s\":\""; j += mn_stateName(); j += "\"";
  j += ",\"as\":"; j += mn_assistOn ? 1 : 0;
  j += ",\"f\":"; j += mn_fastOn ? 1 : 0;
  j += ",\"ra\":"; j += MN_REQUIRE_ARM ? 1 : 0;
  j += ",\"sw\":"; j += mn_sweepOn ? 1 : 0;
  j += ",\"lk\":"; j += mn_lookDeg;
  j += ",\"d\":"; j += (mn_fwdCm > 0 && (millis() - mn_fwdAt) < 600) ? (int)(mn_fwdCm + 0.5f) : -1;
  j += ",\"b\":"; j += mn_assistBlind ? 1 : 0;
  j += ",\"k\":"; j += (int)(mn_assistK * 100 + 0.5f);
  j += ",\"sa\":"; j += servoAngle;
  j += ",\"sd\":"; j += (mn_sonarCm > 0) ? (int)(mn_sonarCm + 0.5f) : -1;
  j += ",\"sg\":"; j += (unsigned long)mn_sonarSeq;
  j += ",\"sr\":"; j += servoReady(millis()) ? 1 : 0;
  j += ",\"l\":"; j += mn_unitToPercent(mn_curL);
  j += ",\"r\":"; j += mn_unitToPercent(mn_curR);
  j += ",\"tl\":"; j += mn_rawOn ? mn_rawL : mn_unitToPercent(mn_curL);
  j += ",\"tr\":"; j += mn_rawOn ? mn_rawR : mn_unitToPercent(mn_curR);
  j += ",\"dps\":"; j += MN_TURN_DPS;
  j += ",\"ts\":"; j += MN_TURN_SPEED;
  j += ",\"cal\":"; j += mn_calWait ? 1 : 0;
  j += ",\"stp\":"; j += MN_ASSIST_STOP_CM + (mn_fastOn ? MN_FAST_EXTRA_CM : 0);
  j += ",\"slw\":"; j += MN_ASSIST_SLOW_CM + (mn_fastOn ? MN_FAST_EXTRA_CM : 0);
  j += ",\"up\":"; j += (unsigned long)(millis() / 1000);
  j += ",\"gap\":"; j += (int)(mn_loopGapMax + 0.5f); mn_loopGapMax = 0;
  j += ",\"ev\":[";
  int sent = 0;
  unsigned long first = (mn_evNext > (unsigned long)MN_EV_MAX) ? mn_evNext - MN_EV_MAX : 1;
  if (lastSeen + 1 > first) first = lastSeen + 1;
  for (unsigned long id = first; id < mn_evNext && sent < 6; id++, sent++) {
    const CarEvent& e = mn_events[id % MN_EV_MAX];
    if (sent) j += ",";
    j += "["; j += (unsigned long)e.id; j += ",\""; j += e.code; j += "\","; j += e.arg; j += "]";
  }
  j += "]}";
  return j;
}
String mn_apiD(const Req& q) {                     // /d?x=..&y=..&e=<last message id seen>   (the joystick + the live numbers)
  String x = q.x, y = q.y, e = q.e;
  x.trim(); y.trim(); e.trim();
  const uint32_t now = millis();
  mn_lastLinkAt = now; mn_linkSeen = true;
  if (isNumber(x) && isNumber(y)) mn_setDriveCmd((int)x.toInt(), (int)y.toInt(), now);
  return mn_liveJson(isNumber(e) ? (unsigned long)e.toInt() : 0, true);
}
String mn_apiK() {                                 // /k : the settings list
  String j = "[";
  knobsAppend(j, mn_knobs, MN_KNOB_COUNT);
  j += "]";
  return j;
}
String mn_apiSet(const Req& q) {                   // /set?n=name&v=number
  String v = q.v; v.trim();
  int oldV = 0, newV = 0;
  mn_lastLinkAt = millis(); mn_linkSeen = true;
  const bool good = isNumber(v) && mn_setKnob(q.n, (int)v.toInt(), oldV, newV);
  if (!good) return "{\"ok\":0}";
  Serial.print(F("[PHONE] ")); Serial.print(q.n); Serial.print(F(": ")); Serial.print(oldV); Serial.print(F(" -> ")); Serial.println(newV);
  return String("{\"ok\":1,\"v\":") + newV + "}";
}
String mn_apiCal(const Req& q) {                   // /cal?d=80  ("the 90 degree test really turned 80 degrees")
  String d = q.d; d.trim();
  int oldV = 0, newV = 0;
  mn_lastLinkAt = millis(); mn_linkSeen = true;
  const bool good = isNumber(d) && mn_setTurnCal((int)d.toInt(), oldV, newV);
  if (!good) return "{\"ok\":0}";
  Serial.print(F("[PHONE] turn_dps: ")); Serial.print(oldV); Serial.print(F(" -> ")); Serial.println(newV);
  return String("{\"ok\":1,\"v\":") + newV + "}";
}
String mn_apiCmd(const Req& q) {                   // /cmd?c=arm|stop|turn|turntest|motortest|assist|fast|sweep|look&v=..
  const String& c = q.c;
  String vs = q.v; vs.trim();
  const bool hasV = isNumber(vs);
  const int v = hasV ? (int)vs.toInt() : 0;
  const uint32_t now = millis();
  mn_lastLinkAt = now; mn_linkSeen = true;
  bool ok = true;
  if (c == "arm")            mn_armCar(now, "armed_phone");
  else if (c == "stop")      mn_disarmCar(now, "stopped_phone");
  else if (c == "turn")      ok = hasV && (abs(v) == 90 || abs(v) == 180) && mn_startTurn(v, false, now);
  else if (c == "turntest")  ok = mn_startTurn(90, true, now);
  else if (c == "motortest") ok = mn_startMotorTest(now);
  else if (c == "assist")    { if (hasV) { mn_assistOn = (v != 0); mn_addEvent(mn_assistOn ? "assist_on" : "assist_off"); } else ok = false; }
  else if (c == "fast")      { if (hasV) { mn_fastOn = (v != 0); mn_addEvent(mn_fastOn ? "fast_on" : "fast_off"); } else ok = false; }
  else if (c == "sweep")     { if (hasV) mn_sweepOn = (v != 0); else ok = false; }
  else if (c == "look")      { if (hasV) mn_setLook(v); else ok = false; }
  else ok = false;
  return mn_liveJson(0xFFFFFFFFUL / 2, ok);        // events are fetched by /d only: here we ask for none
}

// ---- 9.10  MANUAL: the page --------------------------------------------------------
const char PAGE_MANUAL[] PROGMEM = R"HTML(<!doctype html><html lang=ar dir=rtl><head><meta charset=utf-8>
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
<!--MODEBAR-->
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
  stopped_phone:()=>T.ra?['⏹','التحكم اتقفل']:['⏹','وقفة طوارئ: رجّع العصا للنص وكمّل'],stopped_serial:()=>['⏹','التحكم اتقفل'],stopped_button:()=>['⏹','زرار المود وقّف العربية: رجّع العصا للنص وكمّل'],switch_off:()=>['⏹','السويتش اتقفل: العربية وقفت'],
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

#endif


// ============================================================================
//  SECTION 10 - THE EXPLORE MODE  (everything here starts with ex_ / EX_ and uses ONLY the EX_ settings)
//  It drives around an open space by itself: sweeping sonar, steers by how close the walls are, spins when the way ahead is closed.
// ============================================================================

// ---- 10.6  EXPLORE tests (Serial or phone) ------------------------------------------
// The 4 steps of the motor test: each side alone, then a spin each way. Numbers are -1 / 0 / +1 times turn_speed.
const TestStep EX_TEST_STEPS[] = {
  { 1, 0, 1200}, {0, 0, 800},     // 1) LEFT side forward only
  { 0, 1, 1200}, {0, 0, 800},     // 2) RIGHT side forward only
  {-1, 1, 1200}, {0, 0, 800},     // 3) spin LEFT
  { 1,-1, 1200}, {0, 0, 800},     // 4) spin RIGHT
};
const int EX_TEST_N = sizeof(EX_TEST_STEPS) / sizeof(EX_TEST_STEPS[0]);
const char* const EX_TEST_TEXT[4] = {
  "1) LEFT side FORWARD only (the left wheels should push the car FORWARD)",
  "2) RIGHT side FORWARD only (the right wheels should push the car FORWARD)",
  "3) SPIN LEFT (the car turns counter-clockwise, seen from above)",
  "4) SPIN RIGHT (the car turns clockwise, seen from above)",
};

// ---- 10.1  EXPLORE motors --------------------------------------------------------
float ex_nowLeft = 0, ex_nowRight = 0;      // what the motors really do now (percent)
int   ex_targetLeft = 0, ex_targetRight = 0;// what we want (percent)
bool  ex_braking = false;                   // true while the short-circuit brake is on

int ex_fixSpeed(float v, int trim) {        // trim + "motors don't move under MIN_MOVE"
  v = v * trim / 100.0f;
  if (v > 0 && v < MIN_MOVE) v = MIN_MOVE;
  if (v < 0 && v > -MIN_MOVE) v = -MIN_MOVE;
  if (v > 100) v = 100;
  if (v < -100) v = -100;
  return (int)(v + (v >= 0 ? 0.5f : -0.5f));
}
void ex_applyMotors() {
  if (ex_braking) { brakeBoth(); return; }
  const int l = (ex_nowLeft  == 0) ? 0 : ex_fixSpeed(ex_nowLeft,  EX_TRIM_LEFT);
  const int r = (ex_nowRight == 0) ? 0 : ex_fixSpeed(ex_nowRight, EX_TRIM_RIGHT);
  driveLR(l, r, EX_SWAP_SIDES != 0);        // EX_SWAP_SIDES = 1: the "left" numbers go to the right motor pins (and the other way round)
}
void ex_motorsFreeStop() { ex_braking = false; ex_nowLeft = ex_nowRight = 0; ex_targetLeft = ex_targetRight = 0; ex_applyMotors(); }
void ex_motorsBrake()    { ex_nowLeft = ex_nowRight = 0; ex_targetLeft = ex_targetRight = 0; ex_braking = true; ex_applyMotors(); }
void ex_driveNow(int l, int r) {            // set both sides at once, no ramp (used for turns)
  ex_braking = false; ex_nowLeft = ex_targetLeft = l; ex_nowRight = ex_targetRight = r; ex_applyMotors();
}
void ex_setTarget(int l, int r) { ex_braking = false; ex_targetLeft = l; ex_targetRight = r; }
void ex_motorsUpdate() {                    // every LOOP_MS: move toward the target with a small step (smooth start)
  if (ex_braking) return;
  const float step = EX_RAMP_PER_SEC * LOOP_MS / 1000.0f;
  float dl = ex_targetLeft  - ex_nowLeft;   if (dl >  step) dl =  step; if (dl < -step) dl = -step;
  float dr = ex_targetRight - ex_nowRight;  if (dr >  step) dr =  step; if (dr < -step) dr = -step;
  ex_nowLeft += dl; ex_nowRight += dr;
  ex_applyMotors();
}

// ---- 10.2  EXPLORE servo (the ping itself is shared, SECTION 7) -----------------------
void ex_servoGo(int angle, uint32_t now) {
  angle = constrain(angle, 0, 180);
  const int travel = abs(angle - servoAngle);
  servoWriteAngle(angle, EX_SERVO_FLIP != 0);
  servoReadyAt = now + (uint32_t)(travel * (constrain(EX_SERVO_DMS, 10, 100) / 10.0f)) + (uint32_t)constrain(EX_LOOK_MS, 0, 300) + (uint32_t)(travel > 0 ? EX_SCAN_WAIT_MS : 0);
  servoAngle = angle;
}

// ---- 10.3  EXPLORE start / stop (the GO switch is read once for all modes in SECTION 7) ------
bool ex_buttonLatch = false;            // only used when GO_IS_SWITCH = false
bool ex_remoteRun = false;              // the phone pressed START. Any change of the real switch clears it.
bool ex_wantRun() {
  if (goChangedEvent) ex_remoteRun = false;
  if (!GO_IS_SWITCH && goPressedEvent) ex_buttonLatch = !ex_buttonLatch;
  const bool physical = GO_IS_SWITCH ? goStable : ex_buttonLatch;
  return physical || ex_remoteRun;
}

// ---- 10.4  What the sweeping servo remembers + what the car feels ------------------
const int EX_NS = 5;                    // 5 directions: right, right-ahead, ahead, left-ahead, left
int   ex_scanN = EX_NS;
int   ex_scanAng[EX_MAX_SCAN];             // servo angle of each direction (0 = right, 90 = ahead, 180 = left)
float ex_scanCm[EX_MAX_SCAN];              // last distance in cm, -1 = no echo, -2 = not measured yet
uint32_t ex_lastPingAt = 0;
int   ex_cur = 2, ex_seqPos = 0;           // the direction being measured, and the place in the back-and-forth order
const int EX_SEQ[8] = {2, 1, 0, 1, 2, 3, 4, 3};
int   ex_lastTurnDeg = 0;               // +90 = spinning left, -90 = spinning right, 0 = driving
float ex_sideLeft = 0, ex_sideRight = 0, ex_sideAhead = 0;   // what the car feels (cm)
float ex_steerNow = 0;                  // -1 .. +1 (+ = turning left), smoothed
int   ex_warm = 0;                      // fresh readings still needed after a spin
bool  ex_pivoting = false; int ex_pivotDir = 0; uint32_t ex_pivotSince = 0; float ex_pivotExtraLeft = 0; bool ex_pivotOpen = false;
uint32_t ex_pivotOpenAt = 0; float ex_pivFront = -1;

void ex_setAngles() {
  const int mx = constrain(EX_SWEEP_DEG, 30, 75);
  ex_scanAng[0] = 90 - mx; ex_scanAng[1] = 90 - mx / 2; ex_scanAng[2] = 90; ex_scanAng[3] = 90 + mx / 2; ex_scanAng[4] = 90 + mx;
}
float ex_readCm(int i) { return (ex_scanCm[i] > 0) ? ex_scanCm[i] : (ex_scanCm[i] == -2 ? 60.0f : (float)EX_NOECHO_CM); }

// ---- 10.5  EXPLORE: the brain ---------------------------------------------------
ExploreState ex_state = EX_IDLE;
uint32_t ex_stateSince = 0, ex_runStart = 0, ex_driveStart = 0, ex_turnEnd = 0;
bool ex_armed = false;                  // true after we saw the switch OFF (a switch that is already ON does not start the car)
float ex_fwdCm = -1;                    // the way ahead (cm), for the Serial line
int   ex_cycles = 0;                    // how many spins so far
int   ex_testKind = 0;                  // 0 = normal run, 1 = 90-degree calibration turn, 2 = straight test, 3 = motor test
int   ex_testStep = 0; uint32_t ex_testStepEnd = 0;   // the motor test: which step, when it ends
int   ex_lastCalDeg = 0;                // the angle the last turncal test commanded
const char* ex_lastResult = "-";        // how the last run ended (the phone page shows it)
uint32_t ex_loopGapMax = 0;             // longest time between two thinking steps while running (ms); ~5 is perfect
bool  ex_settingsDirty = false; uint32_t ex_dirtySince = 0;

void ex_setState(ExploreState s, uint32_t now) { ex_state = s; ex_stateSince = now; }

void ex_stopRun(const char* text, bool trapped) {
  ex_motorsBrake();
  ex_state = EX_STOPPED; ex_stateSince = millis(); ex_armed = false; ex_testKind = 0; ex_pivoting = false;
  digitalWrite(PIN_LED_GREEN, trapped ? LOW : HIGH);
  digitalWrite(PIN_LED_RED,   trapped ? HIGH : LOW);
  ex_lastResult = text;
  Serial.print(F("[STOP] ")); Serial.println(text);
}
void ex_goIdle(uint32_t now) {
  ex_motorsFreeStop(); ex_state = EX_IDLE; ex_testKind = 0; ex_pivoting = false;
  ex_servoGo(90, now);
  digitalWrite(PIN_LED_GREEN, LOW); digitalWrite(PIN_LED_RED, LOW);
}

void ex_forgetReadings() { for (int i = 0; i < EX_NS; i++) ex_scanCm[i] = -2; ex_warm = EX_WARM_SAMPLES; }
void ex_startDriving(uint32_t now) {
  ex_setAngles(); ex_forgetReadings(); ex_steerNow = 0; ex_pivoting = false; ex_driveStart = now;
  ex_cur = 2; ex_seqPos = 0; ex_lastPingAt = now;
  ex_servoGo(ex_scanAng[ex_cur], now);
  ex_setState(EX_DRIVE, now);
}
void ex_startRun(uint32_t now) {
  ex_runStart = now; ex_cycles = 0; ex_lastTurnDeg = 0; ex_loopGapMax = 0;
  ex_testKind = 0; ex_lastResult = "RUNNING";
  ex_setAngles(); for (int i = 0; i < EX_NS; i++) ex_scanCm[i] = -2;
  ex_servoGo(90, now);
  digitalWrite(PIN_LED_GREEN, HIGH); digitalWrite(PIN_LED_RED, LOW);
  Serial.println(F("[START]"));
  ex_setState(EX_SETTLE, now);                                   // wait for the servo, then DRIVE
}

// One reading of the sweeping servo, then move the servo to the next direction. While spinning the servo looks straight ahead only.
void ex_senseStep(uint32_t now) {
  if (!servoReady(now) || now - ex_lastPingAt < 15) return;
  ex_lastPingAt = now;
  float cm;
  const bool ok = ping(cm);
  if (ex_pivoting) { ex_pivFront = ok ? cm : -1; return; }       // while spinning the servo stays ahead and measures fast
  ex_scanCm[ex_cur] = ok ? cm : -1;
  if (ex_warm > 0) ex_warm--;
  ex_seqPos = (ex_seqPos + 1) & 7; ex_cur = EX_SEQ[ex_seqPos];
  ex_servoGo(ex_scanAng[ex_cur], now);
}

int ex_shapeWheel(float x) {                                // motors do not move under MIN_MOVE: tiny = 0, small = MIN_MOVE
  const float a = fabsf(x);
  if (a < MIN_MOVE * 0.45f) return 0;
  if (a < MIN_MOVE) return (x > 0) ? MIN_MOVE : -MIN_MOVE;
  return (int)(x + (x >= 0 ? 0.5f : -0.5f));
}

bool ex_leftWasNear = false, ex_rightWasNear = false; uint32_t ex_leftHoldUntil = 0, ex_rightHoldUntil = 0;
void ex_driveLogic(uint32_t now) {
  if (EX_RUN_LIMIT_S > 0 && now - ex_runStart >= (uint32_t)EX_RUN_LIMIT_S * 1000UL) { ex_stopRun("time limit reached", false); return; }
  if (ex_testKind == 2 && now - ex_driveStart >= 3000) { ex_stopRun("straight test finished", false); return; }
  ex_senseStep(now);

  // ---- what the car feels ----
  float ahead = 200.0f, lc = EX_NEAR_CLIP_CM, rc = EX_NEAR_CLIP_CM, openL = 0, openR = 0; int nl = 0, nr = 0;
  for (int i = 0; i < EX_NS; i++) {
    const float off = fabsf((float)(ex_scanAng[i] - 90));
    const bool noEcho = (ex_scanCm[i] == -1);
    const float d = ex_readCm(i);
    const float th = off * 0.0174532925f;
    float lat = d * sinf(th), ahd = d * cosf(th);
    if (noEcho && off >= 45) { lat = (float)EX_NOECHO_CM + 5.0f; ahd = 200.0f; }   // a far side ray that hears nothing = a wall at a slant: it is a side wall, not a blocked way ahead
    if (lat < EX_HALF_LANE_CM) ahead = fminf(ahead, ahd);                    // blocks the lane of the car
    if (ex_scanAng[i] > 90) { openL += d; nl++; } else if (ex_scanAng[i] < 90) { openR += d; nr++; }
    if (fabsf((float)(ex_scanAng[i] - 90)) >= 25) {                         // the outer readings tell the distance of the side walls
      if (ex_scanAng[i] > 90) lc = fminf(lc, fminf(lat, (float)EX_NEAR_CLIP_CM)); else rc = fminf(rc, fminf(lat, (float)EX_NEAR_CLIP_CM));
    }
  }
  openL = nl ? openL / nl : 0; openR = nr ? openR / nr : 0;
  ex_sideLeft = lc; ex_sideRight = rc; ex_sideAhead = ahead; ex_fwdCm = ahead;

  // ---- way ahead closed: spin toward the more open side until it opens, plus a small extra angle ----
  if (!ex_pivoting && ahead < EX_STOP_CM && ex_warm < EX_WARM_SAMPLES - 2) {
    ex_pivoting = true; ex_pivotOpen = false; ex_pivotSince = now;
    ex_pivotDir = (openL >= openR) ? 1 : -1;
    ex_lastTurnDeg = 90 * ex_pivotDir; ex_cycles++;
    ex_servoGo(90, now); ex_pivFront = -1;
    Serial.print(F("[SPIN] way ahead ")); Serial.print((int)ahead); Serial.print(F(" cm, left ")); Serial.print((int)openL);
    Serial.print(F(" right ")); Serial.print((int)openR); Serial.print(ex_pivotDir > 0 ? F(" -> spin LEFT") : F(" -> spin RIGHT"));
    Serial.print(F("  [readings")); for (int i = 0; i < EX_NS; i++) { Serial.print(F(" ")); Serial.print(ex_scanAng[i]); Serial.print(F(":")); Serial.print((int)ex_scanCm[i]); } Serial.println(F("]"));
  }
  if (ex_pivoting) {
    const float f = ex_pivFront;                              // fast front reading (servo ahead), -1 = no echo
    // the front reading must be open for 120 ms in a row, then we keep spinning for PIVOT_EXTRA_DEG more
    if (!ex_pivotOpen) {
      if (f > EX_STOP_CM + 14) { if (ex_pivotOpenAt == 0) ex_pivotOpenAt = now; if (now - ex_pivotOpenAt >= 50) { ex_pivotOpen = true; ex_pivotExtraLeft = (float)EX_PIVOT_EXTRA_DEG / (float)constrain(EX_TURN_DPS, 20, 400) * 1000.0f; ex_pivotOpenAt = now; } }
      else ex_pivotOpenAt = 0;
    } else if (now - ex_pivotOpenAt >= (uint32_t)ex_pivotExtraLeft) {
      ex_pivoting = false; ex_pivotOpenAt = 0; ex_motorsBrake(); ex_forgetReadings(); ex_lastTurnDeg = 0;
      ex_cur = 2; ex_seqPos = 0; ex_servoGo(ex_scanAng[ex_cur], now); ex_steerNow = 0;
      Serial.println(F("[FLOW] way is open again"));
      return;
    }
    if (now - ex_pivotSince > 6000) { ex_stopRun("trapped: spinning did not open a way", true); return; }
    const int p = EX_SPEED_TURN;
    if (ex_pivotDir > 0) ex_driveNow(-p, +p); else ex_driveNow(+p, -p);
    return;
  }

  // ---- steering: the difference between the two sides, plus a push toward the open side when the front gets short ----
  const float slowD = EX_STOP_CM + EX_SLOW_EXTRA_CM;
  float e = (lc - rc) / (lc + rc + 1.0f);                  // + = left wall is farther = steer left
  float bias = 0;
  if (ahead < EX_STOP_CM + EX_BIAS_CM) bias = ((openL >= openR) ? 1.0f : -1.0f) * (1.0f - (ahead - EX_STOP_CM) / (float)EX_BIAS_CM) * 0.9f;
  float sT = constrain(1.0f * EX_STEER_GAIN / 100.0f * e + bias, -1.0f, 1.0f);
  // a wall that just ENDED on one side (a corner tip): do not turn toward that side until the car has driven past the tip
  const bool leftNear = lc < EX_NEAR_CLIP_CM - 4, rightNear = rc < EX_NEAR_CLIP_CM - 4;
  if (ex_leftWasNear && !leftNear)   ex_leftHoldUntil  = now + EX_TIP_HOLD_MS;
  if (ex_rightWasNear && !rightNear) ex_rightHoldUntil = now + EX_TIP_HOLD_MS;
  ex_leftWasNear = leftNear; ex_rightWasNear = rightNear;
  if ((int32_t)(ex_leftHoldUntil - now) > 0 && sT > 0) sT = 0;
  if ((int32_t)(ex_rightHoldUntil - now) > 0 && sT < 0) sT = 0;
  if (ex_testKind == 2) sT = 0;
  if (ex_warm > 0) sT *= 0.4f;                                 // fresh readings still coming in after a spin
  ex_steerNow += (sT - ex_steerNow) * 0.15f;
  float k = constrain((ahead - EX_STOP_CM) / (slowD - EX_STOP_CM), 0.0f, 1.0f);
  float v = EX_SPEED_SLOW + (EX_SPEED_FWD - EX_SPEED_SLOW) * k;
  if (ex_warm > 0) v = MIN_MOVE + 2;
  if (ex_testKind == 2 && ahead < EX_STOP_CM) { ex_stopRun("straight test: wall ahead", false); return; }
  const float a = fabsf(ex_steerNow);
  const float inner = v * (1.0f - 2.0f * a), outer = v;
  const float inn = fmaxf(inner, -0.6f * v);
  const int outI = ex_shapeWheel(outer), inI = ex_shapeWheel(inn);
  if (ex_steerNow >= 0) ex_setTarget(inI, outI); else ex_setTarget(outI, inI);   // + = left: the LEFT wheels are the inner ones
}

void ex_startTurn(int deg, uint32_t now) {                 // only the turncal test uses this
  ex_servoGo(90, now);
  if (deg == 0) { ex_setState(EX_SETTLE, now); return; }
  float ms = fabs((float)deg) / (float)constrain(EX_TURN_DPS, 20, 400) * 1000.0f;
  if (ms > 4000) ms = 4000;
  ex_turnEnd = now + (uint32_t)ms;
  const int p = EX_SPEED_TURN;
  if (deg > 0) ex_driveNow(-p, +p); else ex_driveNow(+p, -p);
  Serial.print(deg > 0 ? F("[TURN] (spin LEFT) ") : F("[TURN] (spin RIGHT) ")); Serial.print(deg); Serial.print(F(" deg for ")); Serial.print((int)ms); Serial.println(F(" ms"));
  ex_setState(EX_TURN, now);
}

void ex_brain(uint32_t now) {
  switch (ex_state) {
    case EX_DRIVE:  ex_driveLogic(now); break;
    case EX_TURN:
      if ((int32_t)(now - ex_turnEnd) >= 0) { ex_motorsBrake(); ex_setState(EX_SETTLE, now); }
      break;
    case EX_SETTLE:
      if (now - ex_stateSince >= (uint32_t)EX_SETTLE_MS && servoReady(now)) {
        ex_motorsFreeStop();
        if (ex_testKind == 1) {
          ex_testKind = 0; ex_lastCalDeg = 90;
          Serial.println(F("[CAL] done. Measure how many degrees the car REALLY turned, then type:  turncal <degrees>"));
          ex_stopRun("turn test finished", false);
        } else ex_startDriving(now);
      }
      break;
    case EX_TEST:                                        // the motor test: a list of small steps, one after the other (never blocks)
      if ((int32_t)(now - ex_testStepEnd) >= 0) {
        ex_testStep++;
        if (ex_testStep >= EX_TEST_N) { ex_motorsFreeStop(); Serial.println(F("[MOTORTEST] done. Tell me for each step what the car really did.")); ex_stopRun("motor test finished", false); break; }
        const TestStep& ts = EX_TEST_STEPS[ex_testStep];
        if (ts.l != 0 || ts.r != 0) Serial.println(EX_TEST_TEXT[ex_testStep / 2]);
        ex_driveNow(ts.l * EX_SPEED_TURN, ts.r * EX_SPEED_TURN);
        ex_testStepEnd = now + (uint32_t)ts.ms;
      }
      break;
    default: break;
  }
}


// ---- 10.7  EXPLORE settings table (saved in flash) -----------------------------------
Knob ex_knobs[] = {
  {"speed",      &EX_SPEED_FWD,  35, 100, 50},  {"steer",      &EX_STEER_GAIN, 30, 200, 100}, {"sweep",      &EX_SWEEP_DEG,  30, 75,  60},  {"look_ms",    &EX_LOOK_MS,    0, 300,  30},  {"servo_dms",  &EX_SERVO_DMS,  10, 100, 22},
  {"turn_dps",   &EX_TURN_DPS,   20, 400, 90},  {"stop_cm",    &EX_STOP_CM,    10, 60,  14},  {"turn_speed", &EX_SPEED_TURN, 40, 100, 60},
  {"trim_left",  &EX_TRIM_LEFT,  70, 100, 100}, {"trim_right", &EX_TRIM_RIGHT, 70, 100, 100},
  {"swap_sides", &EX_SWAP_SIDES, 0, 1,    1},   {"servo_flip", &EX_SERVO_FLIP, 0, 1,    0},  {"run_s",      &EX_RUN_LIMIT_S, 0, 3600, 0},
};
const int EX_KNOB_COUNT = sizeof(ex_knobs) / sizeof(ex_knobs[0]);

Preferences ex_prefs;                    // stored under the name "u_exp" (a new name on purpose: old settings of the separate sketch are not reused)
void ex_saveSettings() {
  ex_prefs.begin("u_exp", false);
  ex_prefs.putUInt("ver", 1);
  for (int i = 0; i < EX_KNOB_COUNT; i++) ex_prefs.putInt(ex_knobs[i].name, *ex_knobs[i].value);
  ex_prefs.end();
  ex_settingsDirty = false;
  Serial.println(F("[SAVE] EXPLORE settings saved to flash"));
}
void ex_loadSettings() {
  ex_prefs.begin("u_exp", false);
  if (ex_prefs.getUInt("ver", 0) == 1) {
    for (int i = 0; i < EX_KNOB_COUNT; i++) *ex_knobs[i].value = constrain(ex_prefs.getInt(ex_knobs[i].name, *ex_knobs[i].value), ex_knobs[i].lo, ex_knobs[i].hi);
  }
  ex_prefs.end();
}
void ex_printSettings() { knobsPrint(ex_knobs, EX_KNOB_COUNT); knobsPrint(lightKnobs, LIGHT_KNOB_COUNT); }
// Change one setting by its name. Used by BOTH the Serial Monitor and the phone page.
bool ex_setKnob(const String& name, int v, int& oldV, int& newV) {
  if (!knobSet(ex_knobs, EX_KNOB_COUNT, name, v, oldV, newV)) return false;
  if (newV != oldV) { ex_settingsDirty = true; ex_dirtySince = millis(); }
  return true;
}

// ---- 10.8  EXPLORE tests: 90-degree turn, straight drive, motors, sonar ------------------
// Turn test: the car spins LEFT for the time that belongs to 90 degrees (using EX_TURN_DPS).
bool ex_startTurnTest() {
  if (ex_state != EX_IDLE && ex_state != EX_STOPPED) return false;
  const uint32_t now = millis();
  ex_motorsFreeStop(); ex_armed = false;
  digitalWrite(PIN_LED_GREEN, HIGH); digitalWrite(PIN_LED_RED, LOW);
  ex_testKind = 1; ex_lastResult = "turn test";
  ex_servoGo(90, now);
  Serial.println(F("[CAL] spinning LEFT for the time of 90 degrees. Watch how far it turns. If it spins RIGHT: flip  swap_sides  (1 -> 0 or 0 -> 1) (or servo_flip 1 if the car turns the wrong way only in the maze)."));
  ex_startTurn(90, now);
  return true;
}
bool ex_startStraightTest() {
  if (ex_state != EX_IDLE && ex_state != EX_STOPPED) return false;
  const uint32_t now = millis();
  ex_motorsFreeStop(); ex_armed = false; ex_testKind = 2; ex_lastResult = "straight test";
  digitalWrite(PIN_LED_GREEN, HIGH); digitalWrite(PIN_LED_RED, LOW);
  ex_servoGo(90, now); ex_runStart = now;
  Serial.println(F("[TEST] driving straight for 3 s (stops early at a wall). Check if it drifts, then use trim_left / trim_right."));
  ex_setState(EX_SETTLE, now);
  return true;
}

// Motor test: each side alone, then a spin each way (about 8 seconds). Put the car on a stand or in free space.
// It uses the same path as real driving (EX_SWAP_SIDES, REVERSE_*), so it shows exactly what the turns will do.
// It runs as small steps inside ex_brain() - nothing waits, the guard dog and the phone keep working.
bool ex_startMotorTest() {
  if (ex_state != EX_IDLE && ex_state != EX_STOPPED) return false;
  const uint32_t now = millis();
  ex_motorsFreeStop(); ex_armed = false; ex_testKind = 3; ex_lastResult = "motor test";
  digitalWrite(PIN_LED_GREEN, HIGH); digitalWrite(PIN_LED_RED, LOW);
  ex_servoGo(90, now);
  Serial.print(F("[MOTORTEST] swap_sides=")); Serial.print(EX_SWAP_SIDES); Serial.print(F(" servo_flip=")); Serial.println(EX_SERVO_FLIP);
  ex_testStep = -1; ex_testStepEnd = now;
  ex_setState(EX_TEST, now);
  return true;
}
// Sonar test (about 12 s, Serial only; it waits with delayBeat() so the guard dog stays happy): does the sonar hear anything, and in which directions?
// Part 1: 30 readings straight ahead (wave your hand in front: the number must follow your hand).
// Part 2: one full look around, 3 readings per direction, the same way the real scan does it.
bool ex_startSonarTest() {
  if (ex_state != EX_IDLE && ex_state != EX_STOPPED) return false;
  ex_motorsFreeStop(); ex_armed = false; ex_testKind = 0;
  Serial.println(F("[SONARTEST] part 1: straight ahead, 30 readings (put a hand or a box 20-60 cm in front)"));
  ex_servoGo(90, millis()); delayBeat(500);
  int good = 0;
  for (int i = 0; i < 30; i++) {
    float cm; const bool ok = ping(cm);
    if (ok) { good++; Serial.print((int)(cm + 0.5f)); Serial.print(F(" ")); } else Serial.print(F("-- "));
    delayBeat(100);
  }
  Serial.println(F("")); Serial.print(F("[SONARTEST] answered ")); Serial.print(good); Serial.println(F(" of 30"));
  if (good < 15) Serial.println(F("[SONARTEST] too few answers: check ECHO wiring (1k/2k divider), the 5 V supply of the sonar, TRIG/ECHO pins 23/22, and that nothing is stuck to the sensor."));
  Serial.println(F("[SONARTEST] part 2: look around  (angle: answers of 3 / average cm)  180 = left, 0 = right"));
  for (int a = 180; a >= 0; a -= 15) {
    ex_servoGo(a, millis()); delayBeat(350);
    int g = 0; float sum = 0;
    for (int k = 0; k < 3; k++) { float cm; if (ping(cm)) { g++; sum += cm; } delayBeat(60); }
    Serial.print(a); Serial.print(F(": ")); Serial.print(g); Serial.print(F("/3 "));
    if (g) { Serial.print((int)(sum / g + 0.5f)); Serial.println(F(" cm")); } else Serial.println(F("--"));
  }
  ex_servoGo(90, millis());
  Serial.println(F("[SONARTEST] done."));
  return true;
}

// "turncal 80" = the 90-degree test really turned 80 degrees -> new TURN_DPS.
bool ex_setTurnCal(int realDeg, int& oldV, int& newV) {
  if (ex_lastCalDeg <= 0 || realDeg < 10 || realDeg > 400) return false;
  oldV = EX_TURN_DPS;
  const float v = EX_TURN_DPS * (float)realDeg / (float)ex_lastCalDeg;
  EX_TURN_DPS = constrain((int)(v + 0.5f), 20, 400);
  newV = EX_TURN_DPS; ex_settingsDirty = true; ex_dirtySince = millis();
  return true;
}

void ex_handleLine(String s) {           // s is already trimmed + lower case
  if (s == "help" || s == "?") {
    Serial.println(F("EXPLORE commands:  name value   (example: speed 45).  'show' lists all names and values."));
    Serial.println(F("turncal  -> spin-test 90 deg;  then  turncal <real degrees>  (example: turncal 80)"));
    Serial.println(F("motortest -> each motor side alone + a spin each way (shows if left/right are swapped)"));
    Serial.println(F("sonartest -> does the sonar answer? (30 readings ahead + a look around)"));
    Serial.println(F("fwdtest  -> drive straight 3 s (to see drift);  save  -> save now;  defaults -> factory numbers"));
    Serial.println(F("Changes are saved to flash automatically when the car is not running."));
    return;
  }
  if (s == "show") { ex_printSettings(); return; }
  if (s == "save") { ex_saveSettings(); return; }
  if (s == "defaults") { for (int i = 0; i < EX_KNOB_COUNT; i++) *ex_knobs[i].value = ex_knobs[i].def; ex_saveSettings(); return; }
  if (s == "fwdtest") { if (!ex_startStraightTest()) Serial.println(F("? stop the car first")); return; }
  if (s == "sonartest") { if (!ex_startSonarTest()) Serial.println(F("? stop the car first")); return; }
  if (s == "motortest") { if (!ex_startMotorTest()) Serial.println(F("? stop the car first")); return; }
  if (s == "turncal") { if (!ex_startTurnTest()) Serial.println(F("? stop the car first")); return; }
  const int sp = s.indexOf(' ');
  if (sp < 0) { Serial.println(F("? type: name value   or  help")); return; }
  const String name = s.substring(0, sp); String num = s.substring(sp + 1); num.trim();
  if (!isNumber(num)) { Serial.println(F("? the value must be a whole number, example: stop_cm 16")); return; }
  int oldV = 0, newV = 0;
  if (name == "turncal") {
    if (ex_setTurnCal((int)num.toInt(), oldV, newV)) {
      Serial.print(F("turn_dps: ")); Serial.print(oldV); Serial.print(F(" -> ")); Serial.println(newV);
      Serial.println(F("Run  turncal  again: it should now turn exactly 90 deg. Repeat until it does."));
    } else Serial.println(F("? run  turncal  first (the spin test), then type the degrees it turned, e.g.  turncal 80"));
    return;
  }
  if (ex_setKnob(name, (int)num.toInt(), oldV, newV) || knobSet(lightKnobs, LIGHT_KNOB_COUNT, name, (int)num.toInt(), oldV, newV)) {
    Serial.print(name); Serial.print(F(": ")); Serial.print(oldV); Serial.print(F(" -> ")); Serial.println(newV);
    if (name == "turn_speed") Serial.println(F("note: after changing turn_speed run  turncal  again."));
  } else {
    Serial.println(F("? unknown name. Type 'show'."));
  }
}

// ---- 10.9  EXPLORE: status line, entering / leaving / stopping, one thinking step ------
const char* ex_stateName() {
  switch (ex_state) {
    case EX_IDLE: return "IDLE";   case EX_DRIVE: return "DRIVE"; case EX_TURN: return "TURN";
    case EX_SETTLE: return "SETTLE"; case EX_TEST: return "TEST";
    default:   return "STOPPED";
  }
}
void ex_printStatus(uint32_t now) {
  static uint32_t last = 0;
  if (EX_PRINT_MS == 0 || now - last < (uint32_t)EX_PRINT_MS) return;
  last = now;
  if (ex_state == EX_IDLE) return;
  Serial.print(F("t=")); Serial.print((int)((now - ex_runStart) / 1000));
  Serial.print(F("s ")); Serial.print(ex_stateName());
  Serial.print(F(" fwd=")); if (ex_fwdCm > 0) Serial.print((int)(ex_fwdCm + 0.5f)); else Serial.print(F("--"));
  Serial.print(F(" srv=")); Serial.print(servoAngle);
  Serial.print(F(" L=")); Serial.print((int)ex_nowLeft); Serial.print(F(" R=")); Serial.print((int)ex_nowRight);
  Serial.print(F(" cycles=")); Serial.print(ex_cycles);
  Serial.print(F(" dps=")); Serial.print(EX_TURN_DPS); Serial.print(F(" pings=")); Serial.println((unsigned long)pingCount);
}

bool ex_busy() { return ex_state != EX_IDLE && ex_state != EX_STOPPED; }   // true while the car moves (a run or a test)
void ex_stopNow(const char* why) {       // used by the MODE button and the phone's STOP: stop at once, back to IDLE
  const uint32_t now = millis();
  ex_remoteRun = false; ex_armed = false;
  if (ex_state != EX_IDLE) ex_lastResult = why;
  ex_goIdle(now);
  Serial.print(F("[STOP] ")); Serial.println(why);
}
void ex_guardStop(uint32_t now) {        // the guard dog cut the power: stop and show the red LED
  (void)now;
  ex_stopRun("guard dog: the loop was frozen", true);
}
void ex_enter(uint32_t now) {            // the car just switched TO the EXPLORE mode
  ex_motorsFreeStop(); ex_state = EX_IDLE; ex_testKind = 0; ex_pivoting = false;
  ex_armed = false; ex_remoteRun = false; ex_buttonLatch = false;          // a switch that is already ON does NOT start the car: flip it OFF, then ON
  ex_lastResult = "-"; ex_cycles = 0; ex_loopGapMax = 0; ex_lastTurnDeg = 0; ex_fwdCm = -1;
  ex_setAngles(); for (int i = 0; i < EX_NS; i++) ex_scanCm[i] = -2;
  digitalWrite(PIN_LED_GREEN, LOW); digitalWrite(PIN_LED_RED, LOW);
  servoAngle = 0; ex_servoGo(90, now);   // start from a known angle, then look straight ahead
  Serial.println(F("[EXPLORE] Put the car in the open space, then switch ON = go, OFF = stop. Type 'help' for the tests (turncal, motortest...)."));
}
void ex_leave() { ex_motorsFreeStop(); ex_state = EX_IDLE; ex_testKind = 0; ex_pivoting = false; digitalWrite(PIN_LED_GREEN, LOW); digitalWrite(PIN_LED_RED, LOW); if (ex_settingsDirty) ex_saveSettings(); }

void ex_tick(uint32_t now) {             // one thinking step (every LOOP_MS)
  const bool running = ex_busy();
  if (running && loopGap > ex_loopGapMax) ex_loopGapMax = loopGap;
  const bool run = ex_wantRun();
  if (!run) {                                   // switch OFF
    ex_armed = true;
    if (ex_state != EX_IDLE && ex_testKind == 0) ex_goIdle(now);
    else if (ex_state == EX_STOPPED) { ex_state = EX_IDLE; }
  } else if (ex_state == EX_IDLE && ex_armed && ex_testKind == 0) {   // switch just turned ON
    ex_startRun(now);
  }
  if (ex_testKind != 0 && !run && ex_state == EX_IDLE) ex_testKind = 0;

  if (ex_state != EX_IDLE && ex_state != EX_STOPPED) { ex_brain(now); ex_motorsUpdate(); }
  if (ex_state == EX_STOPPED && ex_braking && now - ex_stateSince > 500) ex_motorsFreeStop();   // release the brake so the car can be pushed
  if (ex_settingsDirty && !running && now - ex_dirtySince > 1500) ex_saveSettings();             // never write flash while driving
  ex_printStatus(now);
}
float ex_speedNow() { return (fabsf(ex_nowLeft) + fabsf(ex_nowRight)) / 2.0f; }



#if WIFI_PANEL
// ---- 10.10  EXPLORE: what the phone page can ask ---------------------------------------
String ex_apiS() {                                 // /s : the live numbers
  String j = "{\"state\":\""; j += ex_stateName();
  j += "\",\"res\":\""; j += ex_lastResult;
  j += "\",\"fwd\":"; j += (int)ex_fwdCm;
  j += ",\"srv\":"; j += servoAngle;
  j += ",\"l\":"; j += (int)ex_nowLeft;
  j += ",\"r\":"; j += (int)ex_nowRight;
  j += ",\"cyc\":"; j += ex_cycles;
  j += ",\"turn\":"; j += ex_lastTurnDeg;
  j += ",\"a0\":"; j += ex_scanAng[0];
  j += ",\"rl\":"; j += (int)ex_sideLeft; j += ",\"rr\":"; j += (int)ex_sideRight;
  j += ",\"step\":"; j += (ex_scanAng[1] - ex_scanAng[0]);
  j += ",\"nec\":"; j += EX_NOECHO_CM;
  j += ",\"gap\":"; j += (unsigned long)ex_loopGapMax;
  j += ",\"sc\":[";
  for (int i = 0; i < ex_scanN; i++) { if (i) j += ","; j += (ex_scanCm[i] > 0) ? (int)(ex_scanCm[i] + 0.5f) : (ex_scanCm[i] == -2 ? -2 : -1); }
  j += "]}";
  return j;
}
String ex_apiK() {                                 // /k : the settings list (the SAME table as the Serial Monitor)
  String j = "[";
  knobsAppend(j, ex_knobs, EX_KNOB_COUNT);
  knobsAppend(j, lightKnobs, LIGHT_KNOB_COUNT);
  j += "]";
  return j;
}
String ex_apiSet(const Req& q) {                   // /set?n=name&v=number
  String v = q.v; v.trim();
  int oldV = 0, newV = 0;
  const bool good = isNumber(v) && (ex_setKnob(q.n, (int)v.toInt(), oldV, newV) || knobSet(lightKnobs, LIGHT_KNOB_COUNT, q.n, (int)v.toInt(), oldV, newV));
  if (!good) return "{\"ok\":0}";
  Serial.print(F("[PHONE] ")); Serial.print(q.n); Serial.print(F(": ")); Serial.print(oldV); Serial.print(F(" -> ")); Serial.println(newV);
  return String("{\"ok\":1,\"v\":") + newV + "}";
}
String ex_apiCal(const Req& q) {                   // /cal?d=80  ("the 90 degree test really turned 80 degrees")
  String d = q.d; d.trim();
  int oldV = 0, newV = 0;
  if (!isNumber(d) || !ex_setTurnCal((int)d.toInt(), oldV, newV)) return "{\"ok\":0}";
  Serial.print(F("[PHONE] turn_dps: ")); Serial.print(oldV); Serial.print(F(" -> ")); Serial.println(newV);
  return String("{\"ok\":1,\"v\":") + newV + "}";
}
String ex_apiCmd(const Req& q) {                   // /cmd?c=start|stop|turntest|fwdtest|motortest
  const String& c = q.c;
  const uint32_t now = millis();
  if (c == "start" && WIFI_CAN_START) {
    if (!ex_busy()) { ex_goIdle(now); ex_remoteRun = true; ex_armed = true; }     // ex_tick() starts it on the next step
    return "{\"ok\":1}";
  }
  if (c == "stop") { ex_stopNow("stopped from the phone"); return "{\"ok\":1}"; }
  if (c == "turntest" && WIFI_CAN_START)  return ex_startTurnTest()     ? "{\"ok\":1}" : "{\"ok\":0}";
  if (c == "motortest" && WIFI_CAN_START) return ex_startMotorTest()    ? "{\"ok\":1}" : "{\"ok\":0}";
  if (c == "fwdtest" && WIFI_CAN_START)   return ex_startStraightTest() ? "{\"ok\":1}" : "{\"ok\":0}";
  return "{\"ok\":0}";
}

// ---- 10.11  EXPLORE: the page --------------------------------------------------------
const char PAGE_EXPLORE[] PROGMEM = R"HTML(<!doctype html><html lang=ar dir=rtl><head><meta charset=utf-8>
<meta name=viewport content="width=device-width,initial-scale=1"><title>MOTIF SCOUT - EXPLORE</title>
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
<!--MODEBAR-->
<h1>EXPLORE</h1>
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
const G=[['الأساسيات',['speed','steer','sweep','look_ms','turn_dps']],['اختياري',['stop_cm','servo_dms','turn_speed','trim_left','trim_right']],['تركيب العربية',['swap_sides','servo_flip']]];
const AR={speed:['سرعة المشي','أعلى = أسرع لكن رد الفعل أقل وقت'],steer:['قوة الابتعاد عن الحيطة','أكبر = تتفادى أشدّ، لو بتتهزّ قلّله'],sweep:['زاوية بصّ السيرفو','أكبر = يشوف أوسع لكن التحديث أبطأ'],turn_dps:['درجات/ثانية للّفّ في المكان','الأفضل تضبطه بزرار اختبار اللفّة فوق'],stop_cm:['مسافة اللفّ في المكان (سم)','أكبر = تلفّ بدري'],swap_sides:['عكس اليمين/الشمال','1 = معكوس (الوضع الحالي لعربيتنا). لو لفّت غلط جرّب 0'],servo_flip:['عكس السيرفو','1 = قلب اتجاه السيرفو'],servo_dms:['بطء السيرفو','لو السيرفو بيرجف أو بيتأخر كبّره'],turn_speed:['قوة اللفّ في المكان','لو غيّرتها اعمل اختبار اللفّة تاني'],trim_left:['تعديل اليسار %','تجرّ يمين؟ قلّله'],trim_right:['تعديل اليمين %','تجرّ شمال؟ قلّله']};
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
    $('st').style.color=j.state=='DRIVE'?'#4ade80':j.state=='STOPPED'?'#f87171':j.state=='TEST'?'#38bdf8':'#e8edf5';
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

#endif


// ============================================================================
//  SECTION 11 - THE MODE MANAGER  (the MODE button, switching, feedback, Serial commands)
//  This is the only place that knows about all three modes. Each mode just offers the same small set of functions:
//     xx_enter()   xx_leave()   xx_tick()   xx_busy()   xx_stopNow()   xx_speedNow()   xx_handleLine()
//  (xx = lf / mn / ex).   Adding a fourth mode would mean adding one more line in each switch below.
// ============================================================================

const char* modeName(Mode m) { return m == MODE_LINE ? "LINE" : (m == MODE_MANUAL ? "MANUAL" : "EXPLORE"); }

bool modeIsBusy() {                   // is the car moving (or measuring) right now?
  switch (currentMode) {
    case MODE_LINE:   return lf_busy();
    case MODE_MANUAL: return mn_busy();
    default:          return ex_busy();
  }
}
void modeStopNow(const char* why) {   // stop the active mode at once (the MODE button does this while the car moves)
  switch (currentMode) {
    case MODE_LINE:   lf_stopNow(why); break;
    case MODE_MANUAL: mn_stopNow(why); break;
    default:          ex_stopNow(why); break;
  }
}
void modeGuardStop(uint32_t now) {    // the guard dog cut the power: tell the active mode
  switch (currentMode) {
    case MODE_LINE:   lf_stopNow("guard dog: the loop was frozen"); break;
    case MODE_MANUAL: mn_guardStop(now); break;
    default:          ex_guardStop(now); break;
  }
}
void modeTick(uint32_t now) {         // one thinking step of the active mode
  switch (currentMode) {
    case MODE_LINE:   lf_tick(now); break;
    case MODE_MANUAL: mn_tick(now); break;
    default:          ex_tick(now); break;
  }
}
#if LIGHTS
float lightsSpeedNow() {              // average wheel speed of the active mode (for the SPEED underglow)
  switch (currentMode) {
    case MODE_LINE:   return lf_speedNow();
    case MODE_MANUAL: return mn_speedNow();
    default:          return ex_speedNow();
  }
}
#endif

// Change the mode.  Returns 0 = done (or already in that mode), 1 = refused because the car is moving, 2 = no such mode.
// The car NEVER changes mode while it is moving: the button first stops it, and a second press changes the mode.
int modeRequest(int wanted, const char* who) {
  if (wanted < 0 || wanted >= MODE_COUNT) return 2;
  if (wanted == (int)currentMode) return 0;
  if (modeIsBusy()) {
    Serial.print(F("[MODE] refused (")); Serial.print(who); Serial.println(F("): the car is moving - stop it first"));
    return 1;
  }
  switch (currentMode) {              // the old mode lets go of the motors and of its LEDs
    case MODE_LINE:   lf_leave(); break;
    case MODE_MANUAL: mn_leave(); break;
    default:          ex_leave(); break;
  }
  motorsOffNow();
  digitalWrite(PIN_LED_GREEN, LOW); digitalWrite(PIN_LED_RED, LOW);
  currentMode = (Mode)wanted;
  modeFlashAt = millis() + 1;         // starts the "which mode?" blinks (+1: 0 means "nothing to show")
  const uint32_t now = millis();
  Serial.print(F("[MODE] ")); Serial.print((int)currentMode + 1); Serial.print(F(" = ")); Serial.print(modeName(currentMode));
  Serial.print(F("   (from ")); Serial.print(who); Serial.println(F(")   green LED blinks and the underglow flashes: 1 = LINE, 2 = MANUAL, 3 = EXPLORE"));
  switch (currentMode) {
    case MODE_LINE:   lf_enter(now); break;
    case MODE_MANUAL: mn_enter(now); break;
    default:          ex_enter(now); break;
  }
  return 0;
}

// ---- the MODE push button -------------------------------------------------------------------------------
//   car standing still   -> next mode  (LINE -> MANUAL -> EXPLORE -> LINE ...)
//   car moving           -> only STOP (so a press in a hurry can never change the mode under a moving car)
void handleModeButton() {
  if (!btnPressEvent) return;
  if (modeIsBusy()) { modeStopNow("MODE button: stopped (press again to change the mode)"); return; }
  modeRequest(((int)currentMode + 1) % MODE_COUNT, "button");
}

// ---- feedback on the two LEDs (the underglow is in lightsUpdate) ------------------------------------------
void modeFeedbackLeds(uint32_t now) {
  static bool wasActive = false;
  const bool active = modeFlashActive(now);
  if (active && modeIsBusy()) { modeFlashAt = 0; wasActive = false; return; }       // the car started moving: the mode's own LED logic takes over
  if (active) { digitalWrite(PIN_LED_GREEN, modeFlashOn(now) ? HIGH : LOW); digitalWrite(PIN_LED_RED, LOW); }
  else if (wasActive) { digitalWrite(PIN_LED_GREEN, LOW); digitalWrite(PIN_LED_RED, LOW); }
  wasActive = active;
}

// ---- Serial Monitor ---------------------------------------------------------------------------------------
void printPins() {
  Serial.println(F("PINS  motors left: ENA 25, IN1 26, IN2 27   right: ENB 13, IN3 32, IN4 33"));
  Serial.println(F("      IR left/centre/right: 34 / 35 / 39        sonar TRIG 23, ECHO 22 (divider)    servo 18"));
  Serial.println(F("      GO switch 21    MODE button 4    LEDs green 16, red 17"));
  Serial.println(F("      lights: front white 14, rear red 12, RGB 15 / 2 / 5"));
}
void printModes() {
  Serial.print(F("[MODE] now: ")); Serial.print((int)currentMode + 1); Serial.print(F(" = ")); Serial.println(modeName(currentMode));
  Serial.println(F("       1 = LINE   2 = MANUAL   3 = EXPLORE     change: press the MODE button, or type  mode 2  /  mode explore"));
}
void handleSerialLine(String s) {     // s is a whole line from the Serial Monitor
  s.trim(); s.toLowerCase();
  if (s.length() == 0) return;
  if (s == "mode" || s == "modes") { printModes(); return; }
  if (s == "pins") { printPins(); return; }
  if (s.startsWith("mode ")) {
    String a = s.substring(5); a.trim();
    int m = -1;
    if (a == "1" || a == "line") m = 0; else if (a == "2" || a == "manual") m = 1; else if (a == "3" || a == "explore") m = 2;
    if (m < 0) Serial.println(F("? type:  mode line   mode manual   mode explore   (or mode 1 / 2 / 3)"));
    else modeRequest(m, "Serial");
    return;
  }
  if (s == "help" || s == "?") {
    printModes();
    Serial.println(F("Shared commands:  mode <1|2|3|line|manual|explore>   modes   pins   help"));
    switch (currentMode) {
      case MODE_LINE:   lf_help(); break;
      case MODE_MANUAL: mn_help(); break;
      default:          ex_handleLine("help"); break;
    }
    return;
  }
  switch (currentMode) {              // everything else belongs to the mode the car is in
    case MODE_LINE:   lf_handleLine(s); break;
    case MODE_MANUAL: mn_handleLine(s); break;
    default:          ex_handleLine(s); break;
  }
}
String serialBuf = "";
void readSerial() {
  while (Serial.available()) {
    const char c = (char)Serial.read();
    if (c == '\n' || c == '\r') { handleSerialLine(serialBuf); serialBuf = ""; }
    else if (serialBuf.length() < 40) serialBuf += c;
  }
}



// ============================================================================
//  SECTION 12 - THE PHONE PANEL OVER WI-FI  (only exists when WIFI_PANEL is 1)
//
//   1) ACCESS POINT : the car makes its OWN Wi-Fi (no router, no internet).
//   2) WEB SERVER   : the car answers web addresses like a tiny website. ONE panel for three modes:
//        /                -> the page of the mode the car is in  (with a bar on top: LINE | MANUAL | EXPLORE)
//        /s /d /k /set /cal /cmd   -> the live numbers, the settings, the commands (each mode answers its own)
//        /mode            -> which mode is active;   /mode?to=1  -> change it (refused while the car moves)
//   3) POLLING      : the page asks the car again and again.
//  SAFETY: every request from a page carries the mode number of that page (mo=...). If the car is in another mode now,
//  the request is ignored - an old page of MANUAL can never drive the car after you changed to LINE.
//  Use: join Wi-Fi "MOTIF-SCOUT" (password in SECTION 1) on the phone, open  http://192.168.4.1/
// ============================================================================
#if WIFI_PANEL
#include <WiFi.h>
#include <WebServer.h>

WebServer server(80);

// The bar that is put at the top of every page (the page itself comes from SECTION 8, 9 or 10).
const char MODEBAR_HEAD[] PROGMEM = "<script>const MYMODE=";
const char MODEBAR_TAIL[] PROGMEM = R"HTML(;</script>
<style>#mb{display:flex;gap:6px;margin:0 0 6px;font-family:system-ui,sans-serif}#mb button{flex:1;padding:9px 2px;border:0;border-radius:10px;background:#26324a;color:#cfe0ff;font-size:14px;font-weight:700}#mb button.on{background:#f5b301;color:#111}#mbm{min-height:16px;font:12px system-ui,sans-serif;color:#f59e0b;margin-bottom:6px}</style>
<div id=mb></div><div id=mbm></div>
<script>(()=>{const N=['تتبّع الخط','يدوي','استكشاف'],mb=document.getElementById('mb'),mm=document.getElementById('mbm'),f0=window.fetch.bind(window);
window.fetch=(u,o)=>f0(String(u)+(String(u).indexOf('?')>=0?'&':'?')+'mo='+MYMODE,o);
N.forEach((n,i)=>{const b=document.createElement('button');b.textContent=(i+1)+'  '+n;if(i==MYMODE)b.className='on';
b.onclick=async()=>{try{const j=await (await f0('/mode?to='+i,{cache:'no-store'})).json();if(!j.ok)mm.textContent=j.busy?'العربية بتتحرك: أوقفها الأول (زرار «أوقف» أو زرار المود)، وبعدين غيّر المود':'مش قادر أغيّر المود';else mm.textContent=''}catch(e){}};mb.append(b)});
const chk=async()=>{try{const j=await (await f0('/mode',{cache:'no-store'})).json();if(j.mode!=MYMODE){location.reload();return}}catch(e){}setTimeout(chk,1000)};setTimeout(chk,1000)})();
</script>)HTML";

void sendJson(const String& body) {
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", body);
}

// The page of the active mode, sent in pieces (no big String in RAM): [page up to the marker] [the bar] [the rest of the page]
void pageRoot() {
  int m; { Lock lk; m = (int)currentMode; }
  const char* page = (m == MODE_LINE) ? PAGE_LINE : (m == MODE_MANUAL ? PAGE_MANUAL : PAGE_EXPLORE);
  const char* mark = strstr(page, "<!--MODEBAR-->");
  if (!mark) { server.send_P(200, "text/html; charset=utf-8", page); return; }
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/html; charset=utf-8", "");
  server.sendContent_P(page, (size_t)(mark - page));
  server.sendContent_P(MODEBAR_HEAD);
  server.sendContent(String(m));
  server.sendContent_P(MODEBAR_TAIL);
  server.sendContent_P(mark + 14);                 // 14 = length of the marker
  server.sendContent("");                          // end of the page
}

// which: 'S' live numbers, 'D' live numbers + joystick (MANUAL), 'K' settings list, 'T' set one setting, 'C' turn calibration, 'M' command
String routeApi(char which, const Req& q) {
  switch (currentMode) {
    case MODE_LINE:
      if (which == 'S') return lf_apiS();
      if (which == 'K') return lf_apiK();
      if (which == 'T') return lf_apiSet(q);
      if (which == 'M') return lf_apiCmd(q);
      break;
    case MODE_MANUAL:
      if (which == 'D') return mn_apiD(q);
      if (which == 'K') return mn_apiK();
      if (which == 'T') return mn_apiSet(q);
      if (which == 'C') return mn_apiCal(q);
      if (which == 'M') return mn_apiCmd(q);
      break;
    default:
      if (which == 'S') return ex_apiS();
      if (which == 'K') return ex_apiK();
      if (which == 'T') return ex_apiSet(q);
      if (which == 'C') return ex_apiCal(q);
      if (which == 'M') return ex_apiCmd(q);
      break;
  }
  return "{\"ok\":0}";                              // bad request: answer 200 + ok:0 (an error code would only fill the phone's console)
}
void handleApi(char which) {
  Req q;
  q.n = server.arg("n"); q.v = server.arg("v"); q.c = server.arg("c"); q.x = server.arg("x"); q.y = server.arg("y"); q.e = server.arg("e"); q.d = server.arg("d");
  const String mo = server.arg("mo");
  String out;
  {                                                 // the lock is held only while the car's variables are touched, never while the network is used
    Lock lk;
    const bool readOnly = (which == 'S' || which == 'K');
    if ((mo.length() == 0 && !readOnly) || (mo.length() > 0 && (!isNumber(mo) || mo.toInt() != (int)currentMode))) out = String("{\"ok\":0,\"mode\":") + (int)currentMode + "}";
    else out = routeApi(which, q);
  }
  sendJson(out);
}
void apiS() { handleApi('S'); }
void apiD() { handleApi('D'); }
void apiK() { handleApi('K'); }
void apiSet() { handleApi('T'); }
void apiCal() { handleApi('C'); }
void apiCmd() { handleApi('M'); }

void apiNoIcon() { server.send(204, "text/plain", ""); }     // browsers ask for /favicon.ico: answer "nothing" (no red error in the phone's console)
void apiMode() {                                    // /mode  or  /mode?to=1
  const String to = server.arg("to");
  int res = 0;
  String out;
  {
    Lock lk;
    if (to.length() > 0) res = isNumber(to) ? modeRequest((int)to.toInt(), "phone") : 2;
    out = String("{\"ok\":") + (res == 0 ? 1 : 0) + ",\"mode\":" + (int)currentMode + ",\"busy\":" + (modeIsBusy() ? 1 : 0) + "}";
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
  server.on("/s", HTTP_GET, apiS);
  server.on("/d", HTTP_GET, apiD);
  server.on("/k", HTTP_GET, apiK);
  server.on("/set", HTTP_GET, apiSet);
  server.on("/cal", HTTP_GET, apiCal);
  server.on("/cmd", HTTP_GET, apiCmd);
  server.on("/mode", HTTP_GET, apiMode);
  server.on("/favicon.ico", HTTP_GET, apiNoIcon);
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



// ============================================================================
//  SECTION 13 - setup() AND loop()
// ============================================================================
void setup() {
  // FIRST thing after a reset: every motor-driver pin LOW, so nothing can twitch while the rest starts up.
  pinMode(PIN_ENA, OUTPUT); pinMode(PIN_ENB, OUTPUT);
  pinMode(PIN_IN1, OUTPUT); pinMode(PIN_IN2, OUTPUT); pinMode(PIN_IN3, OUTPUT); pinMode(PIN_IN4, OUTPUT);
  digitalWrite(PIN_ENA, LOW); digitalWrite(PIN_ENB, LOW);
  digitalWrite(PIN_IN1, LOW); digitalWrite(PIN_IN2, LOW); digitalWrite(PIN_IN3, LOW); digitalWrite(PIN_IN4, LOW);
  if (!stateLock) stateLock = xSemaphoreCreateRecursiveMutex();
  Serial.begin(115200);
  delay(100);
  bootReason = (int)esp_reset_reason();
  mn_loadSettings();                                  // each mode loads ITS OWN saved settings (LINE keeps only its sensor calibration)
  ex_loadSettings();
  lf_loadCal();
  pinMode(PIN_IR_L, INPUT); pinMode(PIN_IR_C, INPUT); pinMode(PIN_IR_R, INPUT);
  pinMode(PIN_TRIG, OUTPUT); digitalWrite(PIN_TRIG, LOW); pinMode(PIN_ECHO, INPUT);
  pinMode(PIN_GO, INPUT_PULLUP);
  pinMode(PIN_MODE_BTN, INPUT_PULLUP);
  goStable = goLast = (digitalRead(PIN_GO) == LOW);   // switch already ON at power-up? then do NOT start: only a change starts
  btnStable = btnLast = (digitalRead(PIN_MODE_BTN) == LOW);   // a button held down at power-up does not count as a press
  pinMode(PIN_LED_GREEN, OUTPUT); pinMode(PIN_LED_RED, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT); digitalWrite(PIN_BUZZER, BUZZER_OFF_LEVEL);
  // PWM: the servo gets its channel first (it uses its own timer), then the two motor sides
  pwmAttach(PIN_SERVO, 0, 50, 14);
  pwmAttach(PIN_ENA, 2, MOTOR_HZ, MOTOR_BITS);
  pwmAttach(PIN_ENB, 3, MOTOR_HZ, MOTOR_BITS);
  motorsOffNow();
#if LIGHTS
  lightsBegin();
#endif
  servoAngle = 0; servoWriteAngle(90, false);         // look straight ahead until a mode takes over
  Serial.println(F("\n[BOOT] MOTIF SCOUT - one sketch, three modes. Type 'help'."));
  Serial.print(F("[BOOT] last reset reason = ")); Serial.print(bootReason);
  Serial.println(bootReason == 9 ? F("  (BROWNOUT: power dipped - check battery / wiring / 5 V supply)") : bootReason == 1 ? F("  (normal power-on)") : F(""));
  Serial.println(MODE_BUTTON ? F("[BOOT] MODE button on GPIO 4: press it while the car is still to change the mode.") : F("[BOOT] MODE button is OFF (MODE_BUTTON 0): change the mode from Serial or the phone."));
  wifiBegin();                                        // does nothing unless WIFI_PANEL is 1
  mn_addEvent("boot", bootReason);                    // the phone page shows why the board started
  currentMode = (BOOT_MODE >= 0 && BOOT_MODE < MODE_COUNT) ? (Mode)BOOT_MODE : MODE_LINE;
  modeFlashAt = millis() + 1;
  Serial.print(F("[MODE] ")); Serial.print((int)currentMode + 1); Serial.print(F(" = ")); Serial.print(modeName(currentMode)); Serial.println(F("   (start-up mode)"));
  switch (currentMode) {
    case MODE_LINE:   lf_enter(millis()); break;
    case MODE_MANUAL: mn_enter(millis()); break;
    default:          ex_enter(millis()); break;
  }
  loopBeat = millis();
  xTaskCreatePinnedToCore(guardTask, "guard", 2048, NULL, 2, NULL, 1);   // the guard dog (SECTION 7): it protects ALL modes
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
  loopGap = (lastTick != 0) ? (now - lastTick) : 0;
  lastTick = now;

  if (guardCut) {                               // the guard dog cut the power: stop the active mode properly
    guardCut = false;
    motorsOffNow();
    Serial.println(F("[GUARD] the main loop was frozen while the motors ran - power cut"));
    modeGuardStop(now);
  }
  updateGo(now);                                // the GO switch and the MODE button are read ONCE here for all modes
  updateModeButton(now);
  handleModeButton();
  modeTick(now);                                // the active mode thinks and drives
  modeFeedbackLeds(now);
#if LIGHTS
  lightsUpdate(now);
#endif
}
