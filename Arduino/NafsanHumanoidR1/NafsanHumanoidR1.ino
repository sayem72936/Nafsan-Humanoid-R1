/*
  ============================================================================
   NAFSAN HUMANOID R1  -  Otto-style 2-legged walking robot, Bluetooth controlled
  ============================================================================
   Hardware : Arduino Nano on a Nano expansion (I/O shield) board
              6 x SG90 micro servos:  2 hips (turn the legs), 2 ankles (tilt the
              feet), 2 arms (shoulders)
              HC-05 / HC-06 Bluetooth on the hardware serial port (D0/D1)
              HC-SR04 ultrasonic "eyes", passive buzzer,
              optional battery voltage divider (10k / 10k) on A6
              2 x 18650 + 5 V 3 A buck converter powering the servo rail
   Phone app: NafsanHumanoid_Controller.aia (MIT App Inventor) - or any
              "Bluetooth RC car" / terminal app that sends the characters below.

   Commands (single characters, 9600 baud):
     F forward   B back   L turn left   R turn right   S stop
     Y moonwalk left      T moonwalk right
     0..9 speed (slow..fast)   q fastest
     W wave   U hands up   E dance   Z swing   J bounce
     P home pose (stop everything)    C calibrate: every servo to 90 deg
     X servo test: moves each joint in turn (checks the DIR table)
     A auto obstacle-avoid mode        M manual mode
     V / v horn on / off               D stop everything + horn off
     #  "smart app" hello: turns on the connection-lost failsafe and the
        distance / battery telemetry (the NAFSAN Humanoid app sends it)

   The motion code is copied line by line in CAD/firmware_sim.py, which
   CAD/check_fit.py uses to test every pose for collisions and balance.
   If you change a table here, change it there too.

   UPLOADING: the HC-05 is on D0/D1, the same pins as USB. Unplug the HC-05
   (or just its TXD wire) while uploading, then plug it back in.
  ============================================================================
*/
#include <Servo.h>
#include <avr/pgmspace.h>

// ---------------- pins ----------------
// joint order everywhere in this sketch:  hip L, hip R, ankle L, ankle R, arm L, arm R
const uint8_t SERVO_PIN[6] = {2, 3, 4, 5, 6, 7};
const uint8_t TRIG = 10;
const uint8_t ECHO = 11;
const uint8_t BUZZER = 12;
const uint8_t STATUS_LED = 13;
const uint8_t BATT_PIN = A6;      // optional: battery+ -> 10k -> A6 -> 10k -> GND

// ---------------- calibration ----------------
// Fine trim in degrees, after the horns are fitted in calibrate pose (see README).
int8_t TRIM[6] = {0, 0, 0, 0, 0, 0};
// Servo direction. Run the X test: if a joint moves the wrong way, flip its sign.
//   hips  : the X test turns the toes to the LEFT
//   ankles: the X test lifts the LEFT edge of the foot
//   arms  : the X test raises the arm forward
const int8_t DIR[6] = {-1, -1, 1, 1, -1, 1};

// ---------------- geometry (matches the 3D model, do not change) ----------------
// joint angles in degrees: hips/ankles 0 = straight, arms = angle from straight down
const int16_t NEUTRAL[6] = {0, 0, 0, 0, 90, 90};       // all servos at 90 deg
const int16_t LIM_LO[6] = {-30, -30, -30, -30, 5, 5};   // tested collision-free range (CAD/check_fit.py)
const int16_t LIM_HI[6] = {30, 30, 30, 30, 175, 175};
const int16_t ARM_REST = 10;
const int16_t HOME[6] = {0, 0, 0, 0, ARM_REST, ARM_REST};

// ---------------- tuning ----------------
const float MAX_STEP = 4.0;     // fastest joint movement outside the moves: deg per 20 ms tick
const uint16_t TICK_MS = 20;    // 50 Hz control loop
const uint16_t FAILSAFE_MS = 700;
const uint8_t AVOID_CM = 20;    // auto mode: obstacle closer than this -> back off and turn
const float LOW_BATT_V = 6.4;   // 2 x 18650: warn below this (only with the A6 divider)

// ---------------- oscillator moves ----------------
// joint = O + A * sin(360 deg * phase + P)   (one phase = one step cycle)
struct Move { int16_t A[6]; int16_t O[6]; int16_t P[6]; };
enum MoveId { WALK_F, WALK_B, TURN_L, TURN_R, MOON_L, MOON_R, SWING, BOUNCE, TWIST, NO_MOVE = -1 };
const Move MOVES[] PROGMEM = {
  //  A (amplitude)              O (offset)               P (phase, deg)
  {{25, 25, 20, 20, 18, 18}, {0, 0, 0, 0, 30, 30}, {90, 90, 0, 0, 0, 180}},      // WALK_F
  {{25, 25, 20, 20, 18, 18}, {0, 0, 0, 0, 30, 30}, {-90, -90, 0, 0, 180, 0}},    // WALK_B
  {{20, 20, 20, 20, 15, 15}, {0, 0, 0, 0, 25, 25}, {-90, 90, 0, 0, 0, 180}},     // TURN_L
  {{20, 20, 20, 20, 15, 15}, {0, 0, 0, 0, 25, 25}, {90, -90, 0, 0, 0, 180}},     // TURN_R
  {{0, 0, 22, 22, 25, 25}, {0, 0, 12, -12, 45, 45}, {0, 0, 0, -120, 0, 180}},    // MOON_L
  {{0, 0, 22, 22, 25, 25}, {0, 0, 12, -12, 45, 45}, {0, 0, 0, 120, 180, 0}},     // MOON_R
  {{0, 0, 18, 18, 35, 35}, {0, 0, 8, -8, 70, 70}, {0, 0, 0, 0, 0, 180}},         // SWING
  {{0, 0, 14, 14, 45, 45}, {0, 0, 14, -14, 110, 110}, {0, 0, 90, 270, 90, 90}},  // BOUNCE
  {{22, 22, 0, 0, 50, 50}, {0, 0, 0, 0, 90, 90}, {0, 0, 0, 0, 0, 180}},          // TWIST
};

// ---------------- actions ----------------
// a list of steps:  {move, cycles, {}}            run an oscillator move for some step cycles
//                   {-1, time x10 ms, {6 angles}}  glide to a pose
struct Step { int8_t move; uint8_t t; int16_t j[6]; };
const Step WAVE[] PROGMEM = {
  {-1, 50, {0, 0, -8, -8, 10, 170}},
  {-1, 25, {0, 0, -8, -8, 10, 135}},
  {-1, 25, {0, 0, -8, -8, 10, 172}},
  {-1, 25, {0, 0, -8, -8, 10, 135}},
  {-1, 25, {0, 0, -8, -8, 10, 172}},
  {-1, 25, {0, 0, -8, -8, 10, 135}},
  {-1, 25, {0, 0, -8, -8, 10, 172}},
  {-1, 50, {0, 0, 0, 0, 10, 10}},
};
const Step HANDSUP[] PROGMEM = {
  {-1, 45, {0, 0, 0, 0, 172, 172}},
  {-1, 25, {0, 0, 10, -10, 150, 150}},
  {-1, 25, {0, 0, 0, 0, 172, 172}},
  {-1, 25, {0, 0, 10, -10, 150, 150}},
  {-1, 25, {0, 0, 0, 0, 172, 172}},
  {-1, 50, {0, 0, 0, 0, 10, 10}},
};
const Step DANCE[] PROGMEM = {
  {8, 2, {0, 0, 0, 0, 0, 0}},
  {6, 2, {0, 0, 0, 0, 0, 0}},
  {7, 2, {0, 0, 0, 0, 0, 0}},
  {-1, 30, {15, 15, 0, 0, 172, 10}},
  {-1, 30, {-15, -15, 0, 0, 10, 172}},
  {-1, 30, {15, 15, 0, 0, 172, 10}},
  {-1, 30, {-15, -15, 0, 0, 10, 172}},
  {-1, 35, {0, 0, 0, 0, 172, 172}},
  {-1, 50, {0, 0, 0, 0, 10, 10}},
};
const Step SWING_X4[] PROGMEM = {
  {6, 4, {0, 0, 0, 0, 0, 0}},
};
const Step BOUNCE_X4[] PROGMEM = {
  {7, 4, {0, 0, 0, 0, 0, 0}},
};
const Step TEST[] PROGMEM = {
  {-1, 60, {20, 0, 0, 0, 10, 10}},
  {-1, 40, {0, 0, 0, 0, 10, 10}},
  {-1, 60, {0, 20, 0, 0, 10, 10}},
  {-1, 40, {0, 0, 0, 0, 10, 10}},
  {-1, 60, {0, 0, 15, 0, 10, 10}},
  {-1, 40, {0, 0, 0, 0, 10, 10}},
  {-1, 60, {0, 0, 0, 15, 10, 10}},
  {-1, 40, {0, 0, 0, 0, 10, 10}},
  {-1, 60, {0, 0, 0, 0, 90, 10}},
  {-1, 40, {0, 0, 0, 0, 10, 10}},
  {-1, 60, {0, 0, 0, 0, 10, 90}},
  {-1, 40, {0, 0, 0, 0, 10, 10}},
};
#define ACTION(a) a, sizeof(a) / sizeof(Step)

// ---------------- state ----------------
Servo servo[6];
float cur[6];                   // joint angles (deg)
float tgt[6];                   // where the joints are heading when nothing runs
uint8_t speedLevel = 7;         // 1..10
int8_t move = NO_MOVE;          // running oscillator move
int8_t cycles = -1;             // -1 = until stopped
float phase = 0;                // step cycles done
float blend = 1, bfrom[6];      // crossfade from the pose a move started from
const Step* action = nullptr;
uint8_t actionLen = 0;
int8_t actionIdx = 0;
unsigned long frameStart = 0;
float frameFrom[6];

enum Mode { MANUAL, AVOID };
Mode mode = MANUAL;
bool smartApp = false, calibrating = false;
unsigned long now = 0, lastCmd = 0, lastTick = 0, lastPing = 0, lastTele = 0, avoidUntil = 0;
uint8_t avoidStep = 0;
int distCm = 400;

// ============================================================================
float smooth(float s) { return 0.5 - 0.5 * cos(PI * s); }   // 0..1 eased

uint16_t periodMs() { return 2200 - 130 * speedLevel; }     // ms per step cycle: 2070 .. 900

float jointOut(uint8_t i) { return constrain(cur[i], LIM_LO[i], LIM_HI[i]); }

void writeServos() {
  for (uint8_t i = 0; i < 6; i++) {
    float a = 90.0 + DIR[i] * (jointOut(i) - NEUTRAL[i]) + TRIM[i];
    a = constrain(a, 0, 180);
    servo[i].writeMicroseconds(544 + (int)(a * (2400.0 - 544.0) / 180.0 + 0.5));
  }
}

void beep(uint16_t ms, uint16_t hz = 2200) { tone(BUZZER, hz, ms); }

void oscPose(int8_t m, float ph, float* out) {
  Move mv;
  memcpy_P(&mv, &MOVES[m], sizeof(Move));
  for (uint8_t i = 0; i < 6; i++)
    out[i] = mv.O[i] + mv.A[i] * sin(2 * PI * ph + mv.P[i] * (PI / 180.0));
}

void setHome(float* p) { for (uint8_t i = 0; i < 6; i++) p[i] = HOME[i]; }

void startMove(int8_t m, int8_t n) {
  if (move != m) {
    for (uint8_t i = 0; i < 6; i++) bfrom[i] = cur[i];
    blend = 0;
    if (move == NO_MOVE) phase = 0;
  }
  move = m; cycles = n;
}

void stopMove() { move = NO_MOVE; setHome(tgt); }

void stopAll() { action = nullptr; calibrating = false; stopMove(); }

void nextStep() {
  actionIdx++;
  if (actionIdx >= actionLen) { action = nullptr; stopMove(); return; }
  Step st;
  memcpy_P(&st, &action[actionIdx], sizeof(Step));
  move = NO_MOVE;
  if (st.move >= 0) {
    startMove(st.move, st.t);
    phase = 0;
  } else {
    frameStart = now;
    for (uint8_t i = 0; i < 6; i++) frameFrom[i] = cur[i];
  }
}

void startAction(const Step* a, uint8_t len) {
  move = NO_MOVE; calibrating = false;
  action = a; actionLen = len; actionIdx = -1;
  nextStep();
}

void drive(int8_t m) { action = nullptr; calibrating = false; startMove(m, -1); }

// ---------------- sensors ----------------
int readDistance() {
  digitalWrite(TRIG, LOW); delayMicroseconds(2);
  digitalWrite(TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
  unsigned long us = pulseIn(ECHO, HIGH, 20000UL);          // max ~3.4 m
  if (us == 0) return 400;
  return us / 58;
}

float readBattery() {
  int raw = analogRead(BATT_PIN);
  if (raw < 100) return 0;                                  // no divider fitted
  return raw * (5.0 / 1023.0) * 2.0;
}

// ---------------- commands ----------------
void handle(char c) {
  lastCmd = millis();
  if (c >= '0' && c <= '9') { speedLevel = c - '0' + 1; return; }
  switch (c) {
    case 'F': drive(WALK_F); break;
    case 'B': drive(WALK_B); break;
    case 'L': drive(TURN_L); break;
    case 'R': drive(TURN_R); break;
    case 'Y': drive(MOON_L); break;
    case 'T': drive(MOON_R); break;
    case 'S': if (mode == MANUAL && !action) stopMove(); break;
    case 'q': speedLevel = 10; break;
    case 'P': stopAll(); break;
    case 'W': startAction(ACTION(WAVE)); break;
    case 'U': startAction(ACTION(HANDSUP)); break;
    case 'E': startAction(ACTION(DANCE)); break;
    case 'Z': startAction(ACTION(SWING_X4)); break;
    case 'J': startAction(ACTION(BOUNCE_X4)); break;
    case 'X': startAction(ACTION(TEST)); break;
    case 'C': stopAll(); for (uint8_t i = 0; i < 6; i++) tgt[i] = NEUTRAL[i]; calibrating = true; break;
    case 'A': mode = AVOID; avoidStep = 0; beep(80); break;
    case 'M': mode = MANUAL; stopAll(); break;
    case 'V': tone(BUZZER, 1800); break;
    case 'v': noTone(BUZZER); break;
    case 'D': mode = MANUAL; stopAll(); noTone(BUZZER); break;
    case '#': smartApp = true; beep(60, 2600); break;
    default: break;
  }
}

// ---------------- auto obstacle avoid ----------------
void autoAvoid() {
  switch (avoidStep) {
    case 0:                                                  // walk forward until something is close
      if (distCm > 0 && distCm < AVOID_CM) {
        beep(120, 1500); drive(WALK_B); avoidStep = 1; avoidUntil = now + 3UL * periodMs();
      } else drive(WALK_F);
      break;
    case 1:                                                  // back off for 3 steps
      if (now > avoidUntil) { drive(random(2) ? TURN_L : TURN_R); avoidStep = 2; avoidUntil = now + 4UL * periodMs(); }
      break;
    case 2:                                                  // turn away for 4 steps
      if (now > avoidUntil) avoidStep = 0;
      break;
  }
}

// ---------------- one 20 ms tick (same as Firmware.tick in firmware_sim.py) ----------------
void tick() {
  if (mode == AVOID && !action) autoAvoid();
  if (move != NO_MOVE) {
    float T = periodMs();
    phase += TICK_MS / T;
    float osc[6];
    if (cycles >= 0 && phase >= cycles) {
      phase = cycles;
      oscPose(move, phase, osc);
      for (uint8_t i = 0; i < 6; i++) cur[i] = bfrom[i] + (osc[i] - bfrom[i]) * smooth(blend);
      if (action) nextStep(); else stopMove();
    } else {
      blend = min(1.0, blend + TICK_MS / (0.25 * T));
      oscPose(move, phase, osc);
      for (uint8_t i = 0; i < 6; i++) cur[i] = bfrom[i] + (osc[i] - bfrom[i]) * smooth(blend);
    }
  } else if (action) {
    Step st;
    memcpy_P(&st, &action[actionIdx], sizeof(Step));
    float s = (now - frameStart) / (st.t * 10.0);
    if (s > 1) s = 1;
    for (uint8_t i = 0; i < 6; i++) cur[i] = frameFrom[i] + (st.j[i] - frameFrom[i]) * smooth(s);
    if (s >= 1) nextStep();
  } else {
    for (uint8_t i = 0; i < 6; i++) cur[i] += constrain(tgt[i] - cur[i], -MAX_STEP, MAX_STEP);
  }
}

// ============================================================================
void setup() {
  Serial.begin(9600);                                        // HC-05 default baud
  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);
  pinMode(BUZZER, OUTPUT);
  pinMode(STATUS_LED, OUTPUT);
  randomSeed(analogRead(A7));
  setHome(cur);
  setHome(tgt);
  for (uint8_t i = 0; i < 6; i++) bfrom[i] = frameFrom[i] = cur[i];
  for (uint8_t i = 0; i < 6; i++) {                          // one servo at a time: gentle on the battery
    float a = constrain(90.0 + DIR[i] * (cur[i] - NEUTRAL[i]) + TRIM[i], 0, 180);
    servo[i].writeMicroseconds(544 + (int)(a * (2400.0 - 544.0) / 180.0 + 0.5));
    servo[i].attach(SERVO_PIN[i]);
    delay(150);
  }
  beep(70); delay(120); beep(70, 2800);
  lastTick = millis();
}

void loop() {
  now = millis();
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\r' && c != '\n' && c != ' ') handle(c);
  }

  // connection-lost failsafe (only with the smart app, which repeats held buttons)
  if (smartApp && mode == MANUAL && !action && move != NO_MOVE && now - lastCmd > FAILSAFE_MS) stopMove();

  if (now - lastPing >= 100) {                               // ultrasonic 10 x per second
    lastPing = now;
    distCm = readDistance();
    now = millis();
  }

  if (now - lastTick >= TICK_MS) {
    lastTick += TICK_MS;
    if (now - lastTick > 100) lastTick = now;                // fell far behind: do not race to catch up
    tick();
    writeServos();
    digitalWrite(STATUS_LED, (move != NO_MOVE || action) ? (now / 150) % 2 : HIGH);
  }

  if (smartApp && now - lastTele >= 500) {                   // telemetry line for the app
    lastTele = now;
    float v = readBattery();
    Serial.print(F("Eyes "));
    if (distCm >= 400) Serial.print(F("--")); else Serial.print(distCm);
    Serial.print(F(" cm   Battery "));
    if (v > 0) { Serial.print(v, 1); Serial.print(F(" V")); } else Serial.print(F("--"));
    if (v > 0 && v < LOW_BATT_V) Serial.print(F("  LOW!"));
    if (mode == AVOID) Serial.print(F("   AUTO"));
    Serial.print('\n');
  }
}
