/*
  ============================================================================
   NAFSAN DOG R1  -  3D-printed robot dog, Bluetooth controlled
  ============================================================================
   Hardware : Arduino Nano on a Nano expansion (I/O shield) board
              8 x SG90 / MG90S leg servos (per leg: HIP swings the thigh,
                                            KNEE bends the leg)
              1 x SG90 neck servo (turns the head)
              HC-SR04 ultrasonic "eyes" in the head
              TT gear motor + crank = wagging tail (DRV8833 module: IN1 A0, IN2 A2)
              HC-05 / HC-06 Bluetooth on the hardware serial port (D0/D1)
              passive buzzer (bark), battery voltage divider 10k/10k on A6
              2 x 18650 + 5 V buck converter (3 A or more) on the servo rail
   Phone app: NafsanDog_Controller.aia (MIT App Inventor) - or any
              "Bluetooth RC car" / terminal app that sends the characters below.

   Commands (single characters, 9600 baud):
     F forward  B back  L turn left  R turn right  S stop
     G fwd-left I fwd-right  H back-left  J back-right (curves)
     0..9 speed (slow..fast)   q fastest
     U / u  body higher / lower        K trot (fast)   k walk (4-beat, steady)
     P stand   O sit   Z lie down      Y play bow      E dance
     X give paw   Q happy (wag + bark + bounce)        T look around
     W / w  tail wag on / off          V / v  bark on / off
     < > look left / right   ^ look straight ahead
     A auto obstacle-avoid  N follow-me (keeps a hand's distance)  M manual
     C calibrate: every servo to 90 deg (lift the dog first!)
     !  joint test: each joint in turn swings FORWARD, then the head turns LEFT
     D  stop everything
     #  "smart app" hello: turns on the connection-lost failsafe and the
        distance / battery telemetry (the NAFSAN Dog app sends it)

   UPLOADING: the HC-05 is on D0/D1, the same pins as USB. Unplug the HC-05
   (or just its TXD wire) while uploading, then plug it back in.
  ============================================================================
*/
#include <Servo.h>

// ---------------- pins ----------------
// servo order everywhere in this sketch:  FL hip, FL knee, FR hip, FR knee,
//                                         RL hip, RL knee, RR hip, RR knee, NECK
const uint8_t SERVO_PIN[9] = {2, 3, 4, 5, 6, 7, 8, 9, 10};
const uint8_t TRIG = 11;
const uint8_t ECHO = 12;
const uint8_t STATUS_LED = 13;    // the Nano's own LED (the D13 header only feeds 5 V in)
const uint8_t TAIL_PIN = A0;      // -> DRV8833 IN1  (OUT1 / OUT2 -> TT motor)
const uint8_t TAIL_PIN2 = A2;     // -> DRV8833 IN2  (kept LOW: the motor turns one way)
const uint8_t BUZZER = A1;
const uint8_t BATT_PIN = A6;      // optional: battery+ -> 10k -> A6 -> 10k -> GND

// ---------------- calibration ----------------
// Fine trim in degrees, after the horns are fitted in calibrate pose (see README).
int8_t TRIM[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
// Direction of each servo. Run the joint test ('!'): every joint must move FORWARD
// (thigh towards the head, shin towards the head) and the head must turn LEFT.
// If one moves the other way, flip its 1 / -1.
const int8_t DIR[9] = {-1, -1, 1, 1, -1, -1, 1, 1, 1};

// ---------------- geometry (matches the 3D model, do not change) ----------------
const float L1 = 45.0;          // thigh: hip axis -> knee axis (mm)
const float L2 = 50.0;          // shin: knee axis -> foot centre (mm)
const float STAND_H = 74.0;     // hip axis -> foot centre when standing (mm)
// joint limits, tested collision-free in CAD/check_fit.py
// hip = thigh angle from straight down (+ = forward), knee = bend (0 = straight leg),
// shin = hip + knee = shin angle from straight down
const float HIP_MIN = -85.0, HIP_MAX = 30.0, REAR_HIP_MAX = -10.0;
const float KNEE_MIN = 20.0, KNEE_MAX = 160.0;
const float SHIN_MIN = 0.0, SHIN_MAX = 150.0, REAR_SHIN_MAX = 70.0;
const float PAN_MIN = -70.0, PAN_MAX = 70.0;

// ---------------- tuning ----------------
const float STRIDE = 22;        // half step length (mm) walking straight
const float TURN = 16;          // half step length (mm) turning on the spot
const float STRIDE_MAX = 26;    // never more than this (curves add both)
const float REAR_X = -4;        // rear feet step 4 mm behind the hips (keeps the rear thighs clear)
const float LIFT = 18;          // how high a stepping foot lifts (mm)
const float HEIGHT_MIN = -8, HEIGHT_MAX = 8;   // body height adjust (mm)
const float MAX_STEP = 2.5;     // fastest foot movement outside the gait: mm per 20 ms tick
const uint16_t TICK_MS = 20;    // 50 Hz control loop
const uint16_t FAILSAFE_MS = 700;
const uint8_t AVOID_CM = 25;    // auto mode: obstacle closer than this -> look around, turn away
const float LOW_BATT_V = 6.4;   // 2 x 18650: warn below this (only with the A6 divider)

// ---------------- state ----------------
Servo servo[9];
float fx[4], fh[4];             // foot targets now: x forward of the hip, h below the hip (mm)
float tx[4], th[4];             // where the feet are heading when not walking
float pan = 0, panTgt = 0;      // head angle (deg, + = left)
float height = 0;               // body height adjust (mm)
uint8_t speedLevel = 6;         // 1..10
bool trot = true;               // gait: trot (diagonal pairs) or 4-beat walk
float vx = 0, wz = 0;           // walking command: forward (-1..1), turn left (-1..1)
float phase = 0;                // gait phase 0..1
bool walking = false;
bool tailOn = false;            // tail switched on by the app
unsigned long tailUntil = 0;    // tail wags until this time (happy moments)
bool calibrating = false;

enum Mode { MANUAL, AVOID, FOLLOW };
Mode mode = MANUAL;
bool smartApp = false;
unsigned long lastCmd = 0, lastTick = 0, lastPing = 0, lastTele = 0, stateUntil = 0;
uint8_t aState = 0;
int distCm = 400, distL = 0, distR = 0;

// ---------------- scripted tricks (key frames) ----------------
// each frame: foot x of FL FR RL RR (mm), foot depth h of FL FR RL RR (mm), head pan (deg),
//             flags (1 = tail wags, 2 = bark at the start of the frame), time to get there (x10 ms)
struct Frame { int8_t x[4]; uint8_t h[4]; int8_t pan; uint8_t flags; uint8_t t; };
const Frame SIT[] PROGMEM = {
  {{ 8, 8, -4, -4}, {74, 74, 60, 60},   0, 0, 40},
  {{ 8, 8, -4, -4}, {74, 74, 44, 44},   0, 1, 50},
};
const Frame LIE[] PROGMEM = {
  {{ 0, 0, 0, 0}, {60, 60, 60, 60},   0, 0, 50},
  {{ 0, 0, 0, 0}, {41, 41, 41, 41},   0, 0, 60},
};
const Frame PAW[] PROGMEM = {           // sit, then give the front-left paw
  {{ 8, 20, -4, -4}, {74, 74, 44, 44},   0, 0, 60},
  {{40, 20, -4, -4}, {30, 74, 44, 44},  10, 1, 50},
  {{46, 20, -4, -4}, {12, 74, 44, 44},  10, 1, 30},
  {{40, 20, -4, -4}, {30, 74, 44, 44},  10, 1, 30},
  {{46, 20, -4, -4}, {12, 74, 44, 44},  10, 1, 30},
  {{40, 20, -4, -4}, {30, 74, 44, 44},  10, 1, 30},
  {{ 8, 20, -4, -4}, {74, 74, 44, 44},   0, 0, 50},
  {{ 0, 0, 0, 0},    {74, 74, 74, 74},   0, 0, 60},
};
const Frame BOW[] PROGMEM = {           // play bow: chest down, tail up and wagging
  {{14, 14, 0, 0}, {46, 46, 80, 80},   0, 3, 60},
  {{14, 14, 0, 0}, {46, 46, 80, 80},  25, 1, 40},
  {{14, 14, 0, 0}, {46, 46, 80, 80}, -25, 1, 50},
  {{14, 14, 0, 0}, {46, 46, 80, 80},   0, 3, 40},
  {{ 0, 0, 0, 0},  {74, 74, 74, 74},   0, 0, 60},
};
const Frame DANCE[] PROGMEM = {
  {{ 0, 0, 0, 0}, {64, 64, 82, 82},  30, 1, 30},
  {{ 0, 0, 0, 0}, {82, 82, 64, 64}, -30, 1, 30},
  {{ 0, 0, 0, 0}, {64, 64, 82, 82},  30, 1, 30},
  {{ 0, 0, 0, 0}, {82, 82, 64, 64}, -30, 1, 30},
  {{10, -10, 10, -10}, {66, 80, 80, 66},  0, 1, 30},
  {{-10, 10, -10, 10}, {80, 66, 66, 80},  0, 1, 30},
  {{10, -10, 10, -10}, {66, 80, 80, 66},  0, 1, 30},
  {{-10, 10, -10, 10}, {80, 66, 66, 80},  0, 1, 30},
  {{ 0, 0, 0, 0}, {56, 56, 56, 56},   0, 3, 40},
  {{ 0, 0, 0, 0}, {82, 82, 82, 82},   0, 1, 25},
  {{ 0, 0, 0, 0}, {74, 74, 74, 74},   0, 0, 40},
};
const Frame HAPPY[] PROGMEM = {
  {{ 0, 0, 0, 0}, {70, 70, 70, 70},  15, 3, 20},
  {{ 0, 0, 0, 0}, {78, 78, 78, 78}, -15, 1, 20},
  {{ 0, 0, 0, 0}, {70, 70, 70, 70},  15, 3, 20},
  {{ 0, 0, 0, 0}, {78, 78, 78, 78}, -15, 1, 20},
  {{ 0, 0, 0, 0}, {70, 70, 70, 70},   0, 1, 20},
  {{ 0, 0, 0, 0}, {74, 74, 74, 74},   0, 1, 30},
};
const Frame LOOK[] PROGMEM = {
  {{ 0, 0, 0, 0}, {74, 74, 74, 74},  60, 0, 60},
  {{ 0, 0, 0, 0}, {74, 74, 74, 74},  60, 0, 50},
  {{ 0, 0, 0, 0}, {74, 74, 74, 74}, -60, 0, 110},
  {{ 0, 0, 0, 0}, {74, 74, 74, 74}, -60, 0, 50},
  {{ 0, 0, 0, 0}, {74, 74, 74, 74},   0, 0, 60},
};
const Frame PUSHUPS[] PROGMEM = {
  {{ 0, 0, 0, 0}, {50, 50, 74, 74},   0, 0, 50},
  {{ 0, 0, 0, 0}, {82, 82, 74, 74},   0, 0, 50},
  {{ 0, 0, 0, 0}, {50, 50, 74, 74},   0, 0, 50},
  {{ 0, 0, 0, 0}, {82, 82, 74, 74},   0, 0, 50},
  {{ 0, 0, 0, 0}, {74, 74, 74, 74},   0, 2, 50},
};
const Frame* action = nullptr;
uint8_t actionLen = 0, actionIdx = 0;
bool holdLast = false;          // sit / lie: stay in the last frame
unsigned long frameStart = 0;
float fromX[4], fromH[4], fromPan;

// ---------------- sound ----------------
const uint16_t WOOF[] = {650, 70, 0, 25, 520, 110};   // freq, ms pairs (0 = pause)
uint8_t soundIdx = 255;
unsigned long soundNext = 0;
bool barking = false;           // 'V' held in the app: bark again and again

void bark() { soundIdx = 0; soundNext = 0; }

void soundUpdate(unsigned long now) {
  if (soundIdx == 255) {
    if (barking && now > soundNext + 350) bark();
    return;
  }
  if (now < soundNext) return;
  if (soundIdx >= sizeof(WOOF) / sizeof(WOOF[0])) { noTone(BUZZER); soundIdx = 255; soundNext = now; return; }
  uint16_t f = WOOF[soundIdx], ms = WOOF[soundIdx + 1];
  if (f) tone(BUZZER, f, ms); else noTone(BUZZER);
  soundNext = now + ms;
  soundIdx += 2;
}

void beep(uint16_t ms, uint16_t hz = 2200) { tone(BUZZER, hz, ms); }

// ============================================================================
// leg l: 0 FL, 1 FR, 2 RL, 3 RR
bool isRear(uint8_t l) { return l >= 2; }

void writeServo(uint8_t i, float deg) {
  float a = 90.0 + DIR[i] * deg + TRIM[i];
  a = constrain(a, 0, 180);
  servo[i].writeMicroseconds(544 + (int)(a * (2400.0 - 544.0) / 180.0 + 0.5));
}

// foot at x (forward of the hip) and h (below the hip) -> hip and knee angles (deg), knees point back
void legIK(uint8_t l, float x, float h, float &hip, float &knee) {
  float d = sqrt(x * x + h * h);
  d = constrain(d, fabs(L1 - L2) + 1.0, L1 + L2 - 0.5);
  float phi = atan2(x, h);
  float beta = acos(constrain((L1 * L1 + d * d - L2 * L2) / (2 * L1 * d), -1.0, 1.0));
  float gam = acos(constrain((L1 * L1 + L2 * L2 - d * d) / (2 * L1 * L2), -1.0, 1.0));
  hip = degrees(phi - beta);
  knee = 180.0 - degrees(gam);
  // keep inside the tested range (CAD/check_fit.py)
  hip = constrain(hip, HIP_MIN, isRear(l) ? REAR_HIP_MAX : HIP_MAX);
  knee = constrain(knee, KNEE_MIN, KNEE_MAX);
  float shinMax = isRear(l) ? REAR_SHIN_MAX : SHIN_MAX;
  if (hip + knee > shinMax) knee = shinMax - hip;
  if (hip + knee < SHIN_MIN) knee = SHIN_MIN - hip;
  knee = constrain(knee, KNEE_MIN, KNEE_MAX);
}

void writeAll() {
  if (calibrating) {
    for (uint8_t i = 0; i < 9; i++) writeServo(i, 0);
    return;
  }
  for (uint8_t l = 0; l < 4; l++) {
    float hip, knee;
    legIK(l, fx[l], fh[l], hip, knee);
    writeServo(2 * l, hip);
    writeServo(2 * l + 1, knee - 90.0);
  }
  writeServo(8, constrain(pan, PAN_MIN, PAN_MAX));
}

void standTargets() {
  for (uint8_t l = 0; l < 4; l++) { tx[l] = 0; th[l] = STAND_H + height; }
}

void startAction(const Frame* a, uint8_t len, bool hold = false) {
  walking = false; vx = wz = 0; calibrating = false;
  action = a; actionLen = len; actionIdx = 0; holdLast = hold; frameStart = millis();
  for (uint8_t l = 0; l < 4; l++) { fromX[l] = fx[l]; fromH[l] = fh[l]; }
  fromPan = pan;
  Frame f;
  memcpy_P(&f, &action[0], sizeof(Frame));
  if (f.flags & 2) bark();
}

void stopAll() {
  action = nullptr; walking = false; vx = wz = 0; calibrating = false;
  standTargets();
  panTgt = 0;
}

void tail(bool on) {                                       // DRV8833: IN1 HIGH + IN2 LOW = run, both LOW = coast
  digitalWrite(TAIL_PIN2, LOW);
  digitalWrite(TAIL_PIN, on ? HIGH : LOW);
}

// ---------------- gait ----------------
float smooth(float s) { return 0.5 - 0.5 * cos(PI * s); }   // 0..1 eased

void gaitPose(float dt) {
  float period = 1300 - 70 * speedLevel;                   // ms per full cycle: 1230 .. 600
  if (!trot) period *= 1.6;
  phase += dt / period;
  if (phase >= 1) phase -= 1;
  // trot: diagonal pairs (FL+RR, FR+RL); walk: RL, FL, RR, FR one after the other
  const float offT[4] = {0.0, 0.5, 0.5, 0.0};
  const float offW[4] = {0.25, 0.75, 0.0, 0.5};
  const float duty = trot ? 0.5 : 0.75;                     // fraction of the cycle on the ground
  float h = STAND_H + height;
  for (uint8_t l = 0; l < 4; l++) {
    bool left = (l == 0 || l == 2);
    float a = vx * STRIDE + (left ? -wz : wz) * TURN;
    a = constrain(a, -STRIDE_MAX, STRIDE_MAX);
    float c = (l >= 2) ? REAR_X : 0;                        // centre of the step
    float p = phase - (trot ? offT[l] : offW[l]);
    if (p < 0) p += 1;
    if (p < 1 - duty) {                                     // swing: lift and move forward
      float s = p / (1 - duty);
      fx[l] = c - a + 2 * a * smooth(s);
      fh[l] = h - LIFT * sin(PI * s);
    } else {                                                // stance: push back at constant speed
      float s = (p - (1 - duty)) / duty;
      fx[l] = c + a - 2 * a * s;
      fh[l] = h;
    }
  }
}

void drive(float x, float w) {
  action = nullptr; calibrating = false;
  if (!walking) { walking = true; phase = 0; }
  vx = x; wz = w;
}

void halt() { walking = false; vx = wz = 0; standTargets(); }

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

// ---------------- joint test ----------------
// servo angle (deg from 90) of joint i in the standing pose; the neck looks ahead
float jointBase(uint8_t i) {
  if (i == 8) return 0;
  float hip, knee;
  legIK(i / 2, 0, STAND_H + height, hip, knee);
  return (i % 2 == 0) ? hip : knee - 90.0;
}

// each joint in turn swings 25 deg FORWARD (head: LEFT) and back, twice, with a rising beep
void jointTest() {
  stopAll();
  for (uint8_t i = 0; i < 9; i++) {
    float b = jointBase(i);
    for (uint8_t r = 0; r < 2; r++) {
      beep(40, 1500 + 150 * i);
      for (int8_t d = 0; d <= 25; d += 5) { writeServo(i, b + d); delay(25); }
      delay(250);
      for (int8_t d = 25; d >= 0; d -= 5) { writeServo(i, b + d); delay(25); }
      delay(200);
    }
  }
  lastCmd = millis();
}

// ---------------- commands ----------------
void handle(char c) {
  lastCmd = millis();
  if (c >= '0' && c <= '9') { speedLevel = c - '0' + 1; return; }
  switch (c) {
    case 'F': drive( 1,  0); break;
    case 'B': drive(-1,  0); break;
    case 'L': drive( 0,  1); break;
    case 'R': drive( 0, -1); break;
    case 'G': drive( 1,  0.7); break;
    case 'I': drive( 1, -0.7); break;
    case 'H': drive(-1, -0.7); break;
    case 'J': drive(-1,  0.7); break;
    case 'S': if (mode == MANUAL && walking) halt(); break;
    case 'q': speedLevel = 10; break;
    case 'U': height = min(height + 4, HEIGHT_MAX); if (!walking && !action) standTargets(); break;
    case 'u': height = max(height - 4, HEIGHT_MIN); if (!walking && !action) standTargets(); break;
    case 'K': trot = true; break;
    case 'k': trot = false; break;
    case 'P': mode = MANUAL; stopAll(); break;
    case 'O': mode = MANUAL; startAction(SIT, sizeof(SIT) / sizeof(Frame), true); break;
    case 'Z': mode = MANUAL; startAction(LIE, sizeof(LIE) / sizeof(Frame), true); break;
    case 'X': mode = MANUAL; startAction(PAW, sizeof(PAW) / sizeof(Frame)); break;
    case 'Y': mode = MANUAL; startAction(BOW, sizeof(BOW) / sizeof(Frame)); break;
    case 'E': mode = MANUAL; startAction(DANCE, sizeof(DANCE) / sizeof(Frame)); break;
    case 'Q': mode = MANUAL; startAction(HAPPY, sizeof(HAPPY) / sizeof(Frame)); break;
    case 'T': if (!walking) startAction(LOOK, sizeof(LOOK) / sizeof(Frame)); break;
    case 'z': mode = MANUAL; startAction(PUSHUPS, sizeof(PUSHUPS) / sizeof(Frame)); break;
    case '<': panTgt = constrain(panTgt + 20, PAN_MIN, PAN_MAX); break;
    case '>': panTgt = constrain(panTgt - 20, PAN_MIN, PAN_MAX); break;
    case '^': panTgt = 0; break;
    case 'W': tailOn = true; break;
    case 'w': tailOn = false; break;
    case 'V': barking = true; bark(); break;
    case 'v': barking = false; break;
    case 'A': mode = AVOID; aState = 0; action = nullptr; beep(80); break;
    case 'N': mode = FOLLOW; aState = 0; action = nullptr; beep(80, 2600); break;
    case 'M': mode = MANUAL; stopAll(); break;
    case 'C': mode = MANUAL; stopAll(); height = 0; calibrating = true; break;
    case '!': mode = MANUAL; jointTest(); break;
    case 'D': mode = MANUAL; stopAll(); barking = false; tailOn = false; noTone(BUZZER); break;
    case '#': smartApp = true; beep(60, 2600); break;
    default: break;
  }
}

// ---------------- auto modes ----------------
void autoAvoid(unsigned long now) {
  switch (aState) {
    case 0:                                                  // walk until something is close
      panTgt = 0;
      if (distCm < AVOID_CM) { halt(); bark(); aState = 1; stateUntil = now + 700; }
      else drive(1, 0);
      break;
    case 1:                                                  // look left
      panTgt = 60;
      if (now > stateUntil) { distL = distCm; aState = 2; stateUntil = now + 1100; }
      break;
    case 2:                                                  // look right
      panTgt = -60;
      if (now > stateUntil) { distR = distCm; aState = 3; panTgt = 0; }
      break;
    case 3:                                                  // decide
      if (max(distL, distR) < AVOID_CM) { drive(-1, 0); aState = 4; stateUntil = now + 1500; }
      else { drive(0, distL > distR ? 1 : -1); aState = 5; stateUntil = now + 1800; }
      break;
    case 4:                                                  // backed up: now turn
      if (now > stateUntil) { drive(0, random(2) ? 1 : -1); aState = 5; stateUntil = now + 2200; }
      break;
    case 5:
      if (now > stateUntil) aState = 0;
      break;
  }
}

void followMe(unsigned long now) {
  if (distCm < 12)      { drive(-1, 0); tailUntil = 0; }
  else if (distCm < 20) { if (walking) halt(); tailUntil = now + 300; }   // close: wag!
  else if (distCm < 50) { drive(1, 0); }
  else                  { if (walking) halt(); }
  panTgt = 0;
}

// ============================================================================
void setup() {
  Serial.begin(9600);                                        // HC-05 default baud
  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);
  pinMode(BUZZER, OUTPUT);
  pinMode(TAIL_PIN, OUTPUT);
  pinMode(TAIL_PIN2, OUTPUT);
  pinMode(STATUS_LED, OUTPUT);
  tail(false);
  randomSeed(analogRead(A7));
  standTargets();
  for (uint8_t l = 0; l < 4; l++) { fx[l] = tx[l]; fh[l] = th[l]; }
  for (uint8_t i = 0; i < 9; i++) {                          // one servo at a time: gentle on the battery
    if (i < 8) {
      float hip, knee;
      legIK(i / 2, fx[i / 2], fh[i / 2], hip, knee);
      writeServo(i, (i % 2 == 0) ? hip : knee - 90.0);
    } else writeServo(8, 0);
    servo[i].attach(SERVO_PIN[i]);
    delay(120);
  }
  bark();
  tailUntil = millis() + 1500;                               // hello wag
}

void loop() {
  unsigned long now = millis();
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\r' && c != '\n' && c != ' ') handle(c);
  }

  // connection-lost failsafe (only with the smart app, which repeats held buttons)
  if (smartApp && mode == MANUAL && (walking || barking) && now - lastCmd > FAILSAFE_MS) {
    halt(); barking = false;
  }

  if (now - lastPing >= 100) {                               // ultrasonic 10 x per second
    lastPing = now;
    distCm = readDistance();
  }
  if (!action) {
    if (mode == AVOID) autoAvoid(now);
    else if (mode == FOLLOW) followMe(now);
  }
  soundUpdate(now);

  if (now - lastTick >= TICK_MS) {
    float dt = now - lastTick;
    if (dt > 100) dt = TICK_MS;
    lastTick = now;
    bool wag = tailOn || now < tailUntil;
    if (action) {                                            // key-framed trick
      Frame f;
      memcpy_P(&f, &action[actionIdx], sizeof(Frame));
      float s = (now - frameStart) / (f.t * 10.0);
      if (s >= 1) s = 1;
      float e = smooth(s);
      for (uint8_t l = 0; l < 4; l++) {
        fx[l] = fromX[l] + (f.x[l] - fromX[l]) * e;
        fh[l] = fromH[l] + (f.h[l] - fromH[l]) * e;
      }
      pan = fromPan + (f.pan - fromPan) * e;
      if (f.flags & 1) wag = true;
      if (s >= 1) {
        for (uint8_t l = 0; l < 4; l++) { fromX[l] = fx[l]; fromH[l] = fh[l]; }
        fromPan = pan;
        if (actionIdx + 1 >= actionLen) {
          if (holdLast) {                                    // sit / lie: stay until the next command
            for (uint8_t l = 0; l < 4; l++) { tx[l] = fx[l]; th[l] = fh[l]; }
            panTgt = pan;
          } else { standTargets(); panTgt = 0; }
          action = nullptr;
        } else {
          actionIdx++;
          frameStart = now;
          memcpy_P(&f, &action[actionIdx], sizeof(Frame));
          if (f.flags & 2) bark();
        }
      }
    } else if (walking) {
      gaitPose(dt);
    } else {                                                 // move smoothly to the target pose
      for (uint8_t l = 0; l < 4; l++) {
        fx[l] += constrain(tx[l] - fx[l], -MAX_STEP, MAX_STEP);
        fh[l] += constrain(th[l] - fh[l], -MAX_STEP, MAX_STEP);
      }
    }
    if (!action) pan += constrain(panTgt - pan, -4.0, 4.0);
    tail(wag && !calibrating);
    writeAll();
    digitalWrite(STATUS_LED, (walking || action) ? (now / 150) % 2 : HIGH);
  }

  if (smartApp && now - lastTele >= 500) {                   // telemetry line for the app
    lastTele = now;
    float v = readBattery();
    Serial.print(F("Eyes "));
    if (distCm >= 400) Serial.print(F("--")); else Serial.print(distCm);
    Serial.print(F(" cm   Battery "));
    if (v > 0) { Serial.print(v, 1); Serial.print(F(" V")); } else Serial.print(F("--"));
    if (v > 0 && v < LOW_BATT_V) Serial.print(F("  LOW!"));
    Serial.print('\n');
  }
}
