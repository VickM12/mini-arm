/*
  MiniArm gesture demo

  Buttons:
  - K1 (pin 8): nod_yes()
  - K2 (pin 9): shake_no()
  - K1 + K2:   wave()

  Servos (your hardware map):
  - S1 (claw)      on pin 7
  - S2 (wrist)     on pin 6
  - S3 (elbow)     on pin 5
  - S4 (shoulder)  on pin 3
  - S5 (base rot)  on pin 4
*/

#include <Arduino.h>
#include <Servo.h>

static const uint8_t keyPins[2] = { 8, 9 };               // K1, K2 (INPUT_PULLUP)
// Servo pin mapping (S1..S5).
static const uint8_t servoPins[5] = { 7, 6, 5, 4, 3 };    // S1..S5

// Serial control:
// Send one of these commands (newline optional):
// - "N" -> nod_yes
// - "S" -> shake_no
// - "W" -> wave
// - "P" -> return to snake pose
static const uint32_t SERIAL_BAUD = 9600;

// Logical servo indices (your mapping)
static const uint8_t S1 = 0; // claw / gripper (mirrored)
static const uint8_t S2 = 1; // wrist
static const uint8_t S3 = 2; // elbow
static const uint8_t S4 = 3; // shoulder
static const uint8_t S5 = 4; // rotating base

static Servo servos[5];
static uint8_t currentAngles[5] = { 90, 90, 90, 90, 90 };
static bool busy = false;

// Per-servo direction flags.
// Set to true if that joint moves the "wrong way" for increasing angles.
// (Claw is reversed by default to match the factory sketch.)
static const bool SERVO_REVERSED[5] = {
  true,  // S1 claw
  false, // S2 wrist
  false, // S3 elbow
  true,  // S4 shoulder (your build appears reversed vs our assumption)
  false  // S5 base rotation
};

// Poses are in "logical" angles (0-180) before the claw mirror is applied.
// Tweak these 5 numbers if your geometry looks off.
static const uint8_t POSE_SNAKE_FWD[5] = {
  95,  // S1 claw slightly open
  140, // S2 wrist "head" up a bit
  75,  // S3 elbow forward
  95, // S4 shoulder forward (lean)
  90   // S5 base centered
};

static const uint8_t POSE_WAVE_VERTICAL[5] = {
  95, // S1 claw slightly open
  90, // S2 wrist neutral
  90, // S3 elbow neutral
  90, // S4 shoulder neutral
  90  // S5 base centered (then we sweep it to wave)
};

static uint8_t clampU8(int v, int lo, int hi) {
  if (v < lo) return (uint8_t)lo;
  if (v > hi) return (uint8_t)hi;
  return (uint8_t)v;
}

static void writeServo(uint8_t idx, uint8_t angle) {
  angle = clampU8(angle, 0, 180);
  currentAngles[idx] = angle;
  uint8_t out = SERVO_REVERSED[idx] ? (uint8_t)(180 - angle) : angle;
  servos[idx].write(out);
}

static void applyPose(const uint8_t pose[5]) {
  writeServo(S1, pose[S1]);
  writeServo(S2, pose[S2]);
  writeServo(S3, pose[S3]);
  writeServo(S4, pose[S4]);
  writeServo(S5, pose[S5]);
}

static void moveToPoseSmooth(const uint8_t pose[5], uint16_t ms) {
  // Order matters a little for safety: base -> shoulder -> elbow -> wrist -> claw
  moveServoSmooth(S5, pose[S5], ms);
  moveServoSmooth(S4, pose[S4], ms);
  moveServoSmooth(S3, pose[S3], ms);
  moveServoSmooth(S2, pose[S2], ms);
  moveServoSmooth(S1, pose[S1], ms);
}

static void moveServoSmooth(uint8_t idx, uint8_t target, uint16_t ms) {
  target = clampU8(target, 0, 180);
  uint8_t start = currentAngles[idx];
  int16_t delta = (int16_t)target - (int16_t)start;
  uint16_t steps = ms / 15;
  if (steps < 1) steps = 1;

  for (uint16_t i = 1; i <= steps; ++i) {
    int16_t a = (int16_t)start + (delta * (int32_t)i) / (int32_t)steps;
    writeServo(idx, (uint8_t)a);
    delay(15);
  }
  // Ensure we land exactly on the target (avoids tiny residual offsets).
  writeServo(idx, target);
}

static void poseNeutral() {
  // "Snake" pose, leaning forward slightly:
  //      __
  //    /
  //   |
  applyPose(POSE_SNAKE_FWD);
}

void nod_yes() {
  busy = true;

  // Start from the snake pose, then nod the "head" (wrist/claw) from there.
  moveToPoseSmooth(POSE_SNAKE_FWD, 250);

  uint8_t headCenter = POSE_SNAKE_FWD[S2];
  uint8_t headDown = clampU8((int)headCenter - 25, 0, 180);
  uint8_t headUp = clampU8((int)headCenter + 15, 0, 180);
  for (uint8_t i = 0; i < 2; ++i) {
    moveServoSmooth(S2, headDown, 180);
    moveServoSmooth(S2, headUp, 180);
  }
  moveServoSmooth(S2, headCenter, 200);

  moveToPoseSmooth(POSE_SNAKE_FWD, 200);

  busy = false;
}

void shake_no() {
  busy = true;

  // "Shake no": rotate base left/right.
  moveServoSmooth(S5, 90, 200);
  for (uint8_t i = 0; i < 3; ++i) {
    moveServoSmooth(S5, 60, 220);
    moveServoSmooth(S5, 120, 220);
  }
  moveServoSmooth(S5, 90, 220);

  busy = false;
}

void wave() {
  busy = true;

  // Wave: arm straight up/down, then wiggle the wrist.
  moveToPoseSmooth(POSE_WAVE_VERTICAL, 500);

  for (uint8_t i = 0; i < 5; ++i) {
    // Wave side-to-side by sweeping the rotating base (S5).
    moveServoSmooth(S5, 50, 320);
    moveServoSmooth(S5, 130, 320);
  }
  moveServoSmooth(S5, POSE_WAVE_VERTICAL[S5], 350);

  // Return to snake idle pose
  moveToPoseSmooth(POSE_SNAKE_FWD, 500);

  busy = false;
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  Serial.println("READY");
  for (uint8_t i = 0; i < 2; ++i) {
    pinMode(keyPins[i], INPUT_PULLUP);
  }

  for (uint8_t i = 0; i < 5; ++i) {
    servos[i].attach(servoPins[i]);
  }

  poseNeutral();
}

void loop() {
  static uint32_t lastTick = 0;
 
 static bool lastK1 = false;
  static bool lastK2 = false;

  // Serial commands (work even if buttons aren't used).
  if (!busy && Serial.available() > 0) {
    char c = 0;
    // Drain the buffer; keep the last non-whitespace character.
    while (Serial.available() > 0) {
      char r = (char)Serial.read();
      if (r != '\n' && r != '\r' && r != ' ' && r != '\t') {
        c = r;
      }
    }
    if (c == 0) {
      // whitespace-only input
    } else if (c == 'N' || c == 'n') {
      Serial.println("ACK:N");
      nod_yes();
    } else if (c == 'S' || c == 's') {
      Serial.println("ACK:S");
      shake_no();
    } else if (c == 'W' || c == 'w') {
      Serial.println("ACK:W");
      wave();
    } else if (c == 'P' || c == 'p') {
      Serial.println("ACK:P");
      busy = true;
      moveToPoseSmooth(POSE_SNAKE_FWD, 400);
      busy = false;
    } else {
      Serial.print("ERR:");
      Serial.println(c);
    }
  }

  if (busy) {
    delay(10);
    return;
  }

  if (millis() - lastTick < 20) return;
  lastTick = millis();

  bool k1 = (digitalRead(keyPins[0]) == LOW);
  bool k2 = (digitalRead(keyPins[1]) == LOW);

  // Trigger on new press (edge)
  bool k1Press = k1 && !lastK1;
  bool k2Press = k2 && !lastK2;

  if ((k1 && k2) && (k1Press || k2Press)) {
    wave();
  } else if (k1Press) {
    nod_yes();
  } else if (k2Press) {
    shake_no();
  }

  lastK1 = k1;
  lastK2 = k2;
}