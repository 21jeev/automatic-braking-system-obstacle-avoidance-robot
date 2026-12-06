/*
  Automatic Braking System Integrated with Obstacle Avoidance
  CMR Institute of Technology, Bengaluru - Department of ECE (mini project)
  Board: Arduino Uno R3 + L293D motor shield (Adafruit Motor Shield v1 style)
  Parts: HC-SR04 (Trig A2, Echo A3), SG90 servo (SER1, pin 10), 4 BO motors (M1-M4)
  Library needed: "Adafruit Motor Shield library" (AFMotor.h)
*/

#include <AFMotor.h>
#include <Servo.h>

// ===== PINS =====
#define TRIG_PIN A2
#define ECHO_PIN A3

// ===== SETTINGS =====
#define STOP_DIST      30    // cm: brake + avoid
#define SLOW_DIST      50    // cm: start slowing
#define OPEN_DIST      55    // cm: front must be this clear to count as open
#define CLEAR_DIST     40    // cm: a side needs this much room to count as free
#define LOST_VALUE     45    // cm: "no echo" while scanning = unknown, not open
#define TOO_CLOSE      15    // cm: reverse a little only if closer than this
#define TIE_MARGIN     8     // cm: sides this close = "equal"
#define MIN_VALID      4     // cm: ignore readings below this (noise)
#define FAR_CAP        150   // cm: cap far readings in scans

#define FAST_SPEED     150
#define SLOW_SPEED     115
#define BACK_SPEED     150
#define BRAKE_SPEED    170
#define TURN_SPEED     220
#define RAMP_STEP      25
#define RAMP_DELAY     8

#define BRAKE_MS       80    // short reverse pulse that stops the car
#define BACK_SMALL_MS  250   // small reverse when too close to pivot
#define TURN_90_MS     650   // calibrated by testing (change with CALIBRATE_MODE)
#define STEP_DEG       20    // rotation step while searching for a gap
#define MIN_GAP_STEPS  2     // open readings in a row needed to accept a gap
#define MAX_GAP_STEPS  4     // stop in the middle of very wide openings
#define FLIP_TURN      0     // set to 1 if it turns away from the open side
#define CALIBRATE_MODE 0     // 1 = repeat a 90 degree turn to calibrate

// ===== SERVO SETTINGS =====
#define CENTER_ANGLE   100
#define SERVO_STEP     5     // degrees per step
#define SERVO_STEP_MS  14    // ms per step (bigger = slower sweep)
#define SERVO_ARRIVE_MS 90   // wait after arriving so it stops shaking
// Scan order: right ... left (stays away from the end stops)
const int SCAN_ANGLES[4] = {40, 70, 130, 160};

// ===== MOTORS =====
AF_DCMotor m1(1);  // front-left
AF_DCMotor m2(2);  // rear-left
AF_DCMotor m3(3);  // rear-right
AF_DCMotor m4(4);  // front-right

Servo myservo;
int servoPos = CENTER_ANGLE;

int readings[3] = {200, 200, 200};
int rIdx = 0;
int lastValid = 200;
int lostCount = 0;
int curSpeed = 0;
bool strictMode = false;      // true while searching: no echo = unknown
bool lastTurnLeft = false;
bool bothBlocked = false;     // set by chooseSide()

void setup() {
  Serial.begin(9600);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  myservo.attach(10);              // SER1 (use 9 for SER2)
  myservo.write(CENTER_ANGLE);
  servoPos = CENTER_ANGLE;
  delay(500);
  stopAll();

  // Startup wiggle: shows the servo is working
  moveServoTo(CENTER_ANGLE - 40);
  moveServoTo(CENTER_ANGLE + 40);
  moveServoTo(CENTER_ANGLE);

  delay(1000);
  getFreshDistance();
}

void loop() {
  if (CALIBRATE_MODE) {
    pivotMs(TURN_90_MS, false);
    delay(2000);
    return;
  }

  int d = getDistance();
  Serial.print("Front: ");
  Serial.println(d);

  if (d <= STOP_DIST) {
    avoidObstacle();
  }
  else if (d <= SLOW_DIST) {
    moveForward(SLOW_SPEED);
  }
  else {
    moveForward(FAST_SPEED);
  }

  delay(30);
}

// ===== SMOOTH SERVO MOVE =====
void moveServoTo(int target) {
  while (servoPos != target) {
    if (servoPos < target) servoPos = min(servoPos + SERVO_STEP, target);
    else                   servoPos = max(servoPos - SERVO_STEP, target);
    myservo.write(servoPos);
    delay(SERVO_STEP_MS);
  }
  delay(SERVO_ARRIVE_MS);
}

// ===== AVOID: BRAKE, CHOOSE SIDE, TURN =====
void avoidObstacle() {
  strictMode = true;

  // 1. Brake: stop, then a short reverse pulse
  stopAll();
  delay(40);
  moveBackward(BRAKE_SPEED);
  delay(BRAKE_MS);
  stopAll();
  delay(150);

  // 2. Reverse a little only if too close to pivot safely
  if (getFreshDistance() < TOO_CLOSE) {
    moveBackward(BACK_SPEED);
    delay(BACK_SMALL_MS);
    stopAll();
    delay(150);
  }

  // 3. Scan both sides to choose which way to rotate
  bool toLeft = chooseSide();

  // 4. Turn
  if (bothBlocked) {
    // obstacles on both sides: full 180 degree turn
    Serial.println("Both sides blocked: turning 180 deg");
    pivotMs((long)180 * TURN_90_MS / 90, toLeft);
    if (!isFrontClear()) rotateUntilClear(toLeft);
  }
  else {
    rotateUntilClear(toLeft);
  }

  // 5. Fresh readings for normal driving
  strictMode = false;
  getFreshDistance();
}

// Scan 4 angles and return true if the left side has more room
bool chooseSide() {
  int d[4];
  for (int i = 0; i < 4; i++) {
    moveServoTo(SCAN_ANGLES[i]);
    d[i] = scanAverage();
  }
  moveServoTo(CENTER_ANGLE);

  int rightScore = (d[0] + d[1]) / 2;
  int leftScore  = (d[2] + d[3]) / 2;
  Serial.print("Right: ");  Serial.print(rightScore);
  Serial.print("  Left: "); Serial.println(leftScore);

  bothBlocked = (leftScore < CLEAR_DIST && rightScore < CLEAR_DIST);

  bool toLeft;
  if (abs(leftScore - rightScore) < TIE_MARGIN) toLeft = lastTurnLeft;
  else toLeft = (leftScore > rightScore);
  lastTurnLeft = toLeft;
  return toLeft;
}

// Front must be open in two fresh readings
bool isFrontClear() {
  if (getFreshDistance() < OPEN_DIST) return false;
  delay(60);
  return (getFreshDistance() >= OPEN_DIST);
}

// Turn in small steps, find an opening at least MIN_GAP_STEPS wide,
// then stop in the middle of it
void rotateUntilClear(bool toLeft) {
  int bestDist = 0;
  int bestAngle = 0;
  int turned = 0;
  int run = 0;                         // open readings in a row

  while (turned < 360) {
    pivotMs((long)STEP_DEG * TURN_90_MS / 90, toLeft);
    turned += STEP_DEG;

    int d = getFreshDistance();
    Serial.print("Turned ");  Serial.print(turned);
    Serial.print(" deg, front: "); Serial.println(d);

    if (d > bestDist) { bestDist = d; bestAngle = turned; }

    if (d >= OPEN_DIST) {
      run++;
      if (run >= MAX_GAP_STEPS) {      // very wide opening: stop in its middle
        centreInGap(run, false, toLeft);
        return;
      }
    }
    else {
      if (run >= MIN_GAP_STEPS) {      // opening ended: go back to its middle
        centreInGap(run, true, toLeft);
        return;
      }
      run = 0;
    }
  }

  // Full circle and no wide enough gap: face the roomiest direction seen
  Serial.println("No clear gap: facing the best direction");
  if (bestAngle <= 180) pivotMs((long)bestAngle * TURN_90_MS / 90, toLeft);
  else                  pivotMs((long)(360 - bestAngle) * TURN_90_MS / 90, !toLeft);

  if (bestDist < STOP_DIST) {          // trapped: wait, then try again
    stopAll();
    delay(2500);
  }
}

// Turn back so the robot faces the middle of the gap it found
void centreInGap(int run, bool endedBlocked, bool toLeft) {
  int backDeg;
  if (endedBlocked) backDeg = (run + 1) * STEP_DEG / 2;   // one step past the gap
  else              backDeg = (run - 1) * STEP_DEG / 2;   // stopped inside the gap

  if (backDeg > 0) pivotMs((long)backDeg * TURN_90_MS / 90, !toLeft);
  Serial.println("Gap centred");
  getFreshDistance();
}

// ===== DISTANCE =====
int pingOnce() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long us = pulseIn(ECHO_PIN, HIGH, 25000);   // about 4 m max
  int cm = (int)(us * 0.034 / 2);

  if (us == 0) {                              // echo lost
    lostCount++;
    if (strictMode) return LOST_VALUE;        // searching: unknown = not open
    if (lastValid <= SLOW_DIST) return STOP_DIST;  // vanished while close: obstacle
    if (lostCount <= 2) return lastValid;     // short dropout: keep last value
    lastValid = 200;
    return 200;
  }

  lostCount = 0;
  if (cm < MIN_VALID) return lastValid;       // noise: keep last value
  lastValid = cm;
  return cm;
}

// One new ping per call, returns the middle of the last 3 readings
int getDistance() {
  readings[rIdx] = pingOnce();
  rIdx = (rIdx + 1) % 3;

  int a = readings[0], b = readings[1], c = readings[2];
  if ((a >= b && a <= c) || (a <= b && a >= c)) return a;
  if ((b >= a && b <= c) || (b <= a && b >= c)) return b;
  return c;
}

// 3 brand-new readings (after the servo moves or the robot turns)
int getFreshDistance() {
  lastValid = 200;
  lostCount = 0;
  int d = 200;
  for (int i = 0; i < 3; i++) {
    d = getDistance();
    delay(35);
  }
  return d;
}

// Average of 3 pings, with far readings capped
int scanAverage() {
  lastValid = 200;
  lostCount = 0;
  int sum = 0;
  for (int i = 0; i < 3; i++) {
    int v = pingOnce();
    if (v > FAR_CAP) v = FAR_CAP;
    sum += v;
    delay(35);
  }
  return sum / 3;
}

// ===== MOTOR HELPERS =====
void setSpeed(int s) {
  m1.setSpeed(s); m2.setSpeed(s);
  m3.setSpeed(s); m4.setSpeed(s);
}

void rampTo(int target) {
  while (curSpeed != target) {
    if (curSpeed < target) curSpeed = min(curSpeed + RAMP_STEP, target);
    else                   curSpeed = max(curSpeed - RAMP_STEP, target);
    setSpeed(curSpeed);
    delay(RAMP_DELAY);
  }
}

void moveForward(int spd) {
  m1.run(FORWARD); m2.run(FORWARD);
  m3.run(FORWARD); m4.run(FORWARD);
  rampTo(spd);
}

void moveBackward(int spd) {
  m1.run(BACKWARD); m2.run(BACKWARD);
  m3.run(BACKWARD); m4.run(BACKWARD);
  rampTo(spd);
}

// Pivot on the spot for a set time, then stop
void pivotMs(long ms, bool toLeft) {
  if (FLIP_TURN) toLeft = !toLeft;
  if (toLeft) {
    m1.run(BACKWARD); m2.run(BACKWARD);
    m3.run(FORWARD);  m4.run(FORWARD);
  } else {
    m1.run(FORWARD);  m2.run(FORWARD);
    m3.run(BACKWARD); m4.run(BACKWARD);
  }
  curSpeed = 130;  setSpeed(130);          // soft start
  delay(15);
  curSpeed = TURN_SPEED;  setSpeed(TURN_SPEED);
  delay(ms);
  stopAll();
  delay(60);
}

void stopAll() {
  curSpeed = 0;
  setSpeed(0);
  m1.run(RELEASE); m2.run(RELEASE);
  m3.run(RELEASE); m4.run(RELEASE);
}
