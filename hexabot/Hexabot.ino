/*
  Hexabot – Autonomous cleaning robot (ESP32 + L298N + MPU6050 + 5x HC-SR04)
  - Starts moving forward on power-up
  - Uses U1/U2 front sensors for approach/stop
  - Chooses turn based on U3 (left) and U4 (right) availability; if both open, turns toward the least side distance
  - Uses MPU6050 (MPU6050.h) yaw integration for reliable 90° turns
  - Follows wall to nearest corner, then begins boustrophedon (lawnmower) coverage
  - While sweeping, avoids intermediate obstacles and resumes sweep

  Naming (as requested):
    Wheels:  W1 = right wheel (Motor B), W2 = left wheel (Motor A)
    Ultrasonic sensors:
      U1 = front-left, U2 = front-right, U3 = left side, U4 = right side, U5 = back

  IMPORTANT:
  - Designed to compile on ESP32 Arduino core with analogWrite() (no ledcSetup used here directly)
  - Uses the library header "MPU6050.h" (e.g., i2cdevlib). Install I2Cdevlib (I2Cdev + MPU6050) or any lib that provides MPU6050.h with getRotation().
*/

#include <Arduino.h>
#include <Wire.h>
#include "MPU6050.h"   // I2Cdevlib style header

/************ Pin mapping ************/
// Left motor (W2) = Motor A
const int ENA = 25;    // PWM for left motor W2
const int IN1 = 26;
const int IN2 = 27;

// Right motor (W1) = Motor B
const int ENB = 13;    // PWM for right motor W1
const int IN3 = 14;
const int IN4 = 12;

// Ultrasonic sensor pins
// U1 = front-left
const int U1_TRIG = 15;   // TRIG
const int U1_ECHO = 32;   // ECHO
// U2 = front-right
const int U2_TRIG = 2;    // TRIG
const int U2_ECHO = 18;   // ECHO
// U3 = left side (TX2 GPIO17 as digital IO)
const int U3_TRIG = 17;   // TRIG
const int U3_ECHO = 19;   // ECHO
// U4 = right side
const int U4_TRIG = 4;    // TRIG
const int U4_ECHO = 23;   // ECHO
// U5 = back (RX2 GPIO16 as digital IO)
const int U5_TRIG = 16;   // TRIG
const int U5_ECHO = 33;   // ECHO

// MPU6050 (I²C)
#define SDA_PIN 21
#define SCL_PIN 22

/************ Constants ************/
// Speed (0..255) – keep slow for cleaning
const int BASE_SPEED      = 140;   // forward cruising speed
const int SLOW_SPEED      = 120;   // approach speed
const int TURN_SPEED      = 130;   // in-place turn speed
const int BACK_SPEED      = 120;   // reverse speed
const int NUDGE_SPEED     = 110;   // tiny moves

// Distances (cm)
const float FRONT_APPROACH_CM = 35.0; // begin slowing
const float FRONT_STOP_CM     = 18.0; // stop/turn trigger
const float TURN_CLEAR_CM     = 26.0; // minimum to start a 90° turn without backing up
const float SIDE_TURN_CLEAR_CM= 20.0; // consider side open if >= this
const float SIDE_WALL_TARGET  = 14.0; // desired clearance when wall-following
const float CORNER_SIDE_CM    = 16.0; // side threshold to detect corner
const float OBST_TEMP_CM      = 22.0; // obstacle during sweep
const float BACK_STOP_CM      = 15.0; // stop when backing if obstacle at U5

// Boustrophedon
const float LANE_STRIDE_CM    = 28.0; // default lane offset (similar to robot width)
const uint32_t LANE_SHIFT_TIMEOUT_MS = 2400; // time fallback for shifting one lane

// Timing
const uint32_t SENSOR_PERIOD_MS = 50;   // sensor update cadence
const uint32_t AVOID_TIMEOUT_MS = 6000; // give up avoidance after this

// IMU/gyro
const float GYRO_SENS_250 = 131.0f; // LSB per deg/s for FS=250
const float TURN_TOL_DEG  = 3.0f;   // acceptable error for 90° turns

/************ Globals ************/
// IMU
MPU6050 mpu;
int16_t gRawX = 0, gRawY = 0, gRawZ = 0;
long gyroOffsetZ = 0;     // raw units
unsigned long imuLastMicros = 0;
volatile float yawDeg = 0.0f; // integrated yaw

// Sensor readings (cm)
volatile float dU1 = 400.0f, dU2 = 400.0f, dU3 = 400.0f, dU4 = 400.0f, dU5 = 400.0f;
volatile float dFront = 400.0f, dLeft = 400.0f, dRight = 400.0f, dBack = 400.0f;

// State machine
enum class Side { LEFT, RIGHT };
enum class Mode { EXPLORE, DECIDE_TURN, FOLLOW_WALL_TO_CORNER, START_SWEEP, SWEEP_FORWARD, SWEEP_TURN1, SWEEP_SHIFT, SWEEP_TURN2, AVOID_OBSTACLE };
Mode mode = Mode::EXPLORE;
Side wallSide = Side::LEFT;      // side we are following when hugging a wall
bool sweepingVertical = true;     // start with vertical lanes
bool sweepTurnLeftFirst = true;   // for alternating U-turn direction
uint32_t modeEnteredAt = 0;

/************ Utilities ************/
static inline float clampf(float v, float lo, float hi){ return (v<lo)?lo:((v>hi)?hi:v); }
static inline float angNorm(float a){ // normalize to (-180, 180]
  while(a<=-180.0f) a += 360.0f; while(a>180.0f) a -= 360.0f; return a;
}

/************ Motor control (L298N) ************/
void setLeftMotor(int pwm){
  int magnitude = abs(pwm);
  magnitude = constrain(magnitude, 0, 255);
  if(pwm >= 0){ digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW); }
  else        { digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH); }
  analogWrite(ENA, magnitude);
}

void setRightMotor(int pwm){
  int magnitude = abs(pwm);
  magnitude = constrain(magnitude, 0, 255);
  if(pwm >= 0){ digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW); }
  else        { digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH); }
  analogWrite(ENB, magnitude);
}

void drive(int leftPWM, int rightPWM){ setLeftMotor(leftPWM); setRightMotor(rightPWM); }
void forward(int pwm){ drive(pwm, pwm); }
void backward(int pwm){ drive(-pwm, -pwm); }
void turnLeftInPlace(int pwm){ drive(-pwm, pwm); }
void turnRightInPlace(int pwm){ drive(pwm, -pwm); }
void brake(){ drive(0,0); }

/************ Ultrasonic helpers ************/
float readUltrasonicOnce(int trig, int echo){
  digitalWrite(trig, LOW); delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10);
  digitalWrite(trig, LOW);
  unsigned long dur = pulseIn(echo, HIGH, 30000UL); // 30 ms timeout ~ 5 m
  if(dur == 0) return 400.0f; // out of range
  float cm = (dur * 0.0343f) * 0.5f; // speed of sound 343 m/s
  if(cm < 1.5f) cm = 1.5f; // clamp noise
  return cm;
}

float readUltrasonicMedian3(int trig, int echo){
  float a = readUltrasonicOnce(trig, echo);
  float b = readUltrasonicOnce(trig, echo);
  float c = readUltrasonicOnce(trig, echo);
  // median of 3
  float lo = min(a, min(b,c));
  float hi = max(a, max(b,c));
  return a + b + c - lo - hi;
}

void updateSensors(){
  static uint32_t last = 0; uint32_t now = millis();
  if(now - last < SENSOR_PERIOD_MS) return; last = now;

  dU1 = readUltrasonicMedian3(U1_TRIG, U1_ECHO);
  dU2 = readUltrasonicMedian3(U2_TRIG, U2_ECHO);
  dU3 = readUltrasonicMedian3(U3_TRIG, U3_ECHO);
  dU4 = readUltrasonicMedian3(U4_TRIG, U4_ECHO);
  dU5 = readUltrasonicMedian3(U5_TRIG, U5_ECHO);

  dFront = min(dU1, dU2);
  dLeft  = dU3;
  dRight = dU4;
  dBack  = dU5;
}

/************ IMU (MPU6050.h via i2cdevlib) ************/
void imuBeginAndCalibrate(){
  Wire.begin(SDA_PIN, SCL_PIN);
  mpu.initialize();
  // Optional: set gyro FS to 250 dps for best resolution; if your lib does not expose this, it's okay
  #ifdef MPU6050_GYRO_FS_250
  mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_250);
  #endif

  delay(200);
  // Calibrate Z gyro offset while stationary
  const int N = 600;
  long sumZ = 0;
  for(int i=0;i<N;i++){
    mpu.getRotation(&gRawX, &gRawY, &gRawZ);
    sumZ += gRawZ;
    delay(3);
  }
  gyroOffsetZ = sumZ / N;
  imuLastMicros = micros();
  yawDeg = 0.0f;
}

void imuUpdate(){
  mpu.getRotation(&gRawX, &gRawY, &gRawZ);
  float gzDps = (float)(gRawZ - gyroOffsetZ) / GYRO_SENS_250;
  unsigned long now = micros();
  float dt = (now - imuLastMicros) * 1e-6f;
  imuLastMicros = now;
  yawDeg += gzDps * dt;
  yawDeg = angNorm(yawDeg);
}

bool turnByDegrees(float degrees, bool toLeft, uint32_t timeoutMs = 4000){
  // In-place 90° turn using yaw integration; returns true when completed
  float start = yawDeg; // use current value (assumes imuUpdate() running)
  float target = angNorm(start + (toLeft ? +degrees : -degrees));
  uint32_t t0 = millis();
  while(true){
    imuUpdate();
    float err = angNorm(target - yawDeg);
    float aerr = fabs(err);
    if(aerr <= TURN_TOL_DEG) break;
    // simple proportional turning speed modulation
    int pwm = TURN_SPEED + (int)clampf(aerr * 0.8f, 0, 60);
    if(toLeft) turnLeftInPlace(pwm); else turnRightInPlace(pwm);
    updateSensors(); // also keep sensing while turning
    if(millis() - t0 > timeoutMs) break; // safety
    delay(5);
  }
  brake();
  delay(120);
  return true;
}

/************ High-level behaviors ************/
void goForwardCruise(){
  if(dFront < FRONT_APPROACH_CM) forward(SLOW_SPEED);
  else forward(BASE_SPEED);
}

void ensureTurnSpace(){
  // Back up gently if too close to front obstacle to turn safely
  uint32_t t0 = millis();
  while(dFront < TURN_CLEAR_CM){
    if(dBack <= BACK_STOP_CM) break; // avoid hitting back obstacle
    backward(BACK_SPEED);
    updateSensors();
    imuUpdate();
    if(millis() - t0 > 900) break; // brief backup only
    delay(10);
  }
  brake();
  delay(80);
}

Side chooseTurnSide(){
  bool leftOpen  = dLeft  >= SIDE_TURN_CLEAR_CM;
  bool rightOpen = dRight >= SIDE_TURN_CLEAR_CM;
  if(leftOpen && !rightOpen) return Side::LEFT;
  if(!leftOpen && rightOpen) return Side::RIGHT;
  if(leftOpen && rightOpen){
    // Both open – turn toward the smaller side distance (reach a wall sooner)
    return (dLeft <= dRight) ? Side::LEFT : Side::RIGHT;
  }
  // Neither clearly open; prefer the side with slightly more room
  return (dLeft >= dRight) ? Side::LEFT : Side::RIGHT;
}

void wallFollowStep(){
  // P-control to track SIDE_WALL_TARGET on the chosen wall side while moving forward
  const float kP = 6.0f; // tune
  float side = (wallSide == Side::LEFT) ? dLeft : dRight;
  float err = clampf(side - SIDE_WALL_TARGET, -20.0f, 20.0f);
  int delta = (int)(kP * err); // positive if too far from wall
  int l = BASE_SPEED, r = BASE_SPEED;
  if(wallSide == Side::LEFT){ l -= delta; r += delta; }
  else                      { l += delta; r -= delta; }
  l = constrain(l, 90, 200); r = constrain(r, 90, 200);
  if(dFront < FRONT_APPROACH_CM){ l = min(l, SLOW_SPEED); r = min(r, SLOW_SPEED); }
  drive(l, r);
}

bool cornerDetected(){
  bool frontBlocked = (dFront <= FRONT_STOP_CM);
  bool sideBlocked  = (wallSide == Side::LEFT) ? (dLeft <= CORNER_SIDE_CM) : (dRight <= CORNER_SIDE_CM);
  return frontBlocked && sideBlocked;
}

/************ Boustrophedon sweeping ************/
// A simple two-turn lane change: turn 90, go straight lane stride, turn 90 back.
// We use time-based fallback plus ultrasonic sanity; without odometry this is approximate but robust.

void enterMode(Mode m){ mode = m; modeEnteredAt = millis(); }

void startSweepFromCorner(){
  // At a corner, face along the free direction already (we turned to the open side).
  enterMode(Mode::SWEEP_FORWARD);
}

void sweepForwardStep(){
  // go forward until we hit something in front; use slight wall following if a wall is present on one side
  bool haveLeft  = dLeft  < 120.0f;
  bool haveRight = dRight < 120.0f;
  if(haveLeft ^ haveRight){
    wallSide = haveLeft ? Side::LEFT : Side::RIGHT;
    wallFollowStep();
  }else{
    goForwardCruise();
  }
  if(dFront <= OBST_TEMP_CM){
    brake(); delay(80);
    enterMode(Mode::SWEEP_TURN1);
  }
}

void sweepTurn1(){
  // Alternate U-turn direction each lane so we get a lawnmower pattern
  bool leftTurn = sweepTurnLeftFirst; sweepTurnLeftFirst = !sweepTurnLeftFirst;
  ensureTurnSpace();
  turnByDegrees(90.0f, leftTurn);
  enterMode(Mode::SWEEP_SHIFT);
}

void sweepShiftLane(){
  // Move one lane stride, then turn back 90° to align with next lane
  uint32_t now = millis();
  // Prefer running until front is reasonably clear again if we just aligned with a perpendicular corridor
  forward(SLOW_SPEED);
  if(now - modeEnteredAt > LANE_SHIFT_TIMEOUT_MS || dFront > (LANE_STRIDE_CM * 0.9f)){
    brake(); delay(80);
    // turn back opposite of previous
    bool lastTurnWasLeft = !sweepTurnLeftFirst; // because we flipped earlier
    bool turnBackLeft = !lastTurnWasLeft; // opposite direction
    turnByDegrees(90.0f, turnBackLeft);
    enterMode(Mode::SWEEP_TURN2);
  }
}

void sweepTurn2Align(){
  // After the second 90° we should be aligned with the new lane; start forward again
  enterMode(Mode::SWEEP_FORWARD);
}

/************ Setup & Main loop ************/
void setup(){
  // Pin modes
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);

  pinMode(U1_TRIG, OUTPUT); pinMode(U1_ECHO, INPUT);
  pinMode(U2_TRIG, OUTPUT); pinMode(U2_ECHO, INPUT);
  pinMode(U3_TRIG, OUTPUT); pinMode(U3_ECHO, INPUT);
  pinMode(U4_TRIG, OUTPUT); pinMode(U4_ECHO, INPUT);
  pinMode(U5_TRIG, OUTPUT); pinMode(U5_ECHO, INPUT);

  digitalWrite(U1_TRIG, LOW); digitalWrite(U2_TRIG, LOW);
  digitalWrite(U3_TRIG, LOW); digitalWrite(U4_TRIG, LOW); digitalWrite(U5_TRIG, LOW);

  imuBeginAndCalibrate();

  // Immediately begin moving forward as soon as power is applied
  updateSensors();
  forward(BASE_SPEED);
  enterMode(Mode::EXPLORE);
}

void loop(){
  imuUpdate();
  updateSensors();

  switch(mode){
    case Mode::EXPLORE: {
      // Drive forward until something blocks front
      goForwardCruise();
      if(dFront <= FRONT_STOP_CM){
        brake(); delay(80);
        enterMode(Mode::DECIDE_TURN);
      }
      break;
    }
    case Mode::DECIDE_TURN: {
      ensureTurnSpace();
      Side turnSide = chooseTurnSide();
      bool toLeft = (turnSide == Side::LEFT);
      turnByDegrees(90.0f, toLeft);
      wallSide = turnSide; // the blocking wall is now on the same side we turned toward
      enterMode(Mode::FOLLOW_WALL_TO_CORNER);
      break;
    }
    case Mode::FOLLOW_WALL_TO_CORNER: {
      wallFollowStep();
      if(cornerDetected()){
        brake(); delay(100);
        // Turn toward the open side at the corner (opposite the current wall side)
        bool toLeft = (wallSide == Side::RIGHT); // if following right wall, free side is left
        turnByDegrees(90.0f, toLeft);
        // At this point we are at a corner and oriented along the open corridor; begin sweeping
        startSweepFromCorner();
      }
      break;
    }
    case Mode::START_SWEEP: {
      startSweepFromCorner();
      break;
    }
    case Mode::SWEEP_FORWARD: {
      sweepForwardStep();
      break;
    }
    case Mode::SWEEP_TURN1: {
      sweepTurn1();
      break;
    }
    case Mode::SWEEP_SHIFT: {
      sweepShiftLane();
      break;
    }
    case Mode::SWEEP_TURN2: {
      sweepTurn2Align();
      break;
    }
    case Mode::AVOID_OBSTACLE: {
      // Temporary obstacle avoidance while sweeping – simple wall-follow detour
      // If we ever enter, follow the side with more free space until front is clear again
      Side s = (dLeft > dRight) ? Side::LEFT : Side::RIGHT;
      wallSide = s;
      uint32_t t0 = modeEnteredAt;
      while(millis() - t0 < AVOID_TIMEOUT_MS){
        imuUpdate(); updateSensors();
        wallFollowStep();
        if(dFront > FRONT_APPROACH_CM) break;
        delay(5);
      }
      enterMode(Mode::SWEEP_FORWARD);
      break;
    }
  }

  // Opportunistic obstacle avoidance during sweep
  if(mode == Mode::SWEEP_FORWARD && dFront <= OBST_TEMP_CM){
    brake(); delay(60);
    enterMode(Mode::AVOID_OBSTACLE);
  }
}
