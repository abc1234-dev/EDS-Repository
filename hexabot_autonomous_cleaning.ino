/*
 * HEXABOT - Autonomous Room Cleaning Robot
 * 
 * This code implements autonomous navigation with boustrophedon coverage pattern
 * for complete room cleaning.
 * 
 * Hardware:
 * - ESP32 WROOM
 * - L298N Motor Driver
 * - MPU-6050 IMU
 * - 5x HC-SR04 Ultrasonic Sensors
 */

#include <Wire.h>
#include <MPU6050.h>

// ==================== PIN DEFINITIONS ====================

// Motor control pins
const int ENA = 25;    // PWM for left motor W2 (Motor A)
const int IN1 = 26;
const int IN2 = 27;

const int ENB = 13;    // PWM for right motor W1 (Motor B)
const int IN3 = 14;
const int IN4 = 12;

// Ultrasonic sensor pins
const int U1_TRIG = 15;   // front-left ultrasonic TRIG
const int U1_ECHO = 32;   // front-left ultrasonic ECHO

const int U2_TRIG = 2;    // front-right ultrasonic TRIG
const int U2_ECHO = 18;   // front-right ultrasonic ECHO

const int U3_TRIG = 17;   // left-side ultrasonic TRIG (TX2/GPIO 17)
const int U3_ECHO = 19;   // left-side ultrasonic ECHO

const int U4_TRIG = 4;    // right-side ultrasonic TRIG
const int U4_ECHO = 23;   // right-side ultrasonic ECHO

const int U5_TRIG = 16;   // back-side ultrasonic TRIG (RX2/GPIO 16)
const int U5_ECHO = 33;   // back-side ultrasonic ECHO

// MPU6050 (I²C)
#define SDA_PIN 21
#define SCL_PIN 22

// ==================== CONSTANTS ====================

// Distance thresholds (in cm)
const float OBSTACLE_DETECT_DIST = 25.0;     // Distance to detect obstacle ahead
const float APPROACH_DIST = 12.0;            // Distance to approach before turning
const float TURN_CLEARANCE = 20.0;           // Minimum clearance needed to turn
const float SIDE_FOLLOW_DIST = 15.0;         // Distance to maintain from side wall
const float CORNER_DETECT_DIST = 20.0;       // Distance to detect corner
const float STRIPE_WIDTH = 25.0;             // Width of cleaning stripe in cm

// Motor speeds (0-255)
const int MOTOR_SPEED_NORMAL = 120;          // Normal driving speed (slow for cleaning)
const int MOTOR_SPEED_TURN = 100;            // Turning speed

// Timing constants
const unsigned long SENSOR_READ_INTERVAL = 50;  // ms between sensor reads

// ==================== GLOBAL VARIABLES ====================

MPU6050 mpu;

// Robot state
enum RobotState {
  STATE_INIT,
  STATE_FINDING_CORNER,
  STATE_BOUSTROPHEDON_VERTICAL,
  STATE_BOUSTROPHEDON_HORIZONTAL,
  STATE_FINISHED
};

RobotState currentState = STATE_INIT;

// Boustrophedon tracking
bool movingAlongWall = false;
int stripeCount = 0;
bool verticalCoverageComplete = false;
int cornerReachedCount = 0;

// Direction tracking
enum Direction {
  DIR_FORWARD,
  DIR_BACKWARD,
  DIR_LEFT,
  DIR_RIGHT
};

Direction currentDirection = DIR_FORWARD;
bool followingLeftWall = false;  // Which wall we're following

// MPU6050 calibration offsets
float yawOffset = 0;
float targetYaw = 0;

// ==================== SETUP ====================

void setup() {
  Serial.begin(115200);
  Serial.println("Hexabot Autonomous Cleaning Robot Starting...");
  
  // Initialize motor pins
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  
  // Initialize ultrasonic sensor pins
  pinMode(U1_TRIG, OUTPUT);
  pinMode(U1_ECHO, INPUT);
  pinMode(U2_TRIG, OUTPUT);
  pinMode(U2_ECHO, INPUT);
  pinMode(U3_TRIG, OUTPUT);
  pinMode(U3_ECHO, INPUT);
  pinMode(U4_TRIG, OUTPUT);
  pinMode(U4_ECHO, INPUT);
  pinMode(U5_TRIG, OUTPUT);
  pinMode(U5_ECHO, INPUT);
  
  // Initialize I2C for MPU6050
  Wire.begin(SDA_PIN, SCL_PIN);
  
  // Initialize MPU6050
  Serial.println("Initializing MPU6050...");
  mpu.initialize();
  
  if (mpu.testConnection()) {
    Serial.println("MPU6050 connection successful");
  } else {
    Serial.println("MPU6050 connection failed");
  }
  
  // Calibrate IMU
  delay(1000);
  calibrateIMU();
  
  Serial.println("Initialization complete. Starting navigation...");
  delay(500);
  
  // Start moving forward
  currentState = STATE_FINDING_CORNER;
}

// ==================== MAIN LOOP ====================

void loop() {
  switch (currentState) {
    case STATE_INIT:
      // Initialization complete in setup
      currentState = STATE_FINDING_CORNER;
      break;
      
    case STATE_FINDING_CORNER:
      findAndReachCorner();
      break;
      
    case STATE_BOUSTROPHEDON_VERTICAL:
      executeBoustrophedonPattern(true);  // Vertical stripes
      break;
      
    case STATE_BOUSTROPHEDON_HORIZONTAL:
      executeBoustrophedonPattern(false); // Horizontal stripes
      break;
      
    case STATE_FINISHED:
      stopMotors();
      Serial.println("Room cleaning complete!");
      delay(10000);
      break;
  }
  
  delay(10);  // Small delay for stability
}

// ==================== ULTRASONIC SENSOR FUNCTIONS ====================

float getDistance(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  
  long duration = pulseIn(echoPin, HIGH, 30000);  // Timeout 30ms
  
  if (duration == 0) {
    return 999;  // No echo received, assume far away
  }
  
  float distance = duration * 0.034 / 2;  // Speed of sound: 340 m/s
  return distance;
}

float getFrontLeftDistance() {
  return getDistance(U1_TRIG, U1_ECHO);
}

float getFrontRightDistance() {
  return getDistance(U2_TRIG, U2_ECHO);
}

float getLeftSideDistance() {
  return getDistance(U3_TRIG, U3_ECHO);
}

float getRightSideDistance() {
  return getDistance(U4_TRIG, U4_ECHO);
}

float getBackDistance() {
  return getDistance(U5_TRIG, U5_ECHO);
}

float getFrontDistance() {
  float left = getFrontLeftDistance();
  float right = getFrontRightDistance();
  return min(left, right);  // Return the minimum distance
}

bool isFrontBlocked(float threshold = OBSTACLE_DETECT_DIST) {
  float frontDist = getFrontDistance();
  return (frontDist < threshold);
}

bool isLeftBlocked(float threshold = CORNER_DETECT_DIST) {
  float leftDist = getLeftSideDistance();
  return (leftDist < threshold);
}

bool isRightBlocked(float threshold = CORNER_DETECT_DIST) {
  float rightDist = getRightSideDistance();
  return (rightDist < threshold);
}

bool isBackBlocked(float threshold = OBSTACLE_DETECT_DIST) {
  float backDist = getBackDistance();
  return (backDist < threshold);
}

bool isCornerDetected() {
  // Corner is detected when front AND one side are blocked
  bool frontBlocked = isFrontBlocked(CORNER_DETECT_DIST);
  bool leftBlocked = isLeftBlocked(CORNER_DETECT_DIST);
  bool rightBlocked = isRightBlocked(CORNER_DETECT_DIST);
  
  return frontBlocked && (leftBlocked || rightBlocked);
}

// ==================== MOTOR CONTROL FUNCTIONS ====================

void stopMotors() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
}

void moveForward(int speed = MOTOR_SPEED_NORMAL) {
  // Left motor (W2) forward
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  analogWrite(ENA, speed);
  
  // Right motor (W1) forward
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  analogWrite(ENB, speed);
}

void moveBackward(int speed = MOTOR_SPEED_NORMAL) {
  // Left motor (W2) backward
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  analogWrite(ENA, speed);
  
  // Right motor (W1) backward
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  analogWrite(ENB, speed);
}

void rotateLeft(int speed = MOTOR_SPEED_TURN) {
  // Left motor (W2) backward
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  analogWrite(ENA, speed);
  
  // Right motor (W1) forward
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  analogWrite(ENB, speed);
}

void rotateRight(int speed = MOTOR_SPEED_TURN) {
  // Left motor (W2) forward
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  analogWrite(ENA, speed);
  
  // Right motor (W1) backward
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  analogWrite(ENB, speed);
}

// ==================== IMU FUNCTIONS ====================

void calibrateIMU() {
  Serial.println("Calibrating IMU...");
  const int samples = 100;
  float yawSum = 0;
  
  for (int i = 0; i < samples; i++) {
    yawSum += getYaw();
    delay(10);
  }
  
  yawOffset = yawSum / samples;
  targetYaw = 0;
  Serial.print("IMU calibrated. Offset: ");
  Serial.println(yawOffset);
}

float getYaw() {
  int16_t gz;
  static float yaw = 0;
  static unsigned long lastTime = 0;
  
  unsigned long currentTime = millis();
  float dt = (currentTime - lastTime) / 1000.0;
  
  if (lastTime == 0) {
    lastTime = currentTime;
    return 0;
  }
  
  mpu.getRotation(NULL, NULL, &gz);
  
  // Convert to degrees per second and integrate
  float gyroZ = gz / 131.0;  // For default sensitivity
  yaw += gyroZ * dt;
  
  lastTime = currentTime;
  
  // Normalize to -180 to 180
  while (yaw > 180) yaw -= 360;
  while (yaw < -180) yaw += 360;
  
  return yaw;
}

void turn90Degrees(bool turnLeft) {
  Serial.print("Turning 90 degrees ");
  Serial.println(turnLeft ? "LEFT" : "RIGHT");
  
  // Reset yaw tracking
  float startYaw = getYaw();
  float targetAngle = turnLeft ? 90 : -90;
  float targetYawAbsolute = startYaw + targetAngle;
  
  // Normalize target
  while (targetYawAbsolute > 180) targetYawAbsolute -= 360;
  while (targetYawAbsolute < -180) targetYawAbsolute += 360;
  
  // Start turning
  if (turnLeft) {
    rotateLeft(MOTOR_SPEED_TURN);
  } else {
    rotateRight(MOTOR_SPEED_TURN);
  }
  
  // Turn until target angle reached
  float currentYaw;
  float angleDiff;
  
  do {
    currentYaw = getYaw();
    angleDiff = targetYawAbsolute - currentYaw;
    
    // Normalize angle difference
    while (angleDiff > 180) angleDiff -= 360;
    while (angleDiff < -180) angleDiff += 360;
    
    // Slow down as we approach target
    if (abs(angleDiff) < 10) {
      if (turnLeft) {
        rotateLeft(MOTOR_SPEED_TURN / 2);
      } else {
        rotateRight(MOTOR_SPEED_TURN / 2);
      }
    }
    
    delay(10);
  } while (abs(angleDiff) > 5);  // 5 degree tolerance
  
  stopMotors();
  delay(200);
  
  Serial.println("Turn complete");
}

// ==================== NAVIGATION FUNCTIONS ====================

void findAndReachCorner() {
  Serial.println("Finding corner...");
  
  // Move forward until obstacle detected
  while (!isFrontBlocked()) {
    moveForward();
    delay(SENSOR_READ_INTERVAL);
  }
  
  // Approach the obstacle
  while (getFrontDistance() > APPROACH_DIST && getFrontDistance() < OBSTACLE_DETECT_DIST) {
    moveForward(MOTOR_SPEED_NORMAL / 2);
    delay(SENSOR_READ_INTERVAL);
  }
  
  stopMotors();
  delay(200);
  
  // Check if we have clearance to turn
  if (getFrontDistance() < TURN_CLEARANCE) {
    Serial.println("Not enough clearance, backing up...");
    unsigned long backupStart = millis();
    while (millis() - backupStart < 1000) {  // Back up for 1 second
      if (isBackBlocked()) {
        break;
      }
      moveBackward();
      delay(SENSOR_READ_INTERVAL);
    }
    stopMotors();
    delay(200);
  }
  
  // Decide which way to turn based on side distances
  float leftDist = getLeftSideDistance();
  float rightDist = getRightSideDistance();
  
  bool turnLeft;
  
  // If both sides are clear, turn toward the closer wall
  if (leftDist > OBSTACLE_DETECT_DIST && rightDist > OBSTACLE_DETECT_DIST) {
    turnLeft = (leftDist < rightDist);
    followingLeftWall = !turnLeft;  // Follow the wall we turned toward
  }
  // If one side is blocked, turn toward the open side
  else if (leftDist < OBSTACLE_DETECT_DIST && rightDist >= OBSTACLE_DETECT_DIST) {
    turnLeft = false;  // Turn right (away from left obstacle)
    followingLeftWall = false;
  }
  else if (rightDist < OBSTACLE_DETECT_DIST && leftDist >= OBSTACLE_DETECT_DIST) {
    turnLeft = true;  // Turn left (away from right obstacle)
    followingLeftWall = true;
  }
  else {
    // Both blocked or similar distances - turn toward closer wall
    turnLeft = (leftDist < rightDist);
    followingLeftWall = !turnLeft;
  }
  
  Serial.print("Left: ");
  Serial.print(leftDist);
  Serial.print(" cm, Right: ");
  Serial.print(rightDist);
  Serial.print(" cm, Turning ");
  Serial.println(turnLeft ? "LEFT" : "RIGHT");
  
  turn90Degrees(turnLeft);
  
  // Move forward along the wall until corner is detected
  Serial.println("Moving to corner...");
  while (!isCornerDetected()) {
    // Follow the wall
    if (followingLeftWall) {
      followLeftWall();
    } else {
      followRightWall();
    }
    
    delay(SENSOR_READ_INTERVAL);
  }
  
  stopMotors();
  delay(200);
  
  Serial.println("Corner reached! Starting boustrophedon pattern...");
  cornerReachedCount = 1;
  
  // Turn away from the corner to start boustrophedon
  // Turn toward the open side
  if (isLeftBlocked()) {
    turn90Degrees(false);  // Turn right
  } else {
    turn90Degrees(true);   // Turn left
  }
  
  currentState = STATE_BOUSTROPHEDON_VERTICAL;
}

void followLeftWall() {
  float leftDist = getLeftSideDistance();
  
  // Check front first
  if (isFrontBlocked(APPROACH_DIST)) {
    stopMotors();
    return;
  }
  
  // Maintain distance from left wall
  if (leftDist < SIDE_FOLLOW_DIST - 3) {
    // Too close to left wall, adjust right
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, MOTOR_SPEED_NORMAL - 20);  // Slow left motor
    
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, MOTOR_SPEED_NORMAL);  // Normal right motor
  }
  else if (leftDist > SIDE_FOLLOW_DIST + 3) {
    // Too far from left wall, adjust left
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, MOTOR_SPEED_NORMAL);  // Normal left motor
    
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, MOTOR_SPEED_NORMAL - 20);  // Slow right motor
  }
  else {
    // Good distance, move straight
    moveForward();
  }
}

void followRightWall() {
  float rightDist = getRightSideDistance();
  
  // Check front first
  if (isFrontBlocked(APPROACH_DIST)) {
    stopMotors();
    return;
  }
  
  // Maintain distance from right wall
  if (rightDist < SIDE_FOLLOW_DIST - 3) {
    // Too close to right wall, adjust left
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, MOTOR_SPEED_NORMAL);  // Normal left motor
    
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, MOTOR_SPEED_NORMAL - 20);  // Slow right motor
  }
  else if (rightDist > SIDE_FOLLOW_DIST + 3) {
    // Too far from right wall, adjust right
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, MOTOR_SPEED_NORMAL - 20);  // Slow left motor
    
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, MOTOR_SPEED_NORMAL);  // Normal right motor
  }
  else {
    // Good distance, move straight
    moveForward();
  }
}

// ==================== BOUSTROPHEDON PATTERN ====================

void executeBoustrophedonPattern(bool verticalStripes) {
  Serial.print("Executing boustrophedon pattern - ");
  Serial.println(verticalStripes ? "VERTICAL" : "HORIZONTAL");
  
  // Move forward in straight line until obstacle or wall
  while (!isFrontBlocked(APPROACH_DIST)) {
    moveForward();
    delay(SENSOR_READ_INTERVAL);
  }
  
  stopMotors();
  delay(200);
  
  // We hit a wall/obstacle, need to move to next stripe
  // Check if we can move to the side (perpendicular to current direction)
  
  bool canMoveLeft = !isLeftBlocked(STRIPE_WIDTH);
  bool canMoveRight = !isRightBlocked(STRIPE_WIDTH);
  
  if (!canMoveLeft && !canMoveRight) {
    // Both sides blocked - we've finished this coverage pattern
    Serial.println("Stripe complete, both sides blocked");
    
    if (verticalStripes) {
      Serial.println("Vertical coverage complete, switching to horizontal");
      currentState = STATE_BOUSTROPHEDON_HORIZONTAL;
      
      // Find a corner again to start horizontal pattern
      // Turn around and reposition
      turn90Degrees(true);
      turn90Degrees(true);  // 180 degree turn
      
      delay(500);
    } else {
      Serial.println("Horizontal coverage complete, cleaning finished!");
      currentState = STATE_FINISHED;
    }
    return;
  }
  
  // Determine which side to shift to
  bool shiftLeft;
  
  if (canMoveLeft && !canMoveRight) {
    shiftLeft = true;
  } else if (canMoveRight && !canMoveLeft) {
    shiftLeft = false;
  } else {
    // Both sides available, alternate based on stripe count
    shiftLeft = (stripeCount % 2 == 0);
  }
  
  // Execute the shift maneuver
  Serial.print("Shifting to ");
  Serial.println(shiftLeft ? "LEFT" : "RIGHT");
  
  // Turn 90 degrees toward the side
  turn90Degrees(shiftLeft);
  
  // Move forward for one stripe width
  unsigned long moveStart = millis();
  unsigned long moveDuration = (STRIPE_WIDTH / (MOTOR_SPEED_NORMAL * 0.02)) * 1000;  // Estimate time
  
  while (millis() - moveStart < moveDuration) {
    if (shiftLeft) {
      if (isLeftBlocked(APPROACH_DIST)) break;
    } else {
      if (isRightBlocked(APPROACH_DIST)) break;
    }
    moveForward();
    delay(SENSOR_READ_INTERVAL);
  }
  
  stopMotors();
  delay(200);
  
  // Turn 90 degrees in the same direction (now facing opposite to original)
  turn90Degrees(shiftLeft);
  
  stripeCount++;
  
  // Check for corner (which means we should switch patterns)
  if (isCornerDetected()) {
    cornerReachedCount++;
    Serial.print("Corner reached! Count: ");
    Serial.println(cornerReachedCount);
    
    if (cornerReachedCount >= 3 && verticalStripes) {
      // After 3rd corner in vertical mode, switch to horizontal
      Serial.println("Switching to horizontal coverage");
      currentState = STATE_BOUSTROPHEDON_HORIZONTAL;
      stripeCount = 0;
      
      // Turn to start horizontal pattern
      turn90Degrees(true);
      return;
    }
  }
  
  // Continue with boustrophedon pattern
  delay(100);
}

// ==================== UTILITY FUNCTIONS ====================

void printSensorReadings() {
  Serial.print("Front: ");
  Serial.print(getFrontDistance());
  Serial.print(" | Left: ");
  Serial.print(getLeftSideDistance());
  Serial.print(" | Right: ");
  Serial.print(getRightSideDistance());
  Serial.print(" | Back: ");
  Serial.print(getBackDistance());
  Serial.print(" | Yaw: ");
  Serial.println(getYaw());
}
