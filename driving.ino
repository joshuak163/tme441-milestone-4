#include <Arduino.h>

// Wheel specifications
const float WHEEL_RADIUS = 4.0;
const float ENCODER_PPR = 1632.67;
const float PI_VAL = 3.14159265;

float wheelCircumference = 2 * PI_VAL * WHEEL_RADIUS;
float ticksPerUnitLength = ENCODER_PPR / wheelCircumference;

// Calculate motor speed based on distance traveled
int getSpeed(long progress, long remaining) {

  const int MIN_SPEED = 50;
  const int MAX_SPEED = 2000;

  const long RAMP_DISTANCE = 800;

  // Acceleration
  float accelFactor = (float)progress / RAMP_DISTANCE;

  if (accelFactor > 1.0) {
    accelFactor = 1.0;
  }

  // Deceleration
  float decelFactor = (float)remaining / RAMP_DISTANCE;

  if (decelFactor > 1.0) {
    decelFactor = 1.0;
  }

  // Use the smaller factor
  float factor = (accelFactor < decelFactor) ?
                 accelFactor : decelFactor;

  int speed = MIN_SPEED +
              (int)(factor * (MAX_SPEED - MIN_SPEED));

  return speed;
}


// Drive forward or backward a specified distance in cm

bool driveDistance(float length) {

  float radians = robot_pose.theta;

  float targetX = robot_pose.x + length * cos(radians);
  float targetY = robot_pose.y + length * sin(radians);

  if (!insideArena(targetX, targetY)) {
    Serial.println("ARENA BOUNDARY: Movement blocked!");
    return false;
  }

  resetPID();

  int dir = (length >= 0) ? 1 : -1;

  long target = round(fabs(length) * ticksPerUnitLength);

  long startL = enc_l.read();
  long startR = enc_r.read();

  Serial.print("Target ticks: ");
  Serial.println(target);

  unsigned long startTime = millis();
  const unsigned long TIMEOUT = 10000;
  bool targetReached = false;

  while (true) {

    long L = abs(enc_l.read() - startL);
    long R = abs(enc_r.read() - startR);

    long progress = (L + R) / 2;
    long remaining = target - progress;

    if (remaining <= 0) {
      Serial.println("TARGET REACHED!");
      targetReached = true;
      break;
    }

    if (millis() - startTime >= TIMEOUT) {
      Serial.println("DRIVE DISTANCE TIMEOUT!");
      break;
    }

    int speed = getSpeed(progress, remaining);
    updatePID(dir * speed, dir * speed, false);
  }

  motorHalt(LMOTOR);
  motorHalt(RMOTOR);

  return targetReached;
}



// Rotate the robot by a specified angle
void rotateCCW(int angle) {
  resetPID();
  float wheelBase = 18.25;
  long target = PI_VAL * wheelBase * abs(angle) / 360.0 * ticksPerUnitLength;

  long startL = enc_l.read();
  long startR = enc_r.read();

  int dir = (angle >= 0) ? 1 : -1;

  unsigned long startTime = millis();
  const unsigned long TIMEOUT = 5000;

  while (true) {
    if (millis() - startTime >= TIMEOUT) {
      Serial.println("ROTATION TIMEOUT!");
      break;
    }

    long L = abs(enc_l.read() - startL);
    long R = abs(enc_r.read() - startR);

    long progress = (L + R) / 2;
    long remaining = target - progress;

    // Stop when target angle is reached
    if (remaining <= 0) {
      break;
    }

    int speed = getSpeed(progress, remaining);

    updatePID(-dir * speed, dir * speed, false);
  }

  motorHalt(LMOTOR);
  motorHalt(RMOTOR);
}

bool returnToOrigin() {

  Serial.println("Re-localizing using navigation tags 1-3...");

  stopMotors();

  // Determine the robot's actual current position and heading
  if (!localizeRobot()) {
    Serial.println("Localization failed!");
    stopMotors();
    return false;
  }

  Serial.println("Localization successful!");

  Serial.print("Current X: ");
  Serial.println(robot_pose.x);

  Serial.print("Current Y: ");
  Serial.println(robot_pose.y);

  // Navigate to the actual arena origin
  Serial.println("Navigating to (0,0)...");

  bool success = coordinateGo(0.0, 0.0);

  stopMotors();

  if (success) {
    Serial.println("Successfully reached origin (0,0)!");
  } else {
    Serial.println("Failed to reach origin!");
  }

  return success;
}


bool returnToStart() {

  if (!startPositionSaved) {
    Serial.println("Starting position not saved!");
    return false;
  }

  Serial.println("Re-localizing before returning to start...");

  stopMotors();

  if (!localizeRobot()) {
    Serial.println("Could not determine current position!");
    return false;
  }

  Serial.println("Current position corrected.");

  Serial.print("X: ");
  Serial.println(robot_pose.x, 2);

  Serial.print("Y: ");
  Serial.println(robot_pose.y, 2);

  // Navigate to original starting coordinates
  Serial.println("Returning to saved starting coordinates...");

  if (!coordinateGo(startX, startY)) {
    Serial.println("Failed to reach starting coordinates!");
    stopMotors();
    return false;
  }

  // Restore original starting heading
  float headingDifference = startTheta - robot_pose.theta;

  while (headingDifference > PI) {
    headingDifference -= 2 * PI;
  }

  while (headingDifference < -PI) {
    headingDifference += 2 * PI;
  }

  int turnAngle = round(headingDifference * 180.0f / PI);

  if (turnAngle != 0) {
    rotateCCW(turnAngle);
  }

  stopMotors();

  Serial.println("Returned to starting position!");

  return true;
}

