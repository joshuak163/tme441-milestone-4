Stepper stm(2048, 31, 33, 30, 32);
int rotateServoCurrent = 180;
int clawServoCurrent = 180;

const int SERVO_STEP_DELAY = 5; // milliseconds per degree

bool homeStepper() {

  pinMode(STEPPER_ZERO_PIN, INPUT_PULLUP);

  // STEP 1: Raise the arm
  Serial.println("HOME 1: Raising arm...");

  stepperMotorAngle(-40);
  delay(500);

  // STEP 2: Reset servos
  Serial.println("HOME 2: Resetting servos...");

  rotateHandServo(170);
  clawHandServo(180);

  delay(1000);

  // STEP 3: Descend toward the limit switch
  Serial.println("HOME 3: Lowering arm...");

  stm.setSpeed(8);

  const long MAX_DOWN_STEPS = 4096;
  long movedSteps = 0;

  while (digitalRead(STEPPER_ZERO_PIN) == HIGH &&
         movedSteps < MAX_DOWN_STEPS) {

    stm.step(2);

    stepperPositionSteps += 2;
    movedSteps += 2;
  }

  delay(30);

  // STEP 4: Verify switch activation
  if (digitalRead(STEPPER_ZERO_PIN) != LOW) {
    Serial.println("HOME ERROR: Switch was not reached!");
    return false;
  }

  // Establish physical zero
  stepperPositionSteps = 0;

  Serial.println("HOME 4: LIMIT SWITCH PRESSED!");
  Serial.println("Arm successfully homed.");

  // Restore normal stepper speed
  stm.setSpeed(10);

  return true;
}


Servo rotateHandServoMotor;
Servo clawHandServoMotor;

void setupRobotActions() {
  rotateHandServoMotor.attach(2, 500, 2500);
clawHandServoMotor.attach(3, 500, 2500);

rotateServoCurrent = 180;
clawServoCurrent = 180;
}

bool rotateHandServo(int angle) {

  if (angle < 0 || angle > 180) {
    Serial.println("Invalid rotate servo angle.");
    return false;
  }

  moveServoSlow(rotateHandServoMotor, rotateServoCurrent, angle);
  return true;
}

bool clawHandServo(int angle) {

  if (angle < 0 || angle > 180) {
    Serial.println("Invalid claw servo angle.");
    return false;
  }

  moveServoSlow(clawHandServoMotor, clawServoCurrent, angle);
  return true;
}


bool stepperMotorAngle(int angle) {
  if (angle < -360 || angle > 360) {
    Serial.println("Stepper angle change must be between -360 and 360 degrees.");
    return false;
  }

  if (angle > 0) {
    angle /= 2;
  }

  stm.setSpeed(10);
  int steps = (int)((long)angle * STEPPER_STEPS_PER_REVOLUTION / 360L);
  stm.step(steps);
  stepperPositionSteps += steps;
  return true;
}

void returnStepperMotorToOriginalPosition() {

  int angleToReturn = -(stepperPositionSteps * 360L / STEPPER_STEPS_PER_REVOLUTION);

  stepperMotorAngle(2 * angleToReturn);

  stepperPositionSteps = 0;
}


void pickupBox() {

  rotateCCW(15);
  driveDistance(10);

  // Lower arm to pickup height
  stepperMotorAngle(60);
  delay(1000);

  // Grab box
  clawHandServo(130);
  delay(1000);

  // Raise arm with box so it does not obstruct the camera
  stepperMotorAngle(-60);
  delay(1000);
}

void rotateAndDropBox() {
  rotateHandServo(0);  // Rotate arm
  delay(1000);
  // driveToBoundary();
  stepperMotorAngle(60);  // Descend
  delay(1000);
  clawHandServo(180);  // Open claw
  delay(1000);
  driveDistance(-75);
}


void zeroServos() {

  // Raise arm for the next navigation scan
  stepperMotorAngle(-60);
  delay(1000);

  // Reset servo positions
  rotateHandServoMotor.write(180);
  clawHandServoMotor.write(180);

  delay(500);
}


void checkStepperSerial() {

  if (Serial.available()) {

    char command = Serial.read();

    if (command == 'U' || command == 'u') {

      Serial.println("Moving UP...");
      stm.setSpeed(10);
      stm.step(-(512 / 8));
      stepperPositionSteps += 512 / 8;
      Serial.println("Movement complete!");

    }

    else if (command == 'D' || command == 'd') {

      Serial.println("Moving DOWN...");
      stm.setSpeed(10);
      stm.step((512 / 8));
      stepperPositionSteps -= 512 / 8;
      Serial.println("Movement complete!");
    }
  }
}

bool driveToBoundary() {

  Serial.println("Finding nearest boundary...");

  float distances[4] = {
    robot_pose.x + 5,       // Left
    155 - robot_pose.x,     // Right
    robot_pose.y + 5,       // Bottom
    155 - robot_pose.y      // Top
  };

  int closestBoundary = 0;

  for (int i = 1; i < 4; i++) {
    if (distances[i] < distances[closestBoundary]) {
      closestBoundary = i;
    }
  }

  float targetHeading;

  switch (closestBoundary) {
    case 0: targetHeading = PI;        break;
    case 1: targetHeading = 0;          break;
    case 2: targetHeading = -PI / 2.0; break;
    case 3: targetHeading = PI / 2.0;  break;
  }

  // Turn toward the selected boundary
  float headingDifference = targetHeading - robot_pose.theta;

  while (headingDifference > PI)
    headingDifference -= 2 * PI;

  while (headingDifference < -PI)
    headingDifference += 2 * PI;

  int turnAngle = round(headingDifference * 180.0 / PI);

  Serial.print("Turning: ");
  Serial.println(turnAngle);

  if (turnAngle != 0) {
    rotateCCW(turnAngle);
  }

  // Recalculate distance after turning
  float distance;

  switch (closestBoundary) {
    case 0: distance = robot_pose.x + 5;       break;
    case 1: distance = 155 - robot_pose.x;     break;
    case 2: distance = robot_pose.y + 5;       break;
    case 3: distance = 155 - robot_pose.y;     break;
  }

  Serial.print("Distance to boundary: ");
  Serial.println(distance);

  if (distance <= 0) {
    Serial.println("Already at boundary.");
    stopMotors();
    return true;
  }

 // Drive almost all the way to the boundary
 float safeDistance = distance - 0.25;

 Serial.print("Safe driving distance: ");
 Serial.println(safeDistance);

 bool reached = driveDistance(safeDistance);

  stopMotors();

  if (!reached) {
    Serial.println("Boundary navigation failed!");
    return false;
  }

  Serial.println("Boundary destination reached.");

  Serial.print("Final X: ");
  Serial.println(robot_pose.x);

  Serial.print("Final Y: ");
  Serial.println(robot_pose.y);

  return true;
}


bool coordinateGo(float targetX, float targetY) {

  if (!insideArena(targetX, targetY)) {
    Serial.println("Destination outside arena!");
    return false;
  }

  float dx = targetX - robot_pose.x;
  float dy = targetY - robot_pose.y;

  float distance = sqrt(dx * dx + dy * dy);
  float targetHeading = atan2(dy, dx);

  float headingDifference = targetHeading - robot_pose.theta;

  while (headingDifference > PI) {
    headingDifference -= 2 * PI;
  }

  while (headingDifference < -PI) {
    headingDifference += 2 * PI;
  }

  int turnAngle = round(headingDifference * 180.0f / PI);

  Serial.print("Destination X: ");
  Serial.println(targetX);

  Serial.print("Destination Y: ");
  Serial.println(targetY);

  Serial.print("Required turn: ");
  Serial.println(turnAngle);

  Serial.print("Travel distance: ");
  Serial.println(distance, 2);

  if (turnAngle != 0) {
    rotateCCW(turnAngle);
  }

  // Use the complete floating-point distance
  bool success = driveDistance(distance);

  stopMotors();

  if (success) {
    Serial.println("Coordinate reached.");
  } else {
    Serial.println("Coordinate navigation failed.");
  }

  return success;
}


void moveServoSlow(Servo &servo, int &currentAngle, int targetAngle) {

  targetAngle = constrain(targetAngle, 0, 180);

  while (currentAngle != targetAngle) {

    if (currentAngle < targetAngle) {
      currentAngle++;
    } else {
      currentAngle--;
    }

    servo.write(currentAngle);
    delay(SERVO_STEP_DELAY);
  }
}