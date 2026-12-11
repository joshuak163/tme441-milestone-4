Stepper stm(2048, 31, 33, 30, 32);

bool homeStepper() {
  pinMode(STEPPER_ZERO_PIN, INPUT_PULLUP);

  stm.setSpeed(10);

  const int STEP_SIZE = 4;
  const long MAX_HOME_STEPS = STEPPER_STEPS_PER_REVOLUTION;

  long movedSteps = 0;

  // If the switch is already pressed, move UP until it releases
  while (digitalRead(STEPPER_ZERO_PIN) == LOW &&
         movedSteps < MAX_HOME_STEPS) {

    stm.step(-STEP_SIZE);
    stepperPositionSteps -= STEP_SIZE;
    movedSteps += STEP_SIZE;
  }

  if (digitalRead(STEPPER_ZERO_PIN) == LOW) {
    Serial.println("Could not release stepper limit switch!");
    return false;
  }

  movedSteps = 0;

  // Move DOWN until the limit switch is pressed
  while (digitalRead(STEPPER_ZERO_PIN) == HIGH &&
         movedSteps < MAX_HOME_STEPS) {

    stm.step(STEP_SIZE);
    stepperPositionSteps += STEP_SIZE;
    movedSteps += STEP_SIZE;
  }

  delay(25); // Allow the switch to settle

  if (digitalRead(STEPPER_ZERO_PIN) != LOW) {
    Serial.println("Stepper failed to find zero!");
    return false;
  }

  // The switch now defines the physical zero position
  stepperPositionSteps = 0;

  Serial.println("Stepper zero established!");

  return true;
}

Servo rotateHandServoMotor;
Servo clawHandServoMotor;

void setupRobotActions() {
  rotateHandServoMotor.attach(2, 500, 2500);
  clawHandServoMotor.attach(3, 500, 2500);

  pinMode(ULTRASONIC_TRIG_PIN, OUTPUT);
  pinMode(ULTRASONIC_ECHO_PIN, INPUT);
  digitalWrite(ULTRASONIC_TRIG_PIN, LOW);
}

bool rotateHandServo(int angle) {
  if (angle < 0 || angle > 180) {
    Serial.println("Rotate hand angle must be between 0 and 180 degrees.");
    return false;
  }

  rotateHandServoMotor.write(angle);
  return true;
}

bool clawHandServo(int angle) {
  if (angle < 0 || angle > 180) {
    Serial.println("Claw angle must be between 0 and 180 degrees.");
    return false;
  }

  clawHandServoMotor.write(angle);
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

  stepperMotorAngle(2*angleToReturn);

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

void rotateAndDropBox(){
  rotateHandServo(0); // Rotate arm
  delay(1000);
  // driveToBoundary();
  stepperMotorAngle(60); // Descend
  delay(1000);
  clawHandServo(180); // Open claw
  delay(1000);
  driveDistance(-10); // Back out
  delay(1000);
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


void driveToBoundary() {

  float x = robot_pose.x;
  float y = robot_pose.y;

  float distances[4] = {
    x + 5,       // Left boundary
    155 - x,     // Right boundary
    y + 5,       // Bottom boundary
    155 - y      // Top boundary
  };

  int closestBoundary = 0;

  for (int i = 1; i < 4; i++) {
    if (distances[i] < distances[closestBoundary]) {
      closestBoundary = i;
    }
  }

  float targetHeading;

  switch (closestBoundary) {

    case 0: targetHeading = PI;          break; // Left
    case 1: targetHeading = 0;           break; // Right
    case 2: targetHeading = -PI / 2.0;   break; // Bottom
    case 3: targetHeading = PI / 2.0;    break; // Top

  }

  float headingDifference = targetHeading - robot_pose.theta;

  while (headingDifference > PI)
    headingDifference -= 2 * PI;

  while (headingDifference < -PI)
    headingDifference += 2 * PI;

  rotateCCW(round(headingDifference * 180.0 / PI));

  int distance = round(distances[closestBoundary]);

  Serial.print("Driving to boundary. Distance: ");
  Serial.println(distance);

  driveDistance(distance);

  stopMotors();
}


bool coordinateGo(float targetX, float targetY) {

  // Make sure the destination is inside the permitted arena
  if (!insideArena(targetX, targetY)) {
    Serial.println("Destination is outside the arena!");
    return false;
  }

  // Calculate distance and heading to destination
  float dx = targetX - robot_pose.x;
  float dy = targetY - robot_pose.y;

  float distance = sqrt(dx * dx + dy * dy);
  float targetHeading = atan2(dy, dx);

  // Calculate required rotation
  float headingDifference = targetHeading - robot_pose.theta;

  // Normalize angle to -180 to +180 degrees
  while (headingDifference > PI) {
    headingDifference -= 2 * PI;
  }

  while (headingDifference < -PI) {
    headingDifference += 2 * PI;
  }

  int turnAngle = round(headingDifference * 180.0 / PI);
  int driveDistanceCM = round(distance);

  Serial.print("Navigating to X: ");
  Serial.print(targetX);
  Serial.print(" Y: ");
  Serial.println(targetY);

  Serial.print("Turning: ");
  Serial.print(turnAngle);
  Serial.println(" degrees");

  if (turnAngle != 0) {
    rotateCCW(turnAngle);
  }

  Serial.print("Driving: ");
  Serial.print(driveDistanceCM);
  Serial.println(" cm");

  bool success = driveDistance(driveDistanceCM);

  stopMotors();

  if (success) {
    Serial.println("Coordinate reached!");
  } else {
    Serial.println("Failed to reach coordinate.");
  }

  return success;
}


bool homeStepper() {

  pinMode(STEPPER_ZERO_PIN, INPUT_PULLUP);

  stm.setSpeed(10);

  // STEP 1: Raise the arm
  const long liftSteps =
      (40L * STEPPER_STEPS_PER_REVOLUTION) / 360L;

  Serial.println("Raising arm...");
  stm.step(-liftSteps);
  stepperPositionSteps -= liftSteps;

  delay(500);

  // STEP 2: Actuate the servos
  Serial.println("Initializing servos...");

  rotateHandServoMotor.write(180);
  clawHandServoMotor.write(180);

  delay(1000);

  // STEP 3: Lower arm until the limit switch is pressed
  Serial.println("Finding stepper zero...");

  const long MAX_DOWN_STEPS = 1024;
  long movedSteps = 0;

  while (movedSteps < MAX_DOWN_STEPS) {

    // Switch is connected to GND when pressed
    if (digitalRead(STEPPER_ZERO_PIN) == LOW) {
      delay(10);

      if (digitalRead(STEPPER_ZERO_PIN) == LOW) {
        break;
      }
    }

    stm.step(2);
    stepperPositionSteps += 2;
    movedSteps += 2;
  }

  // Verify that the switch was actually reached
  if (digitalRead(STEPPER_ZERO_PIN) != LOW) {
    Serial.println("Homing failed: limit switch not reached!");
    return false;
  }

  // Establish physical zero
  stepperPositionSteps = 0;

  Serial.println("STEPPER ZERO ESTABLISHED!");

  return true;
}
