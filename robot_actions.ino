static const long STEPPER_STEPS_PER_REVOLUTION = 2048L;
static const int ULTRASONIC_TRIG_PIN = 51;
static const int ULTRASONIC_ECHO_PIN = 53;
static long stepperPositionSteps = 0;

Stepper stm(2048, 31, 33, 30, 32);
Servo rotateHandServoMotor;
Servo clawHandServoMotor;

void setupRobotActions() {
  initMotors();
  stepperMotorAngle(-45);
  delay(1000);
  rotateHandServoMotor.attach(2, 500, 2500);
  clawHandServoMotor.attach(3, 500, 2500);
  rotateHandServoMotor.write(180);
  clawHandServoMotor.write(180);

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

  stm.setSpeed(10);
  int steps = (int)((long)angle * STEPPER_STEPS_PER_REVOLUTION / 360L);
  stm.step(steps);
  stepperPositionSteps += steps;
  return true;
}

void returnStepperMotorToOriginalPosition() {
  stm.setSpeed(10);
  long stepsRemaining = -stepperPositionSteps;
  while (stepsRemaining != 0) {
    int stepChunk;
    if (stepsRemaining > 32767L) {
      stepChunk = 32767;
    } else if (stepsRemaining < -32767L) {
      stepChunk = -32767;
    } else {
      stepChunk = (int)stepsRemaining;
    }

    stm.step(stepChunk);
    stepsRemaining -= stepChunk;
  }
  stepperPositionSteps = 0;
}