/* TME 441
*  Milestone 4 - Putting it all together
*
*  This template includes example code to test your stepper and servo motors.
*  Once you are done testing, you should create your own Arduino sketch and
*  import the rest of your reusable code (motor_control.h and other *.ino files).
*
*  @author Matthew Ford
*  @version 2026
*/
#include <Stepper.h>
#include <Servo.h>
#include "motor_control.h"

// Global variables for the stepper motor homing function (see below)
volatile bool swPressed = false;  // Flag to indicate if the limit switch is pressed

int main() {
  init();

  // Initialize communication interfaces
  Serial.begin(115200);  // USB serial for debugging

  setupRobotActions();

  rotateHandServo(90);
  clawHandServo(90);
  delay(1000);

  stepperMotorAngle(90);
  delay(1000);
  returnStepperMotorToOriginalPosition();

  while (true) {
    delay(1000);
  }
}