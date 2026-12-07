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
#include "HUSKYLENS.h"

void setup() {
  // Initialize communication interfaces
  Serial.begin(9600);  // USB serial for debugging
  Serial3.begin(9600);  // HuskyLens
  // stepperMotorAngle(10); //lift / negative is ccw
  delay(1000);
  setupRobotActions();
  delay(1000);
  returnStepperMotorToOriginalPosition();
  // DO NOT TOUCH!!!!!! above

  //GO BACK TO ZEROS
  delay(1000);
  setupRobotActions();
  delay(1500);
  returnStepperMotorToOriginalPosition();
}

void loop() {
  delay(1000);

}