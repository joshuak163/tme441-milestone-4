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

  // //GO BACK TO ZEROS
  // delay(1000);
  // setupRobotActions();
  // delay(1500);
  // returnStepperMotorToOriginalPosition();
}

void loop() {
  static bool missionComplete = false;
  if (missionComplete) {
    delay(1000);
    return;
  }

  const float originX = robot_pose.x;
  const float originY = robot_pose.y;
  int targetTag = -1;

  while (targetTag == -1) {
    bool cameraResponded = false;

    for (int tagId = 4; tagId <= 12; ++tagId) {
      int xCenter = getObjCenterX(tagId);
      if (xCenter >= 0) {
        targetTag = tagId;
        break;
      }
      if (xCenter == -1) {
        cameraResponded = true;
      }
    }

    if (targetTag == -1) {
      if (!cameraResponded) {
        Serial.println("Camera communication error while scanning for tags.");
        break;
      }
      rotateCCW(30);
    }
  }

  if (targetTag != -1) {
    // driveToTag uses rangeAndHeadingToTag to align before approaching.
    driveToTag(targetTag);
  }

  const float dx = originX - robot_pose.x;
  const float dy = originY - robot_pose.y;
  const float distanceToOrigin = sqrt(dx * dx + dy * dy);

  if (distanceToOrigin > 0.5f) {
    const float radiansToDegrees = 180.0f / 3.14159265f;
    const float targetHeading = atan2(dy, dx) * radiansToDegrees;
    float headingChange = targetHeading - robot_pose.theta * radiansToDegrees;

    while (headingChange > 180.0f) {
      headingChange -= 360.0f;
    }
    while (headingChange < -180.0f) {
      headingChange += 360.0f;
    }

    rotateCCW((int)round(headingChange));
    driveDistance((int)round(distanceToOrigin));
  }

  missionComplete = true;
  delay(1000);
}