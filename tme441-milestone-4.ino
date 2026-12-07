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

struct TagPose {
  int status;   // 1 if found, 0 if not found, -1 if error
  int range;    // [cm] Range to tag
  int xCenter;  // Horizontal center of tag
  int heading;  // [deg] Heading relative to camera
};

static const long STEPPER_STEPS_PER_REVOLUTION = 2048L;
static const int ULTRASONIC_TRIG_PIN = 51;
static const int ULTRASONIC_ECHO_PIN = 53;
static long stepperPositionSteps = 0;

#include <Stepper.h>
#include <Servo.h>
#include "motor_control.h"
#include "HUSKYLENS.h"


bool insideArena(float x, float y) {
  return (x >= -5 && x <= 155 &&
          y >= -5 && y <= 155);
}

HUSKYLENS cam;
int cameraResHoriz = 320;
float degreePerPixel = 0.155;

void setup() {
  // Initialize communication interfaces
  Serial.begin(9600);  // USB serial for debugging
  Serial3.begin(9600);  // HuskyLens
  while (!cam.begin(Serial3)) {
    Serial.println(F("Begin failed!"));
    Serial.println(F("Check HuskyLens protocol: Serial 9600"));
    Serial.println(F("Check camera connections."));
    delay(100);
  }
  Serial.println("HuskyLens Connected!");
  cam.writeAlgorithm(ALGORITHM_TAG_RECOGNITION);
  delay(1000);
  initMotors();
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

  int targetTag = -1;

  // Find any AprilTag between IDs 4 and 12
  while (targetTag == -1) {

    for (int tagId = 4; tagId <= 12; tagId++) {

      int x = getObjCenterX(tagId);

      if (x >= 0) {
        targetTag = tagId;

        Serial.print("Found AprilTag: ");
        Serial.println(targetTag);

        break;
      }
    }

    // Rotate and continue searching
    if (targetTag == -1) {
      rotateCCW(15);
      delay(100);
    }
  }

  // Approach the AprilTag and stop 15 cm away
  int result = driveToTag(targetTag);

  if (result == 1) {

    Serial.println("TARGET REACHED!");
    Serial.println("Starting robot arm sequence...");

    // ROBOT ARM SEQUENCE

    rotateCCW(10);
    driveDistance(5);
    delay(1000);

    //stepperMotorAngle(30); // Descend
    //delay(1000);

    clawHandServo(130); // Close claw
    delay(1000);

    stepperMotorAngle(-90); // Lift
    delay(1000);

    rotateHandServo(0); // Rotate arm

    // Return to starting position
    Serial.println("Returning to origin...");
    returnToOrigin();

    stepperMotorAngle(30); // Descend
    delay(1000);

    clawHandServo(180); // Open claw
    delay(1000);

    driveDistance(-10); // Back out
    delay(1000);

    Serial.println("MISSION COMPLETE!");
    setupRobotActions(); //Resets back to zero
    returnStepperMotorToOriginalPosition(); //Also reset
  }
  else {
    Serial.println("Navigation failed. Robot halted.");
  }

  stopMotors();
  missionComplete = true;
}
