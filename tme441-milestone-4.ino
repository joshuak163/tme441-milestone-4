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

static const int STEPPER_ZERO_PIN = 4;
static const long STEPPER_STEPS_PER_REVOLUTION = 2048L;
static const int ULTRASONIC_TRIG_PIN = 51;
static const int ULTRASONIC_ECHO_PIN = 53;
static long stepperPositionSteps = 0;
float startX = 0;
float startY = 0;
float startTheta = 0;
bool startPositionSaved = false;

#include <Stepper.h>
#include <Servo.h>
#include "motor_control.h"
#include "HUSKYLENS.h"


bool insideArena(float x, float y) {
  return (x >= -5 && x <= 155 && y >= -5 && y <= 155);
}

HUSKYLENS cam;
int cameraResHoriz = 320;
float degreePerPixel = 0.155;

void setup() {
  Serial.begin(9600);
  Serial3.begin(9600);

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
  setupRobotActions();
  zeroServos();

  // 1. Home arm using limit switch
  if (!homeStepper()) {
    Serial.println("STEPPER ERROR!");
    while (true) {
      stopMotors();
      delay(1000);
    }
  }

  // 2. Raise arm 20 degrees for camera visibility
  stepperMotorAngle(-15);
  delay(1000);

  // 3. Localize robot using navigation tags 1-3
  while (!localizeRobot()) {
    Serial.println("Localization failed. Trying again...");
    stopMotors();
    delay(1500);
  }

  // Save the robot's original starting position and heading
  startX = robot_pose.x;
  startY = robot_pose.y;
  startTheta = robot_pose.theta;

  startPositionSaved = true;

  Serial.println("Starting position saved!");

  Serial.print("Start X: ");
  Serial.println(startX);

  Serial.print("Start Y: ");
  Serial.println(startY);

  Serial.print("Start heading: ");
  Serial.println(startTheta * 180.0 / PI);
  Serial.println("Robot localized and ready!");
}


void loop() {

  static bool missionComplete = false;
  static bool deliveredTags[13] = { false };

  if (missionComplete) {
    delay(1000);
    return;
  }

  int bestTag = -1;
  int bestHeight = 0;

  Serial.println("Starting one 360-degree box search...");

  // Exactly one 360-degree scan in 20-degree increments
  for (int angle = 0; angle < 360; angle += 20) {

    checkStepperSerial();

    if (!cam.request()) {
      Serial.println("Camera communication error!");
      stopMotors();
      delay(500);
      return;
    }

    int closestTag = -1;
    int largestHeight = 0;

    // Only inspect box tags 4-12
    while (cam.available()) {

      HUSKYLENSResult result = cam.read();

      if (result.ID >= 4 && result.ID <= 12) {

        // Ignore previously delivered boxes
        if (!deliveredTags[result.ID]) {

          // Greatest apparent height = closest box
          if (result.height > largestHeight) {
            largestHeight = result.height;
            closestTag = result.ID;
          }
        }
      }
    }

    // Stop scanning when an undelivered box is found
    if (closestTag != -1) {

      bestTag = closestTag;
      bestHeight = largestHeight;

      Serial.print("Closest box: ");
      Serial.print(bestTag);
      Serial.print(" Height: ");
      Serial.println(bestHeight);

      break;
    }

    // Rotate exactly 20 degrees
    rotateCCW(20);
    delay(100);
  }

  // No boxes found after one complete 360-degree scan
  if (bestTag == -1) {

    Serial.println("No boxes found after one 360-degree scan.");
    Serial.println("Returning to arena origin (0,0)...");

    stopMotors();

    bool returned = returnToOrigin();

    missionComplete = true;

    if (returned) {
      Serial.println("MISSION COMPLETE!");
      Serial.println("Robot reached origin.");
    } else {
      Serial.println("Could not reach origin!");
    }

    stopMotors();
    return;
  }

  // Approach selected box
  Serial.print("Approaching box: ");
  Serial.println(bestTag);

  int navigationResult = driveToTag(bestTag);

  if (navigationResult == 1) {

    Serial.println("BOX REACHED!");
    Serial.println("Starting pickup sequence.");

    // Pick up box and raise arm
    pickupBox();

    // Travel to nearest boundary
    if (!driveToBoundary()) {

      Serial.println("BOUNDARY NAVIGATION FAILED!");
      Serial.println("Keeping box.");

      stopMotors();
      missionComplete = true;
      return;
    }

    // Deposit box and back away
    rotateAndDropBox();

    // Mark this box as delivered
    deliveredTags[bestTag] = true;

    Serial.print("Box ");
    Serial.print(bestTag);
    Serial.println(" delivered!");

    // Re-home arm using physical limit switch
    Serial.println("Re-homing arm...");

    if (!homeStepper()) {

      Serial.println("Arm homing failed!");

      stopMotors();
      missionComplete = true;
      return;
    }

    // Raise arm 15 degrees for camera clearance
    stepperMotorAngle(-15);
    delay(500);

    // Return to original starting position after EVERY delivery
    Serial.println("Returning to original starting position...");

    if (!returnToStart()) {

      Serial.println("Failed to return to starting position!");

      stopMotors();
      missionComplete = true;
      return;
    }

    Serial.println("Back at starting position.");
    Serial.println("Searching for next box.");

  } else {

    Serial.println("Navigation failed. Returning to starting position.");

    stopMotors();

    if (!returnToStart()) {
      missionComplete = true;
    }

    return;
  }

  stopMotors();
  delay(500);
}
