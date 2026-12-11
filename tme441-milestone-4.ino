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

  // Home the arm using the physical switch
  if (!homeStepper()) {
    Serial.println("STEPPER ERROR!");
    while (true) {
      stopMotors();
      delay(1000);
    }
  }

  // Raise arm for camera navigation
  stepperMotorAngle(-60);
  delay(1000);

  // Localize robot using navigation tags 1-3
  while (!localizeRobot()) {
    Serial.println("Localization failed. Trying again...");
    stopMotors();
    delay(1500);
  }

  Serial.println("Robot localized and ready!");
}


void loop() {
  static bool missionComplete = false;
  static bool deliveredTags[13] = {false};

  if (missionComplete) {
    delay(1000);
    return;
  }

  int bestTag = -1;
  int bestHeight = 0;

  // Scan in 15-degree increments
  for (int angle = 0; angle < 360; angle += 15) {

    checkStepperSerial();

    if (!cam.request()) {
      Serial.println("Camera communication error!");
      stopMotors();
      delay(1000);
      return;
    }

    int closestTag = -1;
    int largestHeight = 0;

    // Only inspect box tags (IDs 4-12)
    while (cam.available()) {
      HUSKYLENSResult result = cam.read();

      if (result.ID >= 4 && result.ID <= 12) {

        // Ignore previously delivered boxes
        if (!deliveredTags[result.ID]) {

          // Largest height means closest box
          if (result.height > largestHeight) {
            largestHeight = result.height;
            closestTag = result.ID;
          }
        }
      }
    }

    // Stop scanning when an undelivered box is visible
    if (closestTag != -1) {

      bestTag = closestTag;
      bestHeight = largestHeight;

      Serial.print("Closest box: ");
      Serial.print(bestTag);
      Serial.print(" Height: ");
      Serial.println(bestHeight);

      break;
    }

    // No box visible: rotate to next position
    rotateCCW(15);
    delay(100);
  }

  // No remaining boxes found
  if (bestTag == -1) {

    Serial.println("No more boxes found.");
    Serial.println("Returning to origin.");

    stopMotors();
    returnToOrigin();
    stopMotors();

    missionComplete = true;

    Serial.println("Mission complete!");
    return;
  }

  Serial.print("Approaching box: ");
  Serial.println(bestTag);

  int navigationResult = driveToTag(bestTag);

  if (navigationResult == 1) {

    Serial.println("BOX REACHED!");
    Serial.println("Starting pickup sequence.");

    // Pick up box and raise arm
    pickupBox();

    // Drive to nearest arena boundary
    driveToBoundary();

    // Deposit box
    rotateAndDropBox();

    // Raise arm and reset servos for next navigation
    zeroServos();

    // Remember that this box has been delivered
    deliveredTags[bestTag] = true;

    Serial.print("Box ");
    Serial.print(bestTag);
    Serial.println(" delivered successfully.");

    Serial.println("Searching for next box.");

  } else {

    Serial.println("Navigation failed. Retrying scan.");

    stopMotors();
    delay(1000);
    return;
  }

  stopMotors();
  delay(500);
}
