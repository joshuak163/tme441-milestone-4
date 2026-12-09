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
  return (x >= -5 && x <= 155 && y >= -5 && y <= 155);
}

HUSKYLENS cam;
int cameraResHoriz = 320;
float degreePerPixel = 0.155;

void setup() {
  // Initialize communication interfaces
  Serial.begin(9600);   // USB serial for debugging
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

  // Remember which boxes have already been delivered
  static bool deliveredTags[13] = {false};

  if (missionComplete) {
    delay(1000);
    return;
  }

  int bestTag = -1;
  int bestHeight = 0;

  // Scan in 15-degree increments until an undelivered tag is found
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

    // Compare all visible AprilTags at this camera position
    while (cam.available()) {
      HUSKYLENSResult result = cam.read();

      if (result.ID >= 4 && result.ID <= 12) {

        // Ignore boxes that have already been delivered
        if (!deliveredTags[result.ID]) {

          if (result.height > largestHeight) {
            largestHeight = result.height;
            closestTag = result.ID;
          }
        }
      }
    }

    // Found an undelivered box
    if (closestTag != -1) {
      bestTag = closestTag;
      bestHeight = largestHeight;

      Serial.print("Closest visible box: ");
      Serial.print(bestTag);
      Serial.print(" Height: ");
      Serial.println(bestHeight);

      break;
    }

    // No tags found: rotate to the next scanning position
    rotateCCW(15);
    delay(100);
  }

  // No remaining boxes found after a complete scan
  if (bestTag == -1) {

    Serial.println("No more undelivered boxes found.");
    Serial.println("Returning to origin.");

    stopMotors();
    returnToOrigin();
    stopMotors();

    missionComplete = true;

    Serial.println("Mission complete!");
    return;
  }

  Serial.print("Approaching closest box: ");
  Serial.println(bestTag);

  // Approach the selected box
  int navigationResult = driveToTag(bestTag);

  if (navigationResult == 1) {

    Serial.println("BOX REACHED!");
    Serial.println("Starting pickup sequence.");

    pickupBox();

    driveToBoundary();

    rotateAndDropBox();

    zeroServos();

    stepperMotorAngle(40); // offset down

    // Mark the delivered box so it is never selected again
    deliveredTags[bestTag] = true;

    Serial.print("Box ");
    Serial.print(bestTag);
    Serial.println(" successfully delivered.");

    Serial.println("Searching for next box.");

  } else {

    Serial.println("Navigation failed. Returning to origin.");

    stopMotors();
    returnToOrigin();
    stopMotors();

    delay(1000);
    return;
  }

  stopMotors();
  delay(500);
}
