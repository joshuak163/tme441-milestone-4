/* navigation.ino
  *  Functions for navigating the robot to April tags using the HuskyLens camera
  *
  *  @author Matthew Ford
  */


/* Find and approach the specified April tag
  *
  *  @param tag_id ID number of the desired tag
  *  @return 
  *     1 = Success
  *    -1 = Searched unsuccessfully for a tag for 20 sec
  *    -2 = Other error, or lost connection with HuskyLens
  */


int driveToTag(int tag_id) {

  Serial.println("Acquiring AprilTag data...");

  TagPose tag;

  // Keep correcting heading until tag is centered
  for (int i = 0; i < 5; i++) {

    tag = rangeAndXCenter(tag_id);

    if (tag.status == -1) {
      Serial.println("Camera communication error!");
      stopMotors();
      return -2;
    }

    if (tag.status != 1 || tag.range <= 0) {
      Serial.println("Tag not detected!");
      stopMotors();
      return -1;
    }

    float xDiff = (cameraResHoriz / 2.0) - tag.xCenter;
    float heading = degreePerPixel * xDiff;

    Serial.print("Tag center: ");
    Serial.println(tag.xCenter);

    Serial.print("Heading correction: ");
    Serial.println(heading);

    // Tag is centered
    if (abs(heading) <= 2) {
      break;
    }

    // Rotate toward tag
    rotateCCW(round(heading));
    delay(300);
  }

  // Read tag position again for updated distance
  tag = rangeAndXCenter(tag_id);

  if (tag.status != 1 || tag.range <= 0) {
    stopMotors();
    return -1;
  }

  Serial.print("Final range: ");
  Serial.println(tag.range);

  int travelDistance = tag.range - 20;

  if (travelDistance <= 0) {
    Serial.println("Already close enough!");
    stopMotors();
    return 1;
  }

  Serial.print("Driving forward: ");
  Serial.println(travelDistance);

  bool reachedTarget = driveDistance(travelDistance);

  stopMotors();

  if (reachedTarget) {
    Serial.println("TARGET REACHED!");
    return 1;
  }

  Serial.println("Approach failed!");
  return -2;
}


/* Rotate robot to point to the specified April tag
  *
  *  @param tag_id ID number of the desired tag
  *  @return
  *     1 = Success
  *    -1 = Search unsuccessfully for 20 sec
  *    -2 = Other error, or lost connection with HuskyLens
  */
int pointToTag(int tag_id) {
  int x;
  long start_time = millis();

  while ((millis() - start_time) < 20000) {
    x = getObjCenterX(tag_id);

    float xDiffToCenter = (cameraResHoriz / 2) - x;
    float heading = degreePerPixel * xDiffToCenter;

    if (x == -1) {
      rotateCCW(30);
      delay(100);
      } else if (x == -2) {  // HuskyLens error
      return -2;
    } else if (x >= 0) { 
      delay(1000);
      x = getObjCenterX(tag_id);
      float xDiffToCenter = (cameraResHoriz / 2) - x;
      float heading = degreePerPixel * xDiffToCenter;
      rotateCCW(heading);
      return 1;
    } 
  }
  return -1;  // Timeout
}


bool localizeRobot() {

  // Known landmark coordinates
  // Tag 1 = (150, 0)
  // Tag 2 = (150, 150)
  // Tag 3 = (0, 150)

  bool found[4] = {false, false, false, false};

  int bestHeight[4] = {0, 0, 0, 0};

  float measuredRange[4] = {0, 0, 0, 0};
  float cameraBearing[4] = {0, 0, 0, 0};
  float scanHeading[4] = {0, 0, 0, 0};

  const float landmarkX[4] = {0, 150, 150, 0};
  const float landmarkY[4] = {0, 0, 150, 150};

  // Use a temporary heading reference during the scan
  robot_pose.x = 0;
  robot_pose.y = 0;
  robot_pose.theta = 0;
  robot_pose.s = 0;

  Serial.println("Beginning corner-tag localization...");

  // Scan a full 360 degrees in 15-degree increments
  for (int angle = 0; angle < 360; angle += 15) {

    if (!cam.request()) {
      Serial.println("Camera communication error during localization!");
      stopMotors();
      return false;
    }

    // Read all detected tags
    while (cam.available()) {

      HUSKYLENSResult result = cam.read();

      if (result.ID >= 1 && result.ID <= 3 && result.height > 0) {

        int id = result.ID;

        // Keep the best measurement for each landmark
        if (result.height > bestHeight[id]) {

          bestHeight[id] = result.height;

          // Corner-tag distance calibration
          measuredRange[id] =
              round(3489.0 / result.height - 3.0);

          // Bearing relative to the camera, in radians
          float bearingDegrees =
              degreePerPixel *
              ((cameraResHoriz / 2.0) - result.xCenter);

          cameraBearing[id] =
              bearingDegrees * PI / 180.0;

          // Robot heading relative to its starting orientation
          scanHeading[id] = robot_pose.theta;

          found[id] = true;

          Serial.print("Found navigation tag ");
          Serial.print(id);
          Serial.print(" Range: ");
          Serial.println(measuredRange[id]);
        }
      }
    }

    // Stop scanning once all three landmarks have been found
    if (found[1] && found[2] && found[3]) {
      break;
    }

    rotateCCW(15);
    delay(100);
  }

  // All three landmarks are required for this trilateration method
  if (!found[1] || !found[2] || !found[3]) {
    Serial.println("Could not find all three navigation tags!");
    return false;
  }

  float r1 = measuredRange[1];
  float r2 = measuredRange[2];
  float r3 = measuredRange[3];

  // Calculate X and Y using trilateration
  // Tag positions:
  // Tag 1 = (150, 0)
  // Tag 2 = (150, 150)
  // Tag 3 = (0, 150)

  float calculatedY =
      (r1 * r1 - r2 * r2 + 22500.0) / 300.0;

  float calculatedX =
      calculatedY - (r1 * r1 - r3 * r3) / 300.0;

  // Validate the calculated position
  if (!insideArena(calculatedX, calculatedY)) {
    Serial.println("Calculated position is outside the arena!");
    return false;
  }

  // Use the clearest landmark measurement for heading
  int headingTag = 1;

  for (int id = 2; id <= 3; id++) {
    if (bestHeight[id] > bestHeight[headingTag]) {
      headingTag = id;
    }
  }

  // Calculate the world bearing from the robot to that landmark
  float worldBearing = atan2(
      landmarkY[headingTag] - calculatedY,
      landmarkX[headingTag] - calculatedX
  );

  // Recover the robot's initial heading
  float initialHeading =
      worldBearing -
      scanHeading[headingTag] -
      cameraBearing[headingTag];

  // Account for any rotation completed during the scan
  float finalHeading = initialHeading + robot_pose.theta;

  // Normalize heading to -PI through +PI
  while (finalHeading > PI) {
    finalHeading -= 2.0 * PI;
  }

  while (finalHeading < -PI) {
    finalHeading += 2.0 * PI;
  }

  // Store the robot's actual starting pose
  robot_pose.x = calculatedX;
  robot_pose.y = calculatedY;
  robot_pose.theta = finalHeading;

  Serial.println("Localization successful!");

  Serial.print("Robot X: ");
  Serial.println(robot_pose.x);

  Serial.print("Robot Y: ");
  Serial.println(robot_pose.y);

  Serial.print("Robot Heading: ");
  Serial.println(robot_pose.theta * 180.0 / PI);

  return true;
}
