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

  const float landmarkX[4] = {0, 150, 150, 0};
  const float landmarkY[4] = {0, 0, 150, 150};

  bool found[4] = {false, false, false, false};

  int bestHeight[4] = {0, 0, 0, 0};

  float measuredRange[4] = {0, 0, 0, 0};
  float cameraBearing[4] = {0, 0, 0, 0};
  float scanHeading[4] = {0, 0, 0, 0};

  stopMotors();
  resetPID();

  // Establish a temporary heading reference for the scan
  robot_pose.x = 0;
  robot_pose.y = 0;
  robot_pose.theta = 0;
  robot_pose.s = 0;

  Serial.println("Starting landmark localization...");

  // Scan until all three navigation tags are found
  for (int angle = 0; angle < 360; angle += 15) {

    if (!cam.request()) {
      Serial.println("Localization camera error!");
      stopMotors();
      return false;
    }

    while (cam.available()) {

      HUSKYLENSResult result = cam.read();

      if (result.ID >= 1 && result.ID <= 3 &&
          result.height > 0) {

        int id = result.ID;

        // Save the clearest measurement of each landmark
        if (result.height > bestHeight[id]) {

          bestHeight[id] = result.height;

          // Navigation-tag calibration (do not round)
          measuredRange[id] =
              3489.0f / result.height - 3.0f;

          // Camera bearing in radians
          float bearingDegrees =
              degreePerPixel *
              (cameraResHoriz / 2.0f - result.xCenter);

          cameraBearing[id] =
              bearingDegrees * PI / 180.0f;

          // Robot rotation relative to the beginning of localization
          scanHeading[id] = robot_pose.theta;

          found[id] = true;

          Serial.print("Navigation tag ");
          Serial.print(id);
          Serial.print(" range: ");
          Serial.println(measuredRange[id]);
        }
      }
    }

    // All landmarks found
    if (found[1] && found[2] && found[3]) {
      break;
    }

    rotateCCW(30);
    // delay(100);
  }

  if (!found[1] || !found[2] || !found[3]) {
    Serial.println("Localization failed: missing landmark.");
    return false;
  }

  // Initial trilateration estimate
  float r1 = measuredRange[1];
  float r2 = measuredRange[2];
  float r3 = measuredRange[3];

  float calculatedY =
      (r1 * r1 - r2 * r2 + 22500.0f) / 300.0f;

  float calculatedX =
      calculatedY - (r1 * r1 - r3 * r3) / 300.0f;

  // Refine X and Y using all three range measurements
  // This reduces the effect of measurement noise.

  for (int iteration = 0; iteration < 10; iteration++) {

    float A = 0;
    float B = 0;
    float C = 0;
    float Gx = 0;
    float Gy = 0;

    for (int id = 1; id <= 3; id++) {

      float dx = calculatedX - landmarkX[id];
      float dy = calculatedY - landmarkY[id];

      float predictedRange = sqrt(dx * dx + dy * dy);

      if (predictedRange < 0.001f) {
        return false;
      }

      float error = predictedRange - measuredRange[id];

      float jx = dx / predictedRange;
      float jy = dy / predictedRange;

      A += jx * jx;
      B += jx * jy;
      C += jy * jy;

      Gx += jx * error;
      Gy += jy * error;
    }

    float determinant = A * C - B * B;

    if (fabs(determinant) < 0.0001f) {
      return false;
    }

    float changeX = (-C * Gx + B * Gy) / determinant;
    float changeY = (B * Gx - A * Gy) / determinant;

    calculatedX += changeX;
    calculatedY += changeY;

    if (fabs(changeX) < 0.001f &&
        fabs(changeY) < 0.001f) {
      break;
    }
  }

  // Validate calculated coordinates
  if (!insideArena(calculatedX, calculatedY)) {
    Serial.println("Localization produced invalid coordinates!");
    return false;
  }

  // Calculate range measurement errors
  Serial.println("Localization measurement errors:");

  for (int id = 1; id <= 3; id++) {

    float dx = calculatedX - landmarkX[id];
    float dy = calculatedY - landmarkY[id];

    float predictedRange = sqrt(dx * dx + dy * dy);

    Serial.print("Tag ");
    Serial.print(id);
    Serial.print(" error: ");
    Serial.print(predictedRange - measuredRange[id]);
    Serial.println(" cm");
  }

  // Calculate heading estimates from all three landmarks
  float headingSin = 0;
  float headingCos = 0;

  for (int id = 1; id <= 3; id++) {

    float worldBearing = atan2(
        landmarkY[id] - calculatedY,
        landmarkX[id] - calculatedX
    );

    // Estimate initial robot heading from this landmark
    float headingEstimate =
        worldBearing -
        cameraBearing[id] -
        scanHeading[id];

    headingSin += sin(headingEstimate);
    headingCos += cos(headingEstimate);
  }

  float initialHeading = atan2(headingSin, headingCos);

  // Include rotation performed during localization scanning
  float finalHeading = initialHeading + robot_pose.theta;

  while (finalHeading > PI) {
    finalHeading -= 2.0f * PI;
  }

  while (finalHeading < -PI) {
    finalHeading += 2.0f * PI;
  }

  // Save corrected robot position and heading
  robot_pose.x = calculatedX;
  robot_pose.y = calculatedY;
  robot_pose.theta = finalHeading;

  Serial.println("LOCALIZATION SUCCESSFUL!");

  Serial.print("Corrected X: ");
  Serial.println(robot_pose.x, 2);

  Serial.print("Corrected Y: ");
  Serial.println(robot_pose.y, 2);

  Serial.print("Corrected heading: ");
  Serial.println(robot_pose.theta * 180.0f / PI, 2);

  resetPID();

  return true;
}
