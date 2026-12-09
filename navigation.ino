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
