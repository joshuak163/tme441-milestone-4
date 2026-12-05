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

    int status;
    int range;

    long startTime = millis();

    while (millis() - startTime < 20000) {

        status = pointToTag(tag_id);

        // Communication error
        if (status == -2) {
            return -2;
        }

        // Tag not found: rotate and try again
        if (status == -1) {
            rotateCCW(270);
            continue;
        }

        // Get range and heading to tag
        TagPose tag = rangeAndHeadingToTag(tag_id);


        if (tag.status == -1) {
            return -2;
        }

        if (tag.status == 0) {
            continue;
        }

        range = tag.range;

        // Correct heading toward tag
        rotateCCW(tag.heading);

        // Drive to tag, stopping 10 cm short
        if (range > 10) {
            driveDistance(range - 10);
        }

        return 1;
    }

    return -1;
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
