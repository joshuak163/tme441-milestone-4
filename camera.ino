/* camera.ino
*  Functions for communicating with the HuskyLens camera
*
*  @author Matthew Ford
*/

/* A struct is a C++ data type that groups related variables together.
*  Here, TagPose represents the status, range, and heading of a detected tag.
*  You may delete this comment and replace it with your own.    
* bleh
*/

TagPose rangeAndHeadingToTag(int tag_id) {
  TagPose tag = rangeAndXCenter(tag_id);
  if (tag.status == -1) {
    Serial.println("Ran outta time");
    return tag;
  } else if (tag.status == -2) {
    Serial.println("Camera Error");
    return tag;
  }
  float xDiffToCenter = (cameraResHoriz / 2) - tag.xCenter;
  float heading = degreePerPixel * xDiffToCenter;
  tag.heading = heading;
  Serial.print("Range: ");
  Serial.print(tag.range);
  Serial.print(" cm & Heading: ");
  Serial.print(tag.heading);
  Serial.println(" degrees");
  return tag;
}

/* Get the X coordinate of a specified object in the HuskyLens view.
*
*  This function requires HUSKLENS cam to be defined as a global variable.
*
*  @param obj_id ID of the target object
*  @return
*     x coordinate (between 0-360) of desired object, if found.
*    -1 if object not found
*    -2 if other communication error
*/
int getObjCenterX(int obj_id) {
  HUSKYLENSResult result;

  if (!cam.request()) {
    return -2;  // Communication error
  }

  while (cam.available()) {
    result = cam.read();  // Check next available block
    if (result.ID == obj_id) {
      return result.xCenter;
    }
  }

  return -1;  // Object not found
}

TagPose rangeAndXCenter(int obj_id) {
  HUSKYLENSResult result;
  TagPose pose;

  // Default values if object is not found
  pose.status = 0;
  pose.range = -1;
  pose.heading = -1;

  if (!cam.request()) {
    pose.status = -1;  // Communication error
    return pose;
  }

  while (cam.available()) {
    result = cam.read();

    if (result.ID == obj_id) {
      pose.status = 1;
      if (result.height > 0) {
  pose.range = (int)round(1800.0 / result.height);
}
      pose.xCenter = result.xCenter;  // Temporarily stores X center

      return pose;
    }
  }

  return pose;
}

/* Estimate distance to tag based on apparent size
*
*  @param tag_id ID of the desired tag
*  @return
*     Estimated distance to desired tag (cm), if found
*     -1 if tag not found
*     -2 if other communication error
*/

int rangeToTag(int tag_id) {
  HUSKYLENSResult result;

  if (!cam.request()) {
    return -2;  // Communication error
  }

  while (cam.available()) {
    result = cam.read();  // Check next available block
    if (result.ID == tag_id) {
      return 1800.0  / result.height - 3;  // Based on experimental data
    }
  }

  return -1;  // Object not found
}