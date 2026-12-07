/* camera.ino
*  Functions for communicating with the HuskyLens camera
*
*  @author Matthew Ford
*/

#include <Wire.h>
#include "HUSKYLENS.h"

struct TagPose {
  int status;   // 1 if found, 0 if not found, -1 if camera communication fails
  int range;    // [cm] Range to tag
  int xCenter;  // Horizontal center of tag
  int heading;  // [deg] Heading to tag relative to camera
};

extern const int cameraResHoriz;
extern const float degreePerPixel;

void setupCamera();
TagPose rangeAndHeadingToTag(int tag_id);
int getObjCenterX(int obj_id);
TagPose rangeAndXCenter(int obj_id);
int rangeToTag(int tag_id);

HUSKYLENS cam;

const int cameraResHoriz = 320;
// Replace this estimate with the camera's calibrated horizontal field of view.
const float cameraHorizontalFov = 60.0f;
const float degreePerPixel = cameraHorizontalFov / cameraResHoriz;

void setupCamera() {
  Wire.begin();
  if (!cam.begin(Wire)) {
    Serial.println("HuskyLens camera initialization failed.");
  }
}

TagPose rangeAndHeadingToTag(int tag_id) {
  TagPose tag = rangeAndXCenter(tag_id);
  if (tag.status != 1) {
    if (tag.status == -1) {
      Serial.println("Camera communication error.");
    }
    return tag;
  }

  float xDiffToCenter = (cameraResHoriz / 2.0f) - tag.xCenter;
  tag.heading = (int)(degreePerPixel * xDiffToCenter);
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
*     x coordinate (between 0-320) of desired object, if found.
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

  pose.status = 0;
  pose.range = -1;
  pose.xCenter = -1;
  pose.heading = -1;

  if (!cam.request()) {
    pose.status = -1;  // Communication error
    return pose;
  }

  while (cam.available()) {
    result = cam.read();

    if (result.ID == obj_id) {
      if (result.height <= 0) {
        pose.status = -1;
        return pose;
      }

      pose.status = 1;
      pose.range = 3489 / result.height - 3;
      pose.xCenter = result.xCenter;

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
      if (result.height <= 0) {
        return -2;
      }
      return 3489 / result.height - 3;  // Based on experimental data
    }
  }

  return -1;  // Object not found
}
