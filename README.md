# TME 441 Milestone 4 - TeamAA3 - JJP Robotics

## Members

- Joshua Klymenko
- Paulina Van Volkenburg
- Jesus Torres-Sierra

## Assignment

[Dr. Ford's original assignment repository](https://github.com/dashdotrobot/tme441-milestone-4)

For Milestone 4, the robot must be capable of completing the following requirements, per the Canvas page:

Several blocks (between 2 and 4), with AprilTags printed on each side, will be placed randomly within a 150 cm × 150 cm square area (the "play pen"). Your robot will be placed at the corner of the play pen (0, 0). You must search the play pen area for blocks, remove them from the play pen area, and flip them upside down. Once the play pen is clear, your robot should return to its starting location and heading.

1. Each block has a different tag ID printed on its faces, but every face of a given block has the same tag.
2. Your robot should obey the play pen boundaries while searching for tags. Your robot may briefly cross the boundary when removing blocks.
3. After picking up a block, your robot should take the shortest path to the boundary to set down the block. This should prevent your robot from colliding with other blocks as it attempts to remove the one it's holding.

## Solution

The new addition to the Arduino for Milestone 4 is the microswitch at the bottom of our right clamping arm. This helps with the issue we had in the last milestone. We found it very difficult to do test runs because we didn't have an exact way to adjust the incline/decline angle on the mechanical arm. Since the stepper motor doesn't have a way to store a "home" location, it only counts steps from the previous location. Now, the microswitch will allow the arm to decline until the trigger is compressed. Then, the arm will be at the correct angle to be able to clamp and lift the box.

We also removed the ultrasonic sensor. Our first attempts required it, but it proved difficult because our left clamping arm obstructed the sensor's view. We decided to use the camera for our paper box identification. To avoid having the camera accidentally read the top label instead of the bottom, we moved the camera down. That way its point-of-view is stuck to the side april-tags of the boxes.

After experimentation, we scaled the Milestone 3 tag code and adjusted the depth perception of the camera to be able to detect the box and carry it to the nearest boundary. However, we kept the old milestone 3 tag code for navigation to the 1-3 april-tags.

### Code Overview

Due to how the robot's design is very right-side-heavy, it causes each motor to count its encoder ticks differently. This means that relying on encoder ticks to get places and remember where we are is unreliable. Therefore, we are forced to use online localization, seen in `navigation.ino`, to help us navigate across the arena. However, the same weight imbalance affects that as well, since the X and Y coordinates also rely on encoder ticks in a way. Overall, we have to have a constant zero point to know where we are at all times. That's why, in the main code, `tme441-milestone-4.ino`, after every box it grabs, it returns to its original starting point. After it returns, it runs online localization again to get its bearings.

Once it finds out where it is, it then begins its hunt for boxes. It scans in a 360-degree circle. It has a sorting filter to skip tags 1–3 and only accept tags 4–12. Once it detects a box, it drives up to it, stopping about 10 cm away from the camera. Because the arm is on the right side, we can't just grab it straight up; we have to line up the arm. That is why we offset the rotation by 15 degrees, then move forward and close the claws so that the block is in their grasp. Robot actions such as this can be found in `robot_actions.ino`.

After it successfully grabs the block, it raises it so that the camera can view the beautiful world we brought it into. I lied. It's kept in a lab, underground. Regardless, it then drives to the nearest boundary. Then, the claw does a slow 180-degree rotation to flip it. It descends slowly, lets go, backs up, and then resets its arm and servo locations. It backs up so that when it turns around to head back to its starting point, it doesn't accidentally take the block with it, which has happened multiple times. This is hardcoded behavior in `robot_actions.ino`.

It then returns to what it thinks is its starting point. Then, it initializes online localization to get its bearings straight again. It moves towards its actual starting point and then begins its hunt again. If it doesn't detect a block after completing another 360-degree scan, it then heads to the origin and stops.

### Mechanical Arm Zeroing

One thing that we struggled with is the zeroing of the servos and arms. Because the stepper motor isn't the strongest and the center of mass changes as it moves and adjusts, it loses track of where it is. Previously, we tried to count all its past movements and then make the necessary changes to return to "zero." However, the mass imbalance causes it to ascend faster and descend slower. Therefore, its true angle is incorrect.

*(Static figure here)*

To fix this, we attached a limit switch onto the claws. The code then lowers the arm until the limit switch is activated. It then raises the arm a little bit, and that becomes its grabbing position. Although an interrupt could be used for this, we decided not to because, when grabbing and releasing boxes, the limit switch can be accidentally triggered. Therefore, the code specifically looks for the limit switch only when it is zeroing. Then, it proceeds with box hunting.

Due to the low torque of the stepper motor, it most often wouldn't have enough strength to trigger the switch. To fix this, we adjusted the rotation to have the left claw lower, and a weight goes on there to keep the inertia clicking the switch. This weight doesn't have any other adverse side effects and doesn't affect the robot.

### Online Localization Issue

Another interesting bug was online localization messing up the return to origin. During our first runs, when it would return to the origin, it would, for some reason, go to (75, -50). I was baffled, and I couldn't figure it out. Then Minh told me, "Sometimes the online localization tags are placed too far, and it messes up."

I then retried. This time, the tags were pushed basically 2 cm inward so that their centers lay on the 150 cm × 150 cm boundary. It went through its process, and it worked! That was a bit frustrating, as having the three tags with such a small difference made such a big impact, but it works.

It's odd. I guess one way to fix this is to have the origin be a tag, or instead have the robot go to Tag 1, for example. Tag 1 can be pushed back a little to make room, but the code would then have to reflect this and tell the camera, "Hey, that specific tag is approximately X cm away from the origin, so just FYI, scale the online localization accordingly."

## Conclusion

Overall, Milestone 4 successfully builds upon our previous design by improving box detection, mechanical arm positioning, and navigation. The addition of the limit switch provided a more reliable method for zeroing the mechanical arm, while online localization allowed the robot to maintain its position throughout the arena. Although we encountered challenges with motor torque, weight distribution, and tag positioning, we were able to identify and address these issues. These improvements allowed the robot to locate, retrieve, flip, and remove blocks before returning to its starting position.