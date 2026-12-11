# TeamAA3 - JJP Robotics

TME 441 Milestone 4 — code only, no report

## Members

- Joshua Klymenko
- Paulina Van Volkenburg
- Jesus Torres-Sierra

## Assignment

[Dr. Ford's original assignment repo](https://github.com/dashdotrobot/tme441-milestone-4)

The new addition to the Arduino for Milestone 4 is the microswitch at the bottom of our right clamping arm; this helps with the issue we had in the last milestone. We found it very difficult to do test runs because we didn't have an exact way to adjust the incline/decline angle on the mechanical arm. Since the stepper motor doesn't have a way to store a "home" location, it only counts steps from the previous location. Now, the microswitch will allow the arm to decline until the trigger is compressed; then the arm will be at the correct angle to be able to clamp and lift the box.
We also removed the ultrasonic sensor; our first attempts required it, but it proved difficult because our left clamping arm obstructed the sensor's view. We decided to use the camera for our paper box identification. 
After experimentation, we scaled the Milestone 3 code and scaled the depth perception of the camera to be able to detect the box and carry it to the nearest boundary. 

CODE explanation:



