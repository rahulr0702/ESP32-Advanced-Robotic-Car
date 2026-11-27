
# Operating Modes

## 1. Overview

The current robotic car firmware supports basic wireless movement using an Xbox 360 controller.

The Python application reads joystick inputs and sends movement commands to the ESP32.

## 2. Forward Movement

- Move the right analog stick upwards.
- The throttle value becomes positive.
- Both motors rotate in the forward direction.
- Motor speed depends on the joystick position.

## 3. Reverse Movement

- Move the right analog stick downwards.
- The throttle value becomes negative.
- Both motors rotate in the reverse direction.
- Motor speed depends on the joystick position.

## 4. Left Steering

- Move the left analog stick towards the left.
- The steering value changes.
- The differential drive algorithm adjusts the left and right motor speeds.
- The vehicle turns towards the left.

## 5. Right Steering

- Move the left analog stick towards the right.
- The steering value changes.
- The differential drive algorithm adjusts the motor speeds.
- The vehicle turns towards the right.

## 6. In-Place Rotation

- Keep the throttle stick centred.
- Move the steering stick towards either direction.
- The two motors rotate in opposite directions.
- The vehicle rotates around its centre.

## 7. Variable Speed Control

The joystick position determines the requested motor speed.

The ESP32 converts the calculated motor speed into PWM values.

The PWM output ranges from 0 to 255.

## 8. Communication Failsafe

The ESP32 monitors incoming UDP packets.

If no valid movement command is received for 500 milliseconds, both motors are stopped.

## 9. Planned Operating Modes

The following features are potential future developments and are not implemented in the current firmware:

- Drift mode.
- Boost mode.
- Sport and precision driving modes.
- Stunt combinations.
- Autonomous navigation.
- Path recording.
- Path playback.
- Shape-based movement.
