
# Communication Protocol

## 1. Overview

The robotic car uses Wi-Fi communication and the User Datagram Protocol (UDP) to receive movement commands from a laptop.

The laptop runs a Python application using Pygame to read inputs from an Xbox 360 controller.

The ESP32 receives these commands and controls the TB6612FNG motor driver.

## 2. Communication Architecture

The communication follows this sequence:

1. The laptop connects to the same Wi-Fi network as the ESP32.
2. The Python controller reads the Xbox 360 controller inputs.
3. The Python application converts the inputs into throttle and steering values.
4. The commands are transmitted to the ESP32 using UDP.
5. The ESP32 processes the received values.
6. The ESP32 calculates the required motor speeds.
7. The TB6612FNG drives the two DC motors.

## 3. Network Configuration

| Parameter | Value |
|---|---|
| Communication | Wi-Fi |
| Protocol | UDP |
| UDP Port | 4210 |
| Controller | Python + Pygame |
| Main Controller | ESP32 |
| Default Transmission Rate | 50 Hz |
| Failsafe Timeout | 500 ms |

## 4. UDP Packet Format

The Python controller sends data in the following format:

D,throttle,steering

Example:

D,0.750,-0.200

Where:

- D identifies a drive command.
- throttle represents forward or reverse movement.
- steering represents left or right steering.

Both throttle and steering values range from -1.0 to +1.0.

## 5. Motor Speed Calculation

The ESP32 uses differential motor control.

The motor speeds are calculated using:

Left Motor = Throttle + Steering

Right Motor = Throttle - Steering

The calculated values are scaled to the PWM range of 0 to 255, including negative values for reverse movement.

## 6. Communication Failsafe

A communication failsafe is implemented to prevent uncontrolled movement.

If the ESP32 does not receive a valid movement packet for 500 milliseconds:

- Both motor PWM outputs are set to zero.
- Both motor direction inputs are set LOW.
- The motors stop.

## 7. Communication Limitations

- UDP does not guarantee packet delivery.
- Packet loss may occur due to Wi-Fi interference.
- Both devices must be connected to the same network.
- The ESP32 IP address must be configured correctly in the Python controller.

## 8. Future Improvements

- Bidirectional communication.
- Motor speed telemetry.
- Connection status monitoring.
- Improved packet validation.
- Wireless configuration of control parameters.
