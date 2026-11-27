
# System Architecture

## 1. Introduction

The ESP32 Wireless Robotic Car is a two-wheel-drive robotic vehicle controlled wirelessly using an Xbox 360 controller connected to a laptop.

The system combines embedded programming, wireless communication, motor control and Python-based user input processing.

## 2. Main System Components

### 2.1 Xbox 360 Controller

The Xbox 360 controller provides the user interface for operating the robotic car.

- Left analog stick controls steering.
- Right analog stick controls forward and reverse movement.
- Analog inputs provide variable control values.

### 2.2 Python Controller Application

The Python application runs on the laptop.

It uses:

- Python 3 for application logic.
- Pygame for controller input detection.
- UDP sockets for wireless communication.

The application reads joystick inputs and transmits throttle and steering commands to the ESP32.

### 2.3 ESP32 Microcontroller

The ESP32 acts as the main processing unit.

Its responsibilities include:

- Connecting to the Wi-Fi network.
- Receiving UDP packets.
- Processing movement commands.
- Calculating left and right motor speeds.
- Generating PWM signals.
- Managing motor direction.
- Implementing communication failsafe protection.

### 2.4 TB6612FNG Motor Driver

The TB6612FNG is a dual H-bridge motor driver.

It controls two DC motors independently.

Its functions include:

- Controlling motor direction.
- Controlling motor speed using PWM.
- Driving the left and right motors.
- Enabling and disabling motor operation through STBY.

### 2.5 DC Motors

Two DC motors provide the movement of the robotic vehicle.

- Channel A controls the right motor.
- Channel B controls the left motor.

Differential motor speeds allow the vehicle to move forward, reverse and turn.

## 3. System Workflow

1. The user operates the Xbox 360 controller.
2. The Python application reads the analog stick positions.
3. The input values are converted into throttle and steering commands.
4. UDP packets are transmitted over Wi-Fi.
5. The ESP32 receives and processes the commands.
6. Differential drive calculations determine the motor speeds.
7. PWM and direction signals are sent to the TB6612FNG.
8. The motor driver controls the DC motors.

## 4. Hardware Architecture

| Component | Function |
|---|---|
| ESP32 | Main microcontroller |
| TB6612FNG | Dual motor driver |
| DC Motor 1 | Right-side movement |
| DC Motor 2 | Left-side movement |
| Battery | Power supply |
| Laptop | Runs the controller application |
| Xbox 360 Controller | User input device |

## 5. Software Architecture

| Software | Purpose |
|---|---|
| Arduino IDE | ESP32 firmware development |
| C++ | Embedded programming |
| Python 3 | Controller application |
| Pygame | Gamepad input processing |
| UDP Socket | Wireless communication |

## 6. Safety Mechanism

A communication timeout is implemented in the ESP32 firmware.

When valid commands are no longer received within the configured timeout, the motor outputs are disabled.

## 7. Future Development

Possible improvements include:

- Autonomous navigation.
- Path recording and playback.
- Advanced driving modes.
- Drift control.
- Real-time telemetry.
- Improved motor control algorithms.
