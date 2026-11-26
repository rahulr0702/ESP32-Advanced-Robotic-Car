# ESP32 Advanced Robotic Car

An ESP32-powered wireless robotic car controlled through a USB gamepad using a Python-based laptop controller and UDP communication.

## Overview

This project explores embedded systems, wireless communication, real-time motor control, and robotics through the development of a remotely controlled robotic vehicle.

The system uses an ESP32 microcontroller as its main processing unit, a TB6612FNG dual motor driver for differential motor control, and a Python application to translate gamepad inputs into wireless movement commands.

The project aims to combine conventional RC-car functionality with programmable driving modes, stunts, and autonomous movement experiments.

## System Architecture

**Laptop → Python Controller → Wi-Fi → UDP → ESP32 → Motor Driver → DC Motors**

### Main Modules

1. **Gamepad Input Module**
   - Reads joystick axes and button inputs.
   - Processes steering, throttle, and auxiliary controls.

2. **Wireless Communication Module**
   - Uses Wi-Fi connectivity.
   - Transmits binary control packets over UDP.
   - Supports real-time communication between laptop and ESP32.

3. **Embedded Control Module**
   - Processes incoming control packets.
   - Handles driving modes and motor commands.
   - Implements safety and communication timeout mechanisms.

4. **Motor Control Module**
   - Uses differential drive.
   - Controls motor direction and speed using PWM.
   - Supports forward, reverse, and turning operations.

5. **Advanced Features**
   - Sport and drift driving modes.
   - Turbo/boost functionality.
   - Programmable movement sequences.
   - Autonomous movement experiments.
   - Path recording and playback experiments.

## Hardware Components

- ESP32 development board
- TB6612FNG dual-channel motor driver
- DC geared motors
- Battery power supply
- DC-DC boost converter
- Robotic car chassis
- USB gamepad
- Laptop

## Software and Technologies

- C++ / Arduino framework
- Python 3
- Pygame
- Wi-Fi
- UDP socket communication
- PWM motor control
- FreeRTOS (where implemented)

## Communication Protocol

The laptop controller encodes joystick information into binary packets and transmits them to the ESP32 using UDP.

The firmware validates and processes incoming packets before generating motor-control commands.

## Project Status

**Development and testing phase.**

Basic wireless gamepad control has been implemented and tested. Advanced driving modes and autonomous features are experimental and subject to further validation.

## Safety

- Motor power and ESP32 logic power must be regulated appropriately.
- Common ground is required between the controller and motor driver.
- Motor supply voltage must remain within the motor driver's specifications.
- Wi-Fi credentials must not be committed to the public repository.

## Future Development

- Improved drift physics.
- Advanced joystick mapping.
- Programmable stunt sequences.
- Autonomous geometric movement.
- Path recording and playback.
- Improved failsafe and telemetry systems.
- Hardware optimisation and higher-performance motors.

## Author

Developed as a personal robotics and embedded systems engineering project.
