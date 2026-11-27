
# Troubleshooting Guide

## 1. ESP32 Does Not Connect to Wi-Fi

### Possible Causes

- Incorrect Wi-Fi SSID.
- Incorrect Wi-Fi password.
- Hotspot is unavailable.
- Wi-Fi compatibility issues.

### Solutions

1. Verify the SSID in the ESP32 firmware.
2. Check the Wi-Fi password.
3. Ensure the hotspot is active.
4. Restart the ESP32.
5. Check the Serial Monitor for connection messages.

## 2. Python Cannot Communicate with ESP32

### Possible Causes

- Incorrect ESP32 IP address.
- Incorrect UDP port.
- Laptop and ESP32 connected to different networks.
- Firewall blocking communication.

### Solutions

1. Check the IP address printed in the ESP32 Serial Monitor.
2. Update ESP32_IP in controller.py.
3. Confirm both devices use the same Wi-Fi network.
4. Check that UDP port 4210 is configured on both devices.
5. Check firewall settings.

## 3. Xbox Controller Is Not Detected

### Possible Causes

- Controller is not connected.
- Missing Pygame installation.
- Controller driver issues.

### Solutions

1. Connect the Xbox 360 controller.
2. Run:

   python -m pip install -r requirements.txt

3. Restart the Python application.
4. Check whether the controller is detected by the operating system.

## 4. Motors Do Not Move

### Possible Causes

- Motor power supply is disconnected.
- Incorrect motor driver wiring.
- STBY is LOW.
- Incorrect GPIO configuration.
- Missing common ground.

### Solutions

1. Verify the motor supply.
2. Check the TB6612FNG connections.
3. Confirm STBY is HIGH during normal operation.
4. Verify the GPIO assignments.
5. Confirm all grounds are connected together.

## 5. Motors Rotate in the Wrong Direction

### Possible Causes

- Motor terminals are connected with reversed polarity.
- Motor direction inversion is required.

### Solutions

1. Check the motor terminal connections.
2. Verify the direction-control logic.
3. Adjust the corresponding motor inversion setting in the ESP32 firmware.

## 6. Robotic Car Stops Unexpectedly

### Possible Causes

- Wi-Fi signal interruption.
- UDP packet loss.
- Laptop sleep or application interruption.
- Controller disconnection.

### Solutions

1. Check Wi-Fi connectivity.
2. Verify the Python controller is running.
3. Check the ESP32 IP address.
4. Reconnect the gamepad if necessary.

Note: The firmware intentionally stops the motors when valid UDP packets are not received for 500 milliseconds.

## 7. ESP32 Overheating

### Possible Causes

- Incorrect power connections.
- Short circuits.
- Damaged components.
- Incorrect voltage supply.

### Solutions

1. Disconnect all power immediately.
2. Do not continue operating an overheating ESP32.
3. Inspect the wiring for short circuits.
4. Verify the power supply voltage.
5. Test with a known-good replacement board only after the wiring has been checked.

## 8. General Maintenance

- Inspect motor connections regularly.
- Check battery condition.
- Keep wiring secure.
- Avoid short circuits.
- Verify the motor driver temperature during testing.
- Disconnect the battery when the robotic car is not in use.
