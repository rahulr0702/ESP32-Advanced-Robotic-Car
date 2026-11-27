
# Pin Connections

## ESP32 to TB6612FNG Motor Driver

| ESP32 Pin | TB6612FNG Pin | Description |
|---|---|---|
| GPIO 25 | PWMA | Right motor PWM speed control |
| GPIO 26 | AIN1 | Right motor direction input 1 |
| GPIO 27 | AIN2 | Right motor direction input 2 |
| GPIO 14 | PWMB | Left motor PWM speed control |
| GPIO 32 | BIN1 | Left motor direction input 1 |
| GPIO 33 | BIN2 | Left motor direction input 2 |
| GPIO 13 | STBY | Motor driver standby control |
| 3V3 | VCC | Motor driver logic supply |
| GND | GND | Common ground |

## Motor Connections

| TB6612FNG Pin | Connection |
|---|---|
| A01 | Right motor terminal 1 |
| A02 | Right motor terminal 2 |
| B01 | Left motor terminal 1 |
| B02 | Left motor terminal 2 |

## Power Connections

| Component | Connection |
|---|---|
| Battery positive | Motor driver VM |
| Battery negative | Common GND |
| ESP32 GND | Common GND |
| ESP32 3V3 | TB6612FNG VCC |

## Notes

- The ESP32 communicates with the laptop using Wi-Fi UDP.
- The TB6612FNG controls two DC motors.
- PWM signals control motor speed.
- Direction pins control motor rotation.
- STBY must be HIGH to enable the motor driver.
- All components must share a common ground.
