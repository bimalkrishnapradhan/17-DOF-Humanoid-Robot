# Hardware components

| Component | Quantity | Notes |
|---|---:|---|
| ESP32-S3 development board | 1 | Main controller |
| MG995 servo motor | 16 | Humanoid joints |
| PCA9685 16-channel PWM driver | 1 | I2C address 0x40 |
| Servo power supply / battery system | 1 | Must be sized for servo peak current |
| Power distribution and protection | As required | Use suitable wire gauge, connectors, and fuse |
| Mechanical frame and linkages | As required | Check clearances and joint travel |

## Connections configured in firmware

- ESP32-S3 GPIO 8: I2C SDA
- ESP32-S3 GPIO 9: I2C SCL
- ESP32-S3 GPIO 10: PCA9685 OE
- PCA9685 address: 0x40

The exact power wiring depends on the selected ESP32-S3 board and power system. Keep servo power separate from logic power and connect grounds together.
