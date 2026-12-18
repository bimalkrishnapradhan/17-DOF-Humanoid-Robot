# 16-DOF Humanoid Robot

An ESP32-S3-based humanoid robot project using 16 MG995 servo motors, a PCA9685 16-channel PWM controller, and synchronized motion routines.

> **Project status:** Development prototype. Motion routines and servo limits must be validated on the physical robot before unrestricted operation.

## Features

- 16-channel servo control through a PCA9685 at I2C address `0x40`
- 50 Hz servo PWM
- Smoothstep interpolation for coordinated joint movement
- Standing-pose calibration and persistence using LittleFS
- Left- and right-side stance, staged leg lifting, and a basic walking sequence
- Gestures: wave, hands up, clap, flying action, and hip pose
- Full-body actions: ape movement, sitting, zigzag, bowing, side shake, and hip shake
- Leg actions: single-leg lift and ball-kick routines
- Directional routines: turn and side-step left/right
- Serial command interface for motion control and live calibration
- PCA9685 OE pin used to disable servo outputs

## Hardware

| Component | Configuration |
|---|---|
| Main controller | ESP32-S3 |
| Servo motors | 16 × MG995 |
| PWM controller | PCA9685, I2C address `0x40` |
| I2C SDA | GPIO 8 |
| I2C SCL | GPIO 9 |
| PCA9685 OE | GPIO 10 |
| Servo frequency | 50 Hz |
| Pulse range configured in firmware | 500–2500 µs |
| On-board pose storage | ESP32-S3 LittleFS |

### Servo channel mapping

| PCA9685 channel | Joint |
|---:|---|
| 0 | Left hip yaw |
| 1 | Left hip roll |
| 2 | Left hip pitch |
| 3 | Left knee pitch |
| 4 | Left ankle pitch |
| 5 | Left ankle roll |
| 6 | Right hip yaw |
| 7 | Right hip roll |
| 8 | Right hip pitch |
| 9 | Right knee pitch |
| 10 | Right ankle pitch |
| 11 | Right ankle roll |
| 12 | Left shoulder pitch |
| 13 | Left shoulder roll (reversed output mapping) |
| 14 | Right shoulder pitch |
| 15 | Right shoulder roll |

## Software requirements

- Arduino IDE or compatible Arduino build environment
- ESP32 board support package
- `Adafruit PWM Servo Driver Library`
- `LittleFS` support for the selected ESP32 board package
- `Wire` and `Arduino` core libraries (provided by the Arduino environment)

Select the correct ESP32-S3 board and serial port before uploading. Confirm the I2C pins and board variant match your hardware.

## Getting started

1. Connect the PCA9685 to the ESP32-S3 using the SDA, SCL, power, and ground connections appropriate for your board.
2. Connect each servo signal wire to its mapped PCA9685 channel.
3. Provide the servos with a separate, adequately rated servo power supply. Do **not** power 16 MG995 servos from the ESP32 board's 5 V pin or the PCA9685 logic supply.
4. Connect the servo-supply ground, PCA9685 ground, and ESP32 ground together.
5. Install the required Arduino libraries.
6. Open `firmware/Humanoid_Robot.ino`, select the correct board and port, then compile and upload.
7. Open Serial Monitor at **115200 baud** and use a line ending that sends a newline.
8. Begin with the robot safely supported and test one servo at a time before running whole-body motions.

## Serial commands

Type `menu` or `help` in Serial Monitor to print the firmware menu.

### Balance and walking

- `stand`
- `tiltl`, `tiltr`
- `leftbal`, `rightbal`
- `walk 2` (example: perform two gait cycles)

### Gestures and actions

- `sayhi`
- `handsup`
- `clap`
- `fly`
- `hippose`
- `ape`
- `sit`
- `zigzag`
- `bow`, `rbow`, `lbow`
- `sideshake`, `hipshake`
- `legupr`, `legupl`
- `kickr`, `kickl`
- `turnr 3`, `turnl 3`
- `mover 3`, `movel 3`
- `bendup`, `pushup`

### Timing adjustments

Examples:

- `tilttime 2500`
- `settle 1000`
- `lifttime 1200`
- `planttime 1500`
- `speed 700`

### Servo calibration

Select a channel, then set its angle:

```text
m0
rot90
```

Save the standing-pose values to LittleFS with:

```text
save
```

Restore the firmware's default standing angles with:

```text
resetstand
```

Other useful commands:

- `status` — print current standing angles and timing/stance settings
- `relax` — set PCA9685 OE high to disable servo outputs
- `menu` — print all supported commands

## Safety and calibration notes

- MG995 servos can draw substantial current, especially when several joints move or stall. Size the battery, regulator, wiring, connectors, and distribution board for the expected peak current.
- Use a fuse and a readily accessible physical power disconnect. Keep hands and objects clear of joints during testing.
- Secure the robot or support its body before testing balance, walking, kicks, or other motions.
- Verify each servo's mechanical direction, neutral position, travel limits, and linkage clearance. The firmware's angle limits are software limits, not proof that the mechanism is mechanically safe.
- The firmware configures a 500–2500 µs pulse range. Confirm that this range is suitable for each individual servo before using the full range.
- The `relax` command disables PWM outputs; it is not a substitute for a physical emergency power cutoff.
- `LittleFS.begin(true)` may format the filesystem if mounting fails. Keep a backup of calibration values.

## Repository layout

```text
16-DOF-Humanoid-Robot/
├── README.md
├── .gitignore
├── firmware/
│   └── Humanoid_Robot.ino
├── hardware/
│   └── components.md
├── documentation/
├── images/
└── demo/
    └── video_links.md
```

## Project media

Add your own robot photographs, wiring diagrams, and demonstration video links to the `images/` and `demo/` folders.

## Contributions

Suggestions, bug reports, and improvements are welcome. Please include the board version, wiring details, and steps to reproduce any issue.
