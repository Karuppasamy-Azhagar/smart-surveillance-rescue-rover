# IoT-Based Smart Surveillance and Rescue Rover

A two-controller rover prototype that combines an ESP32-CAM camera and Wi-Fi dashboard with an Arduino Nano for sensor acquisition, motor control and telemetry. The two boards have separate responsibilities and exchange data over an I²C connection.

## System Architecture

### ESP32-CAM – Camera and Dashboard

- Creates the Wi-Fi access point and serves the browser dashboard.
- Captures camera images through the camera endpoint.
- Provides camera pan/tilt servo control.
- Acts as the I²C master for communication with the Arduino Nano.
- Sends movement commands to the Nano.

### Arduino Nano – Sensors and Motor Control

- Reads DHT11 temperature and humidity.
- Reads the MQ-6 analog gas-sensor output.
- Reads MPU6050 motion data and calculates pitch/roll.
- Counts left and right wheel encoder pulses.
- Controls the L298N motor driver.
- Responds as I²C slave at address `0x12`.

## Main Features

- Browser-based Wi-Fi dashboard.
- Camera image viewing through ESP32-CAM.
- Remote rover movement commands.
- Pan/tilt camera positioning.
- Temperature and humidity monitoring.
- Raw gas-sensor reading display.
- IMU-based motion and orientation readings.
- Wheel encoder pulse telemetry.

## Repository Files

- `ROVER_MASTER_ESP32CAM.ino` — ESP32-CAM camera, dashboard and I²C master firmware.
- `ROVER_MASTER_NANO.ino` — Arduino Nano sensor and motor-control firmware.
- `components.txt` — component inventory.
- `README.md` — project documentation.

## Inter-Board Communication

The Nano firmware uses I²C address `0x12`. The ESP32-CAM requests telemetry in indexed chunks and reads up to 28 bytes per chunk. Movement commands are sent using a command prefix followed by one of the ASCII direction characters: `F`, `B`, `L`, `R` or `S`.

The ESP32-CAM firmware is adapted to read the chunked ASCII telemetry format produced by the Nano firmware.

## Hardware and Electrical Notes

Refer to the actual firmware pin definitions and your physical wiring before assembly. The Nano uses 5V logic while ESP32-CAM GPIO is 3.3V logic. Use a suitable bidirectional I²C logic-level shifter between the boards and connect their grounds together. Power servos and motors through appropriately rated supplies and driver circuits, not from microcontroller GPIO pins.

## Scope and Measurement Limitations

- This firmware version does **not** include an ultrasonic sensor, obstacle detection, scanning servo, GPS or battery-voltage telemetry.
- MQ-6 readings are raw ADC values, not calibrated gas concentration in ppm.
- Encoder readings are pulse counts; distance and speed require calibration.
- A dashboard label alone does not confirm that a sensor is connected or functioning.
- Verify the exact wiring, power supply and board configuration before operation.

## Setup and Testing

1. Open each firmware file with the appropriate board selected in Arduino IDE.
2. Install the libraries required by the corresponding sketch.
3. Check the ESP32-CAM and Nano pin mappings against the physical build.
4. Verify the I²C level shifter and common ground.
5. Upload the Nano and ESP32-CAM firmware to their respective boards.
6. Test camera, sensor readings, communication and motor control separately.
7. Test motor movement with the wheels lifted and a power disconnect available.

## Project Author

Karuppasamy Azhagar — Second-Year B.E. Electronics and Communication Engineering Student.

## Source-Code GPIO Pin Mapping

These assignments are extracted from the two firmware files in this repository. They are the code's pin definitions; check the exact board variants and physical wiring before powering the rover.

### ESP32-CAM (AI-Thinker) — camera and dashboard

| Function | GPIO |
|---|---:|
| Camera PWDN / RESET | 32 / -1 |
| Camera XCLK | 0 |
| Camera SIOD / SIOC | 26 / 27 |
| Camera Y9 / Y8 / Y7 / Y6 | 35 / 34 / 39 / 36 |
| Camera Y5 / Y4 / Y3 / Y2 | 21 / 19 / 18 / 5 |
| Camera VSYNC / HREF / PCLK | 25 / 23 / 22 |
| Camera pan servo | 12 |
| Camera tilt servo | 13 |
| I²C SDA to Nano level shifter | 14 |
| I²C SCL to Nano level shifter | 15 |
| Nano I²C address | `0x12` |

### Arduino Nano — sensor and motor controller

| Function | Nano pin |
|---|---:|
| DHT11 data | D2 |
| L298N IN4 / ENA / ENB / IN1 / IN2 / IN3 | D4 / D5 / D6 / D7 / D8 / D9 |
| MQ-6 analog output | A0 |
| Left / right encoder signal | A2 / A3 |
| I²C SDA / SCL | A4 / A5 |
| I²C address | `0x12` |

**Electrical note:** Arduino Nano uses 5V logic and ESP32-CAM GPIO uses 3.3V logic. The source documentation specifies a bidirectional I²C level shifter between the boards and a shared ground. Motor and servo supplies must be appropriately rated and must not be drawn from GPIO pins.

## Circuit Diagram

![Smart surveillance and rescue rover circuit diagram](circuit-diagram.png)

[Open circuit diagram](circuit-diagram.png)

## Real-Time Working Images

![Smart surveillance and rescue rover real-time working image](REAL%20TIME%20IMAGES%20(1).jpeg)
