# Smart Surveillance and Rescue Rover (KPR)

## Project overview
A two-controller rover project. The ESP32-CAM provides the Wi-Fi access point,
web dashboard, live camera image, camera pan/tilt controls and an I2C gateway.
The Arduino Nano reads the listed sensors, drives the L298N motor controller,
counts wheel encoder pulses and returns telemetry to the ESP32-CAM.

## Controllers and responsibilities

### ESP32-CAM (AI-Thinker)
- Wi-Fi AP and browser dashboard
- Camera capture and `/camera` image endpoint
- Pan/tilt servo control on GPIO12 and GPIO13
- I2C master connection to Nano on GPIO14 (SDA) and GPIO15 (SCL)
- Sends F/B/L/R/S motor commands to Nano

### Arduino Nano
- DHT11 temperature and humidity
- MQ-6 raw gas sensor reading
- MPU6050 acceleration/gyro and calculated pitch/roll
- Left and right wheel encoder pulse counts
- L298N motor control
- I2C slave address `0x12`
- Telemetry sent as ASCII in 28-byte chunks

## Files
- `ROVER_MASTER_ESP32CAM.ino` — ESP32-CAM dashboard, camera and I2C master
- `ROVER_MASTER_NANO.ino` — Nano sensor and motor controller
- `README.md` — project documentation
- `components.txt` — components identified from the firmware
- `wiring_reference.txt` — pin-level wiring reference

## Communication integration
The Nano firmware uses I2C address `0x12`. The ESP32-CAM requests telemetry
chunks by writing chunk indexes `0..11`, then reads up to 28 bytes per chunk.
Motor commands are sent as `0xFF` followed by one ASCII command character:
`F`, `B`, `L`, `R`, or `S`.

The ESP32-CAM code in this repository has been adapted to read this chunked
ASCII format. The previous ESP32-CAM draft expected a 20-byte binary structure,
which did not match the uploaded Nano firmware.

## Hardware connections
See `wiring_reference.txt`. Use a bidirectional I2C logic-level shifter between
the 5V Nano I2C bus and the 3.3V ESP32-CAM I2C pins. Connect grounds together.
Do not connect the Nano's 5V I2C signals directly to ESP32-CAM GPIO pins.

## Required libraries / packages
### Arduino Nano
- DHT sensor library
- Adafruit MPU6050
- Adafruit Unified Sensor
- Wire (Arduino core)

### ESP32-CAM
- ESP32 Arduino board package with camera support
- ESP32Servo
- Wire, WiFi, WebServer (ESP32 core)

## Important scope notes
- This firmware version has no ultrasonic sensor, obstacle detection, scanning
  servo, GPS, or battery-voltage telemetry.
- The ESP32-CAM dashboard may contain display labels for future features; only
  values actually sent by the Nano firmware should be treated as live data.
- MQ-6 output is a raw ADC reading, not calibrated gas concentration in ppm.
- Encoder values are pulse counts, not distance or speed until calibrated.
- The Nano code's encoder pins A2/A3 and analog MQ-6 pin A0 are as declared in
  the source. Check the actual sensor/module wiring before powering on.
- The Nano sketch uses a 700 ms motor-command timeout. Keep sending hold
  commands while a direction is pressed; otherwise the Nano stops the motors.

## Before first power-up
1. Verify every connection against your physical build and board variant.
2. Check motor driver and motor supply polarity/current ratings.
3. Use a level shifter on Nano-to-ESP32 I2C lines.
4. Power servos from a suitable regulated supply, not an ESP32 GPIO.
5. Test with wheels lifted and a clear emergency stop/power disconnect.
6. Compile both sketches with the selected board packages and installed libraries.

## Project author
Karuppasamy Azhagar — Electronics and Communication Engineering.

## Credits
List any third-party libraries, example code, or external project sources used
in the project, with their respective license notices.
