# DIY Flight Controller

A quadcopter flight controller written from scratch. It currently runs on the
**ESP32-S3**, with ports to other microcontrollers planned. It flies an F330-class
quad (Flamewheel style) in **angle (self-level) mode**. It comes with a
browser-based configurator, similar in spirit to the Betaflight Configurator.

> ⚠️ **Experimental hobby firmware.** Always test with the **propellers removed**
> first. Fly tethered or in a large open space, away from people.

## Features

- **1 kHz control loop** on its own CPU core: Mahony attitude filter → angle loop → rate PID → quad-X mixer
- **IMU:** MPU6500 / MPU9250 over SPI, or MPU6050 over I2C, detected automatically.
  Data-ready interrupt when wired, 2 kHz polling otherwise.
- **Calibration:** gyro at boot, 6-position accelerometer, level trim.
  Each calibration is tied to the chip it was made on.
- **Gyro filtering:** a dynamic notch filter (FFT on the second core, up to 3 notches
  per axis) tracks motor/prop vibration, plus a yaw low-pass filter
- **Motors:** DShot300 output through the RMT peripheral
- **Receiver:** CRSF input, with the pin and baud rate detected automatically
- **Safety:**
  - arming checks
  - a failsafe that rides out short dropouts (levels and holds throttle), then disarms
  - crash/flip auto-disarm
  - a props-off motor test
- **Blackbox:** the last 4 s of every flight are saved to flash, with the disarm
  reason and radio dropout statistics
- **RGB status LED:** error and status colour codes, plus 14 selectable in-flight
  light patterns
- **Configurator** (`configurator/index.html`): a single HTML file using Web Serial
  (Chrome/Edge). Tabs: 3D attitude view, calibration wizard, receiver, motor test,
  sensor plots, settings, PID tuning, lighting, console.

## Hardware

| Function | GPIO |
|---|---|
| IMU SPI (MPU6500): SCK / MOSI / MISO / CS | 13 / 12 / 9 / 3 |
| IMU I2C (MPU6050): SDA / SCL | 11 / 13 |
| IMU data-ready interrupt (optional) | 46 |
| Motors M1 rear-right / M2 front-right / M3 rear-left / M4 front-left | 4 / 5 / 6 / 7 |
| CRSF receiver (auto-detected on either pin) | 16 / 17 |
| RGB status LED (WS2812) | 48 (or 38, selectable) |

Motor order and spin directions follow Betaflight's quad-X layout. All pins are in
`config.h`.

## Building and flashing

Use the Arduino IDE 2.x or `arduino-cli` with the **esp32** board package
(developed on core 4.0.0), board **ESP32S3 Dev Module**:

```sh
arduino-cli compile --fqbn esp32:esp32:esp32s3 .
arduino-cli upload  --fqbn esp32:esp32:esp32s3 -p /dev/ttyACM0 .
```

## Configurator

Open `configurator/index.html` in Chrome or Edge, click **Connect**, and pick the
board's serial port (115200 baud). Settings are applied live. **Save** stores them
in flash.

## First-time setup (props off)

1. **Setup tab:** check the 3D model follows the quad. If an axis moves the wrong way,
   change *Board orientation*.
2. **Calibration tab:** run the 6-position accelerometer calibration.
3. **Receiver tab:** check the stick directions, and set the arm switch channel and threshold.
4. **Motors tab:** test each motor's position and spin direction.
5. **Arm test:** arm with the switch, check that throttle and self-levelling respond
   correctly, then turn the transmitter off to check the failsafe.
6. Mount the board, run **Set level** on a flat floor, then do a tethered first hover.

## Source layout

| File | Purpose |
|---|---|
| `FlightController.ino` | setup, flight task (1 kHz) |
| `imu.*` | IMU driver (SPI/I2C), gyro bias, accel capture |
| `attitude.*` | Mahony attitude filter |
| `calib.*` | calibration storage, 6-position sphere fit |
| `control.*` | angle loop, rate PID, mixer, blackbox |
| `filters.*` | dynamic notch, low-pass filters |
| `arming.*` | arming checks, failsafe, crash detection, motor test |
| `motors.*` | DShot300 output |
| `rc.*` | CRSF receiver |
| `led.*`, `ledpatterns.*` | status LED and light patterns |
| `params.*` | settings table (drives the configurator UI) |
| `console.*` | serial protocol and text console |
