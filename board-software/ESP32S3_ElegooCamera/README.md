# ELEGOO camera firmware port for ESP32-S3

This directory contains a port of the ELEGOO Smart Robot Car V4 camera
firmware for the current Espressif `arduino-esp32` framework.

## Goal

From a host PC, over Wi-Fi:

1. Connect to the robot's ESP32.
2. View camera snapshots or a live stream.
3. Send driving commands to the Arduino UNO.
4. Receive UNO responses, heartbeat messages, and MPU6050 data.

The TCP protocol must remain compatible with:

```text
src/elegoo_robot_car4/car.py
```

The ESP32 control socket is TCP port `100`.

## Source and porting strategy

The original ELEGOO firmware is located under:

```text
ELEGOO Smart Robot Car Kit V4.0 2023.02.01/.../ESP32_CameraServer_AP_20220120
```

The port uses Espressif's current CameraWebServer example as the camera HTTP
server base:

```text
../arduino-esp32/libraries/ESP32/examples/Camera/CameraWebServer
```

The old ELEGOO `app_httpd.cpp` was not reused because it depends on the
obsolete headers:

```cpp
#include "fd_forward.h"
#include "fr_forward.h"
```

Face detection and recognition are not required by the PC control software and
are therefore omitted.

## Files

| File | Purpose |
|---|---|
| `ESP32S3_ElegooCamera.ino` | ESP32 setup, Wi-Fi, TCP socket, and UNO serial bridge |
| `app_httpd.cpp` | Current Espressif camera HTTP server |
| `camera_index.h` | Current camera web UI |
| `camera_pins.h` | Camera GPIO mapping |
| `board_config.h` | Selected camera model |
| `CameraWebServer_AP.h.in` | Wi-Fi configuration template |
| `partitions.csv` | Partition layout copied from the current example |

## Wi-Fi configuration

From the repository root:

```bash
just s3-camera-config
```

This creates the ignored file:

```text
CameraWebServer_AP.h
```

Do not commit that generated file because it contains the router password.

## Arduino IDE settings

For an ESP32-S3:

```text
Board: ESP32S3 Dev Module
Port: /dev/ttyACM0
Partition Scheme: Huge APP (3MB No OTA/1MB SPIFFS)
USB Mode: Hardware CDC and JTAG
USB CDC On Boot: Enabled
```

Select PSRAM according to the complete module marking:

```text
R2 suffix: QSPI PSRAM
R8 suffix: OPI PSRAM
No R suffix: no PSRAM
```

PSRAM is recommended for stable camera streaming. The firmware has a
lower-memory fallback, but resolution and reliability may be reduced without
PSRAM.

## Upload procedure

Before retrying a build after changing the board, framework version, or
partition settings, close Arduino IDE and clear its temporary build caches:

```bash
rm -rf /tmp/arduino_cache_*
rm -rf /tmp/arduino_build_*
```

This is especially useful with old Arduino IDE 1.x installations, whose
`arduino-builder` include cache can crash during a subsequent compilation.
Arduino IDE 2.x is preferred.

1. Remove the ESP32 camera board from the robot.
2. Connect its USB-C data port directly to the PC.
3. Close Serial Monitor and other serial programs.
4. Select the `/dev/ttyACM*` port created by the ESP32.
5. Start upload.
6. If upload remains at `Connecting...`, hold `BOOT`, press and release
   `EN/RESET`, then release `BOOT`.

The firmware serial diagnostic speed is **115200 baud**.
The UNO link on `Serial2` is **9600 baud**.

To monitor the ESP32 from Linux:

```bash
minicom -D /dev/ttyACM0 -b 115200 -o
```

## Runtime endpoints

After boot, the ESP32 prints the Wi-Fi address:

```text
WiFi connected, IP: 192.168.x.x
```

The current camera server provides:

```text
http://ROBOT_IP/              # camera web UI
http://ROBOT_IP/capture      # JPEG snapshot
http://ROBOT_IP:81/stream    # MJPEG stream
```

The robot-control socket is:

```text
ROBOT_IP:100
```

The Python package uses `/capture` and TCP port `100`.

The firmware also advertises the mDNS hostname:

```text
elegoo-car.local
```

For example:

```bash
ping elegoo-car.local
elegoo-smartcar-control --robot-ip elegoo-car.local
```

If `.local` name resolution is unavailable on the host, use the numeric IP
printed by the ESP32 instead.

## Camera GPIO status

`camera_pins.h` contains the ESP32-S3-EYE-compatible camera wiring used by the
ELEGOO ESP32S3-Camera-V1.0 design.
The ESP32-S3 Camera V1.0 UART wiring is `RXD2=GPIO3` and `TXD2=GPIO40`.
These are different from the original WROVER firmware's UART pins.

The firmware applies both sensor vertical flip and horizontal mirror because
the camera board is mounted 180 degrees rotated in the robot.

## Status LED boot codes

The firmware blinks `STATUS_LED_GPIO` (currently GPIO2) during startup:

```text
1 flash  firmware started
2 flashes camera initialization failed; boot stops
3 flashes Wi-Fi connected
4 flashes camera, Wi-Fi, and TCP server ready
```

If the carrier's LED is connected to another GPIO, change
`STATUS_LED_GPIO` in `ESP32S3_ElegooCamera.ino`. An external LED can be
connected to that GPIO through a resistor.

The ESP32-S3 Camera V1.0 is documented by other ELEGOO robot-car projects as
requiring the updated 2023 camera firmware and ESP32 Arduino core 2.0.14.

If boot output reports a camera initialization error, verify these first:

1. Camera sensor model.
2. XCLK, PCLK, VSYNC, and HREF pins.
3. SCCB SDA/SCL pins.
4. D0–D7 data pins.
5. PWDN and RESET pins.
6. PSRAM mode and availability.

## Current status

- [x] Current Espressif HTTP camera server copied as the base.
- [x] Legacy face-recognition headers removed from the port.
- [x] Router Wi-Fi connection added.
- [x] Wi-Fi IP diagnostic added.
- [x] TCP server on port `100` added.
- [x] TCP-to-UNO `Serial2` bridge added.
- [x] Heartbeat messages added.
- [x] `/capture` and `/stream` inherited from the current camera server.
- [ ] Verify compilation with Arduino IDE 2.x.
- [ ] Verify the exact ESP32-S3 PSRAM mode.
- [ ] Verify the actual camera GPIO mapping.
- [ ] Upload to the hardware.
- [ ] Test `Car(ip=...)` from the PC.
- [ ] Test driving commands and MPU6050 responses.
- [ ] Test camera snapshot and live stream.
