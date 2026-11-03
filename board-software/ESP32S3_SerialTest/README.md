# ESP32-S3 serial test

This is a minimal diagnostic sketch. It does not use the camera, Wi-Fi,
`Serial2`, or the robot protocol.

Arduino IDE settings:

```text
Board: ESP32S3 Dev Module
Port: /dev/ttyACM0
USB Mode: Hardware CDC and JTAG
USB CDC On Boot: Enabled
Upload Speed: 115200
```

These USB settings are important for the ESP32-S3 native USB connector:

```text
Tools → USB Mode → Hardware CDC and JTAG
Tools → USB CDC On Boot → Enabled
```

The USB JTAG/serial device normally appears as `/dev/ttyACM0`. If the port
does not appear after uploading, press the ESP32 reset button or disconnect
and reconnect the USB cable.

If Arduino IDE fails on a later compilation with an `arduino-builder`
`includeCache` panic, close the IDE and clear the temporary caches:

```bash
rm -rf /tmp/arduino_cache_*
rm -rf /tmp/arduino_build_*
```

Open Serial Monitor at **115200 baud**, or use:

```bash
minicom -D /dev/ttyACM0 -b 115200 -o
```

Expected output:

```text
ESP32-S3 serial test started
Chip model: ESP32-S3
ESP32-S3 alive: 0
ESP32-S3 alive: 1
```

The sketch echoes characters received from the PC. In `minicom`, type a
character and it should be echoed back. This confirms both directions of the
serial connection.

Only one program can open `/dev/ttyACM0` at a time. Close `minicom` before
uploading from Arduino IDE.
