# RPLidar Arduino Library

> ⚠️ **This repository is entirely AI-generated and has not been tested on real hardware. Use with caution.**

An Arduino library for [Slamtec RPLIDAR](https://www.slamtec.com) sensors, adapted from the official [Slamtec RPLIDAR SDK](https://github.com/Slamtec/rplidar_sdk). The original SDK is preserved in [`ref/`](ref/) for protocol reference.

Communicates over UART and works on any Arduino-compatible board with a free hardware UART.

## Quick Start

```cpp
#include <RPLidar.h>

RPLidar lidar;

void setup() {
    lidar.begin(Serial2, 460800, 16, 17); // baud rate and rx/tx pins — adjust for your model/board
    lidar.startScan();
}

void loop() {
    RPLidarMeasurement m;
    if (lidar.waitPoint(m)) {
        Serial.print(m.angle);    Serial.print("°  ");
        Serial.print(m.distance); Serial.println(" mm");
    }
}
```

See [`examples/BasicScan/BasicScan.ino`](examples/BasicScan/BasicScan.ino) for a wiring diagram and full example.

## Building

Uses [PlatformIO](https://platformio.org/). Configured for ESP32 by default; see [`platformio.ini`](platformio.ini) for other targets.

```bash
pio run -e esp32dev
```
