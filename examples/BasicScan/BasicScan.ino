/**
 * BasicScan – minimal RPLIDAR example for ESP32
 *
 * Wiring (ESP32):
 *   RPLIDAR TX  →  ESP32 GPIO16 (RX2)
 *   RPLIDAR RX  →  ESP32 GPIO17 (TX2)
 *   RPLIDAR GND →  ESP32 GND
 *   RPLIDAR 5V  →  5 V supply  (do NOT use ESP32 3.3 V pin)
 *
 * Motor control:
 *   The A1 series enables its motor when DTR is asserted.
 *   The A2/A3/S series has a separate motor PWM control wire.
 *   For the simplest wiring, tie the motor-enable line to 3.3 V / 5 V
 *   directly and let the sensor spin continuously.
 *
 * Open the Serial Monitor at 115200 baud to see measurements.
 */

#include <RPLidar.h>

// Use UART2 on ESP32 (leaves UART0 free for the Serial Monitor)
#define RPLIDAR_SERIAL Serial2

RPLidar lidar;

void setup() {
    Serial.begin(115200);
    while (!Serial) { /* wait for USB serial on native-USB boards */ }

    Serial.println("RPLidar BasicScan example");

    if (!lidar.begin(RPLIDAR_SERIAL)) {
        Serial.println("ERROR: failed to open serial port");
        while (true) {}
    }

    // Verify the sensor is healthy before scanning
    RPLidarDeviceHealth health;
    if (lidar.getHealth(health)) {
        Serial.print("Health status: ");
        switch (health.status) {
            case RPLIDAR_STATUS_OK:      Serial.println("OK");      break;
            case RPLIDAR_STATUS_WARNING: Serial.println("WARNING"); break;
            case RPLIDAR_STATUS_ERROR:   Serial.println("ERROR");   break;
        }
    } else {
        Serial.println("WARNING: could not read health status");
    }

    // Print device info
    RPLidarDeviceInfo info;
    if (lidar.getDeviceInfo(info)) {
        Serial.print("Model: 0x");
        Serial.println(info.model, HEX);
        Serial.print("Firmware: ");
        Serial.print(info.firmware_version >> 8);
        Serial.print(".");
        Serial.println(info.firmware_version & 0xFF);
    }

    if (!lidar.startScan()) {
        Serial.println("ERROR: startScan() failed");
        while (true) {}
    }
    Serial.println("Scanning... (angle°, distance mm, quality)");
}

void loop() {
    RPLidarMeasurement m;

    if (lidar.waitPoint(m)) {
        if (RPLidar::isStartBit(m)) {
            Serial.println("--- new revolution ---");
        }
        Serial.print(RPLidar::getAngle(m),    1); Serial.print("°\t");
        Serial.print(RPLidar::getDistance(m), 1); Serial.print(" mm\t");
        Serial.print("Q=");
        Serial.println(RPLidar::getQuality(m));
    }
}
