#pragma once

#include <Arduino.h>
#include <stdint.h>

// ─────────────────────────────────────────────────────────────────────────────
// Protocol constants (from Slamtec RPLIDAR SDK reference)
// ─────────────────────────────────────────────────────────────────────────────
#define RPLIDAR_CMD_SYNC_BYTE       0xA5u
#define RPLIDAR_ANS_SYNC_BYTE1      0xA5u
#define RPLIDAR_ANS_SYNC_BYTE2      0x5Au

// Commands
#define RPLIDAR_CMD_STOP            0x25u
#define RPLIDAR_CMD_SCAN            0x20u
#define RPLIDAR_CMD_FORCE_SCAN      0x21u
#define RPLIDAR_CMD_RESET           0x40u
#define RPLIDAR_CMD_GET_DEVICE_INFO 0x50u
#define RPLIDAR_CMD_GET_HEALTH      0x52u

// Response descriptor types
#define RPLIDAR_ANS_TYPE_MEASUREMENT 0x81u
#define RPLIDAR_ANS_TYPE_DEVINFO     0x04u
#define RPLIDAR_ANS_TYPE_DEVHEALTH   0x06u

// Health status codes
#define RPLIDAR_STATUS_OK            0x00u
#define RPLIDAR_STATUS_WARNING       0x01u
#define RPLIDAR_STATUS_ERROR         0x02u

// Default I/O timeout (ms)
#define RPLIDAR_DEFAULT_TIMEOUT      1000u
#define RPLIDAR_DEFAULT_BAUDRATE     115200UL

// ─────────────────────────────────────────────────────────────────────────────
// Public data structures
// ─────────────────────────────────────────────────────────────────────────────

/** One range measurement from the sensor. */
struct RPLidarMeasurement {
    float   angle;      ///< degrees  [0, 360)
    float   distance;   ///< millimetres (0 = invalid)
    uint8_t quality;    ///< signal strength 0–255
    bool    startBit;   ///< true on the first point of a new 360° scan
};

/** Device identity information. */
struct RPLidarDeviceInfo {
    uint8_t  model;
    uint16_t firmware_version;
    uint8_t  hardware_version;
    uint8_t  serialnum[16];
};

/** Device self-reported health. */
struct RPLidarDeviceHealth {
    uint8_t  status;      ///< RPLIDAR_STATUS_*
    uint16_t error_code;
};

// ─────────────────────────────────────────────────────────────────────────────
// Wire-format structs (packed to match the RPLIDAR binary protocol)
// ─────────────────────────────────────────────────────────────────────────────
#pragma pack(push, 1)

struct rplidar_cmd_packet_t {
    uint8_t syncByte;   ///< always RPLIDAR_CMD_SYNC_BYTE (0xA5)
    uint8_t cmd_flag;
};

struct rplidar_ans_header_t {
    uint8_t  syncByte1;           ///< 0xA5
    uint8_t  syncByte2;           ///< 0x5A
    uint32_t size_q30_subtype;    ///< bits[29:0]=size, bits[31:30]=subtype
    uint8_t  type;
};

struct rplidar_response_measurement_node_t {
    uint8_t  sync_quality;        ///< bits[1:0]=sync, bits[7:2]=quality
    uint16_t angle_q6_checkbit;   ///< bits[0]=check, bits[15:1]=angle×64
    uint16_t distance_q2;         ///< distance × 4 (mm)
};

struct rplidar_response_device_info_t {
    uint8_t  model;
    uint16_t firmware_version;
    uint8_t  hardware_version;
    uint8_t  serialnum[16];
};

struct rplidar_response_device_health_t {
    uint8_t  status;
    uint16_t error_code;
};

#pragma pack(pop)

// ─────────────────────────────────────────────────────────────────────────────
// Main driver class
// ─────────────────────────────────────────────────────────────────────────────
class RPLidar {
public:
    RPLidar();
    ~RPLidar();

    /**
     * Attach to a hardware serial port and start communicating.
     * Call this from setup() before any other method.
     *
     * @param serialPort  Hardware serial port connected to the sensor
     * @param baudrate    Sensor baud rate — must match your model:
     *                    115200 (A1/A2/A3) | 256000 (S1) | 460800 (C1) | 1000000 (S2/S3)
     * @param rxPin       RX GPIO pin (-1 = hardware default)
     * @param txPin       TX GPIO pin (-1 = hardware default)
     * @return true on success
     */
    bool begin(HardwareSerial& serialPort,
               uint32_t baudrate = RPLIDAR_DEFAULT_BAUDRATE,
               int8_t rxPin = -1,
               int8_t txPin = -1);

    /** Release the serial port. */
    void end();

    /** Soft-reset the sensor (it will reboot). */
    void reset();

    /** Read device model / firmware / hardware / serial number. */
    bool getDeviceInfo(RPLidarDeviceInfo& info,
                       uint32_t timeout = RPLIDAR_DEFAULT_TIMEOUT);

    /** Read the sensor's self-reported health status. */
    bool getHealth(RPLidarDeviceHealth& health,
                   uint32_t timeout = RPLIDAR_DEFAULT_TIMEOUT);

    /**
     * Command the sensor to start scanning.
     *
     * @param force  Use FORCE_SCAN (ignores low-quality signal check)
     * @return true if the response descriptor was received correctly
     */
    bool startScan(bool force = false);

    /** Command the sensor to stop scanning. */
    void stopScan();

    /** True if startScan() has been called and stopScan() has not. */
    bool isScanning() const { return _scanning; }

    /**
     * Wait for the next measurement point from the sensor.
     *
     * @param measurement  Populated on success
     * @param timeout      Maximum wait in ms
     * @return true if a valid measurement was received
     */
    bool waitPoint(RPLidarMeasurement& measurement,
                   uint32_t timeout = RPLIDAR_DEFAULT_TIMEOUT);

    // ── Convenience accessors ─────────────────────────────────────────────
    static float   getAngle(const RPLidarMeasurement& m)    { return m.angle; }
    static float   getDistance(const RPLidarMeasurement& m) { return m.distance; }
    static uint8_t getQuality(const RPLidarMeasurement& m)  { return m.quality; }
    static bool    isStartBit(const RPLidarMeasurement& m)  { return m.startBit; }

private:
    HardwareSerial* _serial;
    bool            _scanning;

    bool _sendCommand(uint8_t cmd, const void* payload = nullptr, uint8_t payloadSize = 0);
    bool _waitResponseHeader(rplidar_ans_header_t& header, uint32_t timeout);
    bool _waitData(uint8_t* buf, size_t len, uint32_t timeout);
};
