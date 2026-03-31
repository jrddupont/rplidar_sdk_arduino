#include "RPLidar.h"

// ─────────────────────────────────────────────────────────────────────────────
// Construction / lifecycle
// ─────────────────────────────────────────────────────────────────────────────

RPLidar::RPLidar() : _serial(nullptr), _scanning(false) {}

RPLidar::~RPLidar() {
    end();
}

bool RPLidar::begin(HardwareSerial& serialPort, uint32_t baudrate, int8_t rxPin, int8_t txPin) {
    _serial = &serialPort;
    if (rxPin >= 0 && txPin >= 0)
        _serial->begin(baudrate, SERIAL_8N1, rxPin, txPin);
    else
        _serial->begin(baudrate, SERIAL_8N1);
    _scanning = false;
    return true;
}

void RPLidar::end() {
    if (_serial) {
        stopScan();
        _serial = nullptr;
    }
}

// ─────────────────────────────────────────────────────────────────────────────
// Device commands
// ─────────────────────────────────────────────────────────────────────────────

void RPLidar::reset() {
    _sendCommand(RPLIDAR_CMD_RESET);
    _scanning = false;
    delay(2); // sensor needs ~1 ms before it re-enumerates
}

bool RPLidar::getDeviceInfo(RPLidarDeviceInfo& info, uint32_t timeout) {
    if (!_sendCommand(RPLIDAR_CMD_GET_DEVICE_INFO)) return false;

    rplidar_ans_header_t header;
    if (!_waitResponseHeader(header, timeout)) return false;
    if (header.type != RPLIDAR_ANS_TYPE_DEVINFO) return false;

    rplidar_response_device_info_t raw;
    if (!_waitData(reinterpret_cast<uint8_t*>(&raw), sizeof(raw), timeout)) return false;

    info.model            = raw.model;
    info.firmware_version = raw.firmware_version;
    info.hardware_version = raw.hardware_version;
    memcpy(info.serialnum, raw.serialnum, sizeof(info.serialnum));
    return true;
}

bool RPLidar::getHealth(RPLidarDeviceHealth& health, uint32_t timeout) {
    if (!_sendCommand(RPLIDAR_CMD_GET_HEALTH)) return false;

    rplidar_ans_header_t header;
    if (!_waitResponseHeader(header, timeout)) return false;
    if (header.type != RPLIDAR_ANS_TYPE_DEVHEALTH) return false;

    rplidar_response_device_health_t raw;
    if (!_waitData(reinterpret_cast<uint8_t*>(&raw), sizeof(raw), timeout)) return false;

    health.status     = raw.status;
    health.error_code = raw.error_code;
    return true;
}

// ─────────────────────────────────────────────────────────────────────────────
// Scanning
// ─────────────────────────────────────────────────────────────────────────────

bool RPLidar::startScan(bool force) {
    uint8_t cmd = force ? RPLIDAR_CMD_FORCE_SCAN : RPLIDAR_CMD_SCAN;
    if (!_sendCommand(cmd)) return false;

    rplidar_ans_header_t header;
    if (!_waitResponseHeader(header, RPLIDAR_DEFAULT_TIMEOUT)) return false;
    if (header.type != RPLIDAR_ANS_TYPE_MEASUREMENT) return false;

    _scanning = true;
    return true;
}

void RPLidar::stopScan() {
    if (_serial) _sendCommand(RPLIDAR_CMD_STOP);
    _scanning = false;
    delay(2);
}

bool RPLidar::waitPoint(RPLidarMeasurement& measurement, uint32_t timeout) {
    if (!_scanning || !_serial) return false;

    rplidar_response_measurement_node_t node;
    if (!_waitData(reinterpret_cast<uint8_t*>(&node), sizeof(node), timeout)) return false;

    // Validate check bit (bit 0 of angle_q6_checkbit must be 1)
    if (!(node.angle_q6_checkbit & 0x01)) return false;

    measurement.startBit = (node.sync_quality & 0x01) != 0;
    measurement.quality  = (node.sync_quality >> 2);
    measurement.angle    = (node.angle_q6_checkbit >> 1) / 64.0f;
    measurement.distance = node.distance_q2 / 4.0f;
    return true;
}

// ─────────────────────────────────────────────────────────────────────────────
// Private helpers
// ─────────────────────────────────────────────────────────────────────────────

bool RPLidar::_sendCommand(uint8_t cmd, const void* payload, uint8_t payloadSize) {
    if (!_serial) return false;

    // Discard any stale RX bytes before sending so the response parser starts clean
    while (_serial->available()) _serial->read();

    rplidar_cmd_packet_t pkt;
    pkt.syncByte = RPLIDAR_CMD_SYNC_BYTE;
    pkt.cmd_flag = cmd;

    _serial->write(reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt));

    if (payload && payloadSize > 0) {
        _serial->write(payloadSize);
        _serial->write(reinterpret_cast<const uint8_t*>(payload), payloadSize);

        // Checksum: XOR of all payload bytes
        uint8_t checksum = 0;
        checksum ^= RPLIDAR_CMD_SYNC_BYTE;
        checksum ^= cmd;
        checksum ^= payloadSize;
        const uint8_t* p = reinterpret_cast<const uint8_t*>(payload);
        for (uint8_t i = 0; i < payloadSize; ++i) checksum ^= p[i];
        _serial->write(checksum);
    }
    return true;
}

bool RPLidar::_waitResponseHeader(rplidar_ans_header_t& header, uint32_t timeout) {
    uint32_t deadline = millis() + timeout;
    uint8_t* buf = reinterpret_cast<uint8_t*>(&header);
    size_t   pos = 0;
    size_t   needed = sizeof(header);

    while (millis() < deadline) {
        if (_serial->available()) {
            uint8_t b = static_cast<uint8_t>(_serial->read());

            if (pos == 0 && b != RPLIDAR_ANS_SYNC_BYTE1) continue;
            if (pos == 1 && b != RPLIDAR_ANS_SYNC_BYTE2) { pos = 0; continue; }

            buf[pos++] = b;
            if (pos == needed) return true;
        }
    }
    return false;
}

bool RPLidar::_waitData(uint8_t* buf, size_t len, uint32_t timeout) {
    uint32_t deadline = millis() + timeout;
    size_t   received = 0;

    while (received < len) {
        if (millis() >= deadline) return false;
        if (_serial->available()) {
            buf[received++] = static_cast<uint8_t>(_serial->read());
        }
    }
    return true;
}
