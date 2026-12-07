#pragma once

#include <cstdint>
#include <string>

namespace xreal_xbx {

constexpr uint16_t kVendorId = 0x3318;
constexpr uint16_t kPidXbxA01 = 0x0440;
constexpr uint16_t kPidXbxA01Plus = 0x0442;

constexpr int kMcuInterfaceNumber = 0;
constexpr int kImuInterfaceNumber = 1;
constexpr int kMaxReportSize = 64;

constexpr uint8_t kMcuHead = 0xFD;
constexpr uint8_t kImuHead = 0xAA;
constexpr int kMcuHeaderSize = 22;
constexpr int kImuHeaderSize = 8;

// MCU command / event IDs
constexpr uint16_t kMcuMsgGetDisplayMode = 0x0007;
constexpr uint16_t kMcuMsgSetDisplayMode = 0x0008;
constexpr uint16_t kMcuMsgHeartbeat = 0x001A;
constexpr uint16_t kMcuMsgFirmwareVersion = 0x0026;
constexpr uint16_t kMcuMsgSdkVersion = 0x0031;
constexpr uint16_t kMcuMsgButtonEvent = 0x6C05;
constexpr uint16_t kMcuMsgStatusA = 0x6C02;
constexpr uint16_t kMcuMsgStatusB = 0x6C12;

// Measured xbx a01+ display modes (4-byte LE u32)
constexpr uint32_t kDisplayMode2D = 0x12;
constexpr uint32_t kDisplayMode3DHalfSbs = 0x13;

// IMU command IDs
constexpr uint8_t kImuMsgStartStop = 0x19;

// Timing constants
constexpr int kHeartbeatIntervalMs = 100;
constexpr int kMcuResponseTimeoutMs = 250;
constexpr int kMcuResponseAttempts = 8;

inline bool is_supported_pid(uint16_t pid) {
    return pid == kPidXbxA01 || pid == kPidXbxA01Plus;
}

struct DeviceInterfaceInfo {
    uint16_t vendor_id = 0;
    uint16_t product_id = 0;
    uint32_t location_id = 0;
    int interface_number = -1;
    int usage_page = 0;
    int usage = 0;
    int max_input_report = 0;
    int max_output_report = 0;
    std::string product;
    std::string serial;
};

struct ImuSample {
    uint64_t timestamp_ns = 0;
    uint64_t host_monotonic_ns = 0;
    int16_t temperature_raw = 0;
    float gyro_x_dps = 0.0f;
    float gyro_y_dps = 0.0f;
    float gyro_z_dps = 0.0f;
    float acc_x = 0.0f;
    float acc_y = 0.0f;
    float acc_z = 0.0f;
    int16_t mag_x_raw = 0;
    int16_t mag_y_raw = 0;
    int16_t mag_z_raw = 0;
    int16_t mag_mul = 0;
    int32_t mag_div = 0;
};

struct ButtonEvent {
    uint8_t button = 0;  // 1=menu, 2=vol+, 3=vol-
    uint8_t event = 0;   // 16=down, 17=up, 1=click, 3=long press
    uint8_t value = 0;
    uint64_t host_monotonic_ns = 0;
};

enum class ImuParseResult {
    Sample = 1,
    Init = 2,
    Skip = 0,
    Malformed = -1
};

}  // namespace xreal_xbx
