#include "xreal_xbx/protocol.hpp"

#include <algorithm>
#include <cstring>

namespace xreal_xbx {
namespace {

inline void put_le16(uint8_t* b, size_t o, uint16_t v) {
    b[o] = static_cast<uint8_t>(v & 0xFFu);
    b[o + 1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
}

inline void put_le32(uint8_t* b, size_t o, uint32_t v) {
    b[o] = static_cast<uint8_t>(v & 0xFFu);
    b[o + 1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    b[o + 2] = static_cast<uint8_t>((v >> 16) & 0xFFu);
    b[o + 3] = static_cast<uint8_t>((v >> 24) & 0xFFu);
}

inline void put_le64(uint8_t* b, size_t o, uint64_t v) {
    for (int i = 0; i < 8; ++i) {
        b[o + i] = static_cast<uint8_t>((v >> (8 * i)) & 0xFFu);
    }
}

inline uint16_t get_le16u(const uint8_t* b, size_t o) {
    return static_cast<uint16_t>(b[o]) | (static_cast<uint16_t>(b[o + 1]) << 8);
}

inline int16_t get_le16s(const uint8_t* b, size_t o) {
    return static_cast<int16_t>(get_le16u(b, o));
}

inline int16_t get_be16s(const uint8_t* b, size_t o) {
    return static_cast<int16_t>((static_cast<uint16_t>(b[o]) << 8) | static_cast<uint16_t>(b[o + 1]));
}

inline int32_t get_le24s(const uint8_t* b, size_t o) {
    uint32_t v = static_cast<uint32_t>(b[o]) |
                 (static_cast<uint32_t>(b[o + 1]) << 8) |
                 (static_cast<uint32_t>(b[o + 2]) << 16);
    if (v & 0x800000u) {
        v |= 0xFF000000u;
    }
    return static_cast<int32_t>(v);
}

inline int32_t get_le32s(const uint8_t* b, size_t o) {
    uint32_t v = static_cast<uint32_t>(b[o]) |
                 (static_cast<uint32_t>(b[o + 1]) << 8) |
                 (static_cast<uint32_t>(b[o + 2]) << 16) |
                 (static_cast<uint32_t>(b[o + 3]) << 24);
    return static_cast<int32_t>(v);
}

inline int32_t get_be32s(const uint8_t* b, size_t o) {
    uint32_t v = (static_cast<uint32_t>(b[o]) << 24) |
                 (static_cast<uint32_t>(b[o + 1]) << 16) |
                 (static_cast<uint32_t>(b[o + 2]) << 8) |
                 static_cast<uint32_t>(b[o + 3]);
    return static_cast<int32_t>(v);
}

inline uint64_t get_le64u(const uint8_t* b, size_t o) {
    uint64_t v = 0;
    for (int i = 7; i >= 0; --i) {
        v = (v << 8) | static_cast<uint64_t>(b[o + i]);
    }
    return v;
}

}  // namespace

uint32_t crc32_ieee(const uint8_t* data, size_t len) {
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint32_t>(data[i]);
        for (int b = 0; b < 8; ++b) {
            if (crc & 1u) {
                crc = (crc >> 1) ^ 0xEDB88320u;
            } else {
                crc >>= 1;
            }
        }
    }
    return ~crc;
}

int build_mcu_command(uint8_t out[kMaxReportSize], uint16_t msg_id, const uint8_t* data, size_t data_len) {
    const size_t total = static_cast<size_t>(kMcuHeaderSize) + data_len;
    if (total > static_cast<size_t>(kMaxReportSize)) {
        return -1;
    }
    std::memset(out, 0, kMaxReportSize);
    const uint16_t length = static_cast<uint16_t>(17 + data_len);
    out[0] = kMcuHead;
    put_le16(out, 5, length);
    put_le16(out, 15, msg_id);
    if (data && data_len > 0) {
        std::memcpy(out + kMcuHeaderSize, data, data_len);
    }
    const uint32_t crc = crc32_ieee(out + 5, length);
    put_le32(out, 1, crc);
    return static_cast<int>(total);
}

int build_mcu_heartbeat(uint8_t out[kMaxReportSize], uint64_t monotonic_ns) {
    uint8_t payload[8];
    put_le64(payload, 0, monotonic_ns);
    return build_mcu_command(out, kMcuMsgHeartbeat, payload, sizeof(payload));
}

int build_imu_command(uint8_t out[kMaxReportSize], uint8_t msg_id, const uint8_t* data, size_t data_len) {
    const size_t total = static_cast<size_t>(kImuHeaderSize) + data_len;
    if (total > static_cast<size_t>(kMaxReportSize)) {
        return -1;
    }
    std::memset(out, 0, kMaxReportSize);
    const uint16_t length = static_cast<uint16_t>(3 + data_len);
    out[0] = kImuHead;
    put_le16(out, 5, length);
    out[7] = msg_id;
    if (data && data_len > 0) {
        std::memcpy(out + kImuHeaderSize, data, data_len);
    }
    const uint32_t crc = crc32_ieee(out + 5, length);
    put_le32(out, 1, crc);
    return static_cast<int>(total);
}

int parse_mcu_msg_id(const uint8_t* buf, size_t len) {
    if (!buf || len < static_cast<size_t>(kMcuHeaderSize) || buf[0] != kMcuHead) {
        return -1;
    }
    return static_cast<int>(get_le16u(buf, 15));
}

std::vector<uint8_t> extract_mcu_data(const uint8_t* buf, size_t len) {
    if (parse_mcu_msg_id(buf, len) < 0) {
        return {};
    }
    const size_t frame_end = std::min(len, static_cast<size_t>(5) + static_cast<size_t>(get_le16u(buf, 5)));
    if (frame_end <= static_cast<size_t>(kMcuHeaderSize)) {
        return {};
    }
    return std::vector<uint8_t>(buf + kMcuHeaderSize, buf + frame_end);
}

bool parse_mcu_button_event(const uint8_t* buf, size_t len, ButtonEvent& out) {
    if (parse_mcu_msg_id(buf, len) != static_cast<int>(kMcuMsgButtonEvent) ||
        len < static_cast<size_t>(kMcuHeaderSize + 9)) {
        return false;
    }
    out.button = buf[kMcuHeaderSize];
    out.event = buf[kMcuHeaderSize + 4];
    out.value = buf[kMcuHeaderSize + 8];
    return true;
}

int parse_imu_reply_msg_id(const uint8_t* buf, size_t len) {
    if (!buf || len < static_cast<size_t>(kImuHeaderSize) || buf[0] != kImuHead) {
        return -1;
    }
    return static_cast<int>(buf[7]);
}

ImuParseResult parse_imu_report(const uint8_t* buf, size_t len, ImuSample& out) {
    if (!buf || len != static_cast<size_t>(kMaxReportSize)) {
        return ImuParseResult::Malformed;
    }
    if (buf[0] == 0xAA && buf[1] == 0x53) {
        out.timestamp_ns = get_le64u(buf, 4);
        return ImuParseResult::Init;
    }
    if (buf[0] != 0x01 || buf[1] != 0x02) {
        return ImuParseResult::Skip;
    }
    out.temperature_raw = get_le16s(buf, 2);
    out.timestamp_ns = get_le64u(buf, 4);

    const int16_t gyro_mul = get_le16s(buf, 12);
    const int32_t gyro_div = get_le32s(buf, 14);
    if (gyro_div == 0) {
        return ImuParseResult::Malformed;
    }
    const float gyro_scale = static_cast<float>(gyro_mul) / static_cast<float>(gyro_div);
    out.gyro_x_dps = static_cast<float>(get_le24s(buf, 18)) * gyro_scale;
    out.gyro_y_dps = static_cast<float>(get_le24s(buf, 21)) * gyro_scale;
    out.gyro_z_dps = static_cast<float>(get_le24s(buf, 24)) * gyro_scale;

    const int16_t acc_mul = get_le16s(buf, 27);
    const int32_t acc_div = get_le32s(buf, 29);
    if (acc_div != 0) {
        const float acc_scale = static_cast<float>(acc_mul) / static_cast<float>(acc_div);
        out.acc_x = static_cast<float>(get_le24s(buf, 33)) * acc_scale;
        out.acc_y = static_cast<float>(get_le24s(buf, 36)) * acc_scale;
        out.acc_z = static_cast<float>(get_le24s(buf, 39)) * acc_scale;
    } else {
        out.acc_x = out.acc_y = out.acc_z = 0.0f;
    }

    out.mag_mul = get_be16s(buf, 42);
    out.mag_div = get_be32s(buf, 44);
    out.mag_x_raw = get_le16s(buf, 48);
    out.mag_y_raw = get_le16s(buf, 50);
    out.mag_z_raw = get_le16s(buf, 52);
    return ImuParseResult::Sample;
}

}  // namespace xreal_xbx
