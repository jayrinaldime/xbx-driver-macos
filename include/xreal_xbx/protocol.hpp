#pragma once

#include "xreal_xbx/types.hpp"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace xreal_xbx {

uint32_t crc32_ieee(const uint8_t* data, size_t len);

// Builds a 64-byte zero-padded MCU report frame (returns logical payload length 22 + data_len, or -1 on error).
int build_mcu_command(uint8_t out[kMaxReportSize], uint16_t msg_id, const uint8_t* data, size_t data_len);

// Builds a 64-byte zero-padded MCU 0x1A heartbeat frame with u64 LE monotonic_ns.
int build_mcu_heartbeat(uint8_t out[kMaxReportSize], uint64_t monotonic_ns);

// Builds a 64-byte zero-padded IMU command frame (returns logical payload length 8 + data_len, or -1 on error).
int build_imu_command(uint8_t out[kMaxReportSize], uint8_t msg_id, const uint8_t* data, size_t data_len);

// Parses MCU reply header. Returns msg_id (>= 0) or -1 if not a valid 0xFD MCU frame.
int parse_mcu_msg_id(const uint8_t* buf, size_t len);

// Extracts MCU data bytes starting at offset 22 up to the frame length.
std::vector<uint8_t> extract_mcu_data(const uint8_t* buf, size_t len);

// Parses MCU 0x6C05 button event. Returns true if buf is a button event.
bool parse_mcu_button_event(const uint8_t* buf, size_t len, ButtonEvent& out);

// Parses IMU command reply msg_id (head 0xAA), or -1 if not an IMU command reply.
int parse_imu_reply_msg_id(const uint8_t* buf, size_t len);

// Parses one 64-byte IMU report from Interface 1.
ImuParseResult parse_imu_report(const uint8_t* buf, size_t len, ImuSample& out);

}  // namespace xreal_xbx
