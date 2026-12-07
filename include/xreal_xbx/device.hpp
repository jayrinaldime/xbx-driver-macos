#pragma once

#include "xreal_xbx/types.hpp"

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace xreal_xbx {

using ImuCallback = std::function<void(const ImuSample&)>;
using ButtonCallback = std::function<void(const ButtonEvent&)>;

class Device {
public:
    Device();
    ~Device();

    Device(const Device&) = delete;
    Device& operator=(const Device&) = delete;

    // Enumerate all connected XREAL HID interfaces (VID 0x3318).
    static std::vector<DeviceInterfaceInfo> enumerate();

    // Open MCU (Interface 0), run bootstrap + optional 0x31 SDK handshake + 100 ms heartbeat.
    bool open_mcu(bool send_sdk_handshake = true);

    // Open IMU (Interface 1) and send START_IMU_DATA (0x19 {0x01}). Requires open_mcu(true) first.
    bool start_imu(ImuCallback on_sample);

    // Stop IMU (0x19 {0x00}) and close Interface 1.
    void stop_imu();

    // Cleanly stop IMU (if running), stop heartbeat thread, and close MCU.
    void close();

    // Query display mode (0x07) while MCU is open. Returns mode (e.g. 0x12=2D, 0x13=3D) or -1.
    int query_display_mode();

    void set_button_callback(ButtonCallback cb);

    bool is_mcu_open() const { return mcu_open_.load(); }
    bool is_imu_streaming() const { return imu_streaming_.load(); }
    const std::string& firmware_version() const { return firmware_version_; }
    const std::string& last_error() const { return last_error_; }
    uint16_t product_id() const { return product_id_; }
    const std::string& serial_number() const { return serial_number_; }

    uint64_t imu_packet_count() const { return imu_packets_.load(); }
    uint64_t heartbeat_count() const { return heartbeats_sent_.load(); }

private:
    struct Impl;
    Impl* impl_ = nullptr;

    std::atomic<bool> mcu_open_{false};
    std::atomic<bool> imu_streaming_{false};
    std::atomic<uint64_t> imu_packets_{0};
    std::atomic<uint64_t> heartbeats_sent_{0};

    uint16_t product_id_ = 0;
    std::string serial_number_;
    std::string firmware_version_;
    std::string last_error_;

    std::mutex cb_mutex_;
    ImuCallback imu_cb_;
    ButtonCallback button_cb_;
};

uint64_t monotonic_time_ns();

}  // namespace xreal_xbx
