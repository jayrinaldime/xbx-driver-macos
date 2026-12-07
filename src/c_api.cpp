#include "xreal_xbx/c_api.h"
#include "xreal_xbx/ahrs.hpp"
#include "xreal_xbx/device.hpp"

#include <atomic>
#include <cstdio>
#include <cstring>
#include <mutex>

struct xreal_xbx_handle {
    xreal_xbx::Device dev;
    std::mutex ahrs_mu;
    xreal_xbx::Ahrs3DoF ahrs;
    std::atomic<uint64_t> menu_clicks{0};
};

extern "C" {

int xreal_xbx_count_interfaces(void) {
    return static_cast<int>(xreal_xbx::Device::enumerate().size());
}

xreal_xbx_handle* xreal_xbx_create(void) {
    return new xreal_xbx_handle();
}

void xreal_xbx_destroy(xreal_xbx_handle* h) {
    delete h;
}

int xreal_xbx_open_mcu(xreal_xbx_handle* h, int send_sdk_handshake) {
    if (!h) return -1;
    h->menu_clicks.store(0);
    h->dev.set_button_callback([h](const xreal_xbx::ButtonEvent& ev) {
        // Button 1 (Menu/X), Event 1 (click) -> auto recenter!
        if (ev.button == 1 && ev.event == 1) {
            h->menu_clicks.fetch_add(1, std::memory_order_relaxed);
            std::lock_guard<std::mutex> lk(h->ahrs_mu);
            h->ahrs.recenter();
        }
    });
    return h->dev.open_mcu(send_sdk_handshake != 0) ? 0 : -1;
}

int xreal_xbx_start_imu(xreal_xbx_handle* h, xreal_xbx_imu_cb cb, void* user_data) {
    if (!h) return -1;
    return h->dev.start_imu([cb, user_data](const xreal_xbx::ImuSample& s) {
        if (!cb) return;
        xreal_xbx_imu_sample cs {};
        cs.timestamp_ns = s.timestamp_ns;
        cs.host_monotonic_ns = s.host_monotonic_ns;
        cs.temperature_raw = s.temperature_raw;
        cs.gyro_x_dps = s.gyro_x_dps;
        cs.gyro_y_dps = s.gyro_y_dps;
        cs.gyro_z_dps = s.gyro_z_dps;
        cs.acc_x = s.acc_x;
        cs.acc_y = s.acc_y;
        cs.acc_z = s.acc_z;
        cs.mag_x_raw = s.mag_x_raw;
        cs.mag_y_raw = s.mag_y_raw;
        cs.mag_z_raw = s.mag_z_raw;
        cs.mag_mul = s.mag_mul;
        cs.mag_div = s.mag_div;
        cb(&cs, user_data);
    }) ? 0 : -1;
}

int xreal_xbx_start_3dof(xreal_xbx_handle* h) {
    if (!h) return -1;
    {
        std::lock_guard<std::mutex> lk(h->ahrs_mu);
        h->ahrs.reset();
    }
    return h->dev.start_imu([h](const xreal_xbx::ImuSample& s) {
        std::lock_guard<std::mutex> lk(h->ahrs_mu);
        h->ahrs.update(s);
    }) ? 0 : -1;
}

int xreal_xbx_get_pose(xreal_xbx_handle* h, xreal_xbx_pose* out) {
    if (!h || !out) return -1;
    xreal_xbx::Pose3DoF p;
    {
        std::lock_guard<std::mutex> lk(h->ahrs_mu);
        p = h->ahrs.pose();
    }
    out->yaw_deg = p.yaw_deg;
    out->pitch_deg = p.pitch_deg;
    out->roll_deg = p.roll_deg;
    out->qw = p.qw;
    out->qx = p.qx;
    out->qy = p.qy;
    out->qz = p.qz;
    out->bias_x_dps = p.bias_x_dps;
    out->bias_y_dps = p.bias_y_dps;
    out->bias_z_dps = p.bias_z_dps;
    out->gyro_x_dps = p.gyro_x_dps;
    out->gyro_y_dps = p.gyro_y_dps;
    out->gyro_z_dps = p.gyro_z_dps;
    out->acc_x = p.acc_x;
    out->acc_y = p.acc_y;
    out->acc_z = p.acc_z;
    out->temperature_raw = p.temperature_raw;
    out->centered = p.centered ? 1 : 0;
    out->bias_locked = p.bias_locked ? 1 : 0;
    out->timestamp_ns = p.timestamp_ns;
    out->sample_count = p.sample_count;
    out->heartbeat_count = h->dev.heartbeat_count();
    out->menu_clicks = h->menu_clicks.load(std::memory_order_relaxed);
    return (p.sample_count > 0) ? 1 : 0;
}

void xreal_xbx_recenter(xreal_xbx_handle* h) {
    if (!h) return;
    std::lock_guard<std::mutex> lk(h->ahrs_mu);
    h->ahrs.recenter();
}

int xreal_xbx_get_info(xreal_xbx_handle* h, xreal_xbx_device_info* out) {
    if (!h || !out) return -1;
    std::memset(out, 0, sizeof(*out));
    out->vid = xreal_xbx::kVendorId;
    out->pid = h->dev.product_id();
    const char* prod = (out->pid == xreal_xbx::kPidXbxA01Plus) ? "XREAL xbx a01+"
                     : (out->pid == xreal_xbx::kPidXbxA01) ? "XREAL xbx a01"
                     : "XREAL xbx";
    std::snprintf(out->product, sizeof(out->product), "%s", prod);
    std::snprintf(out->serial, sizeof(out->serial), "%s", h->dev.serial_number().c_str());
    std::snprintf(out->firmware, sizeof(out->firmware), "%s", h->dev.firmware_version().c_str());
    return h->dev.is_mcu_open() ? 0 : -1;
}

void xreal_xbx_stop_imu(xreal_xbx_handle* h) {
    if (h) h->dev.stop_imu();
}

void xreal_xbx_close(xreal_xbx_handle* h) {
    if (h) h->dev.close();
}

const char* xreal_xbx_firmware_version(xreal_xbx_handle* h) {
    return h ? h->dev.firmware_version().c_str() : "";
}

const char* xreal_xbx_last_error(xreal_xbx_handle* h) {
    return h ? h->dev.last_error().c_str() : "null handle";
}

}  // extern "C"
