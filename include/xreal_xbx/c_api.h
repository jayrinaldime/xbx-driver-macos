#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct xreal_xbx_handle xreal_xbx_handle;

typedef struct xreal_xbx_imu_sample {
    uint64_t timestamp_ns;
    uint64_t host_monotonic_ns;
    int16_t temperature_raw;
    int16_t reserved0;
    float gyro_x_dps;
    float gyro_y_dps;
    float gyro_z_dps;
    float acc_x;
    float acc_y;
    float acc_z;
    int16_t mag_x_raw;
    int16_t mag_y_raw;
    int16_t mag_z_raw;
    int16_t mag_mul;
    int32_t mag_div;
} xreal_xbx_imu_sample;

typedef struct xreal_xbx_pose {
    float yaw_deg;      // (+) Turn head right
    float pitch_deg;    // (+) Look up
    float roll_deg;     // (+) Tilt right ear down
    float qw;
    float qx;
    float qy;
    float qz;
    float bias_x_dps;
    float bias_y_dps;
    float bias_z_dps;
    float gyro_x_dps;
    float gyro_y_dps;
    float gyro_z_dps;
    float acc_x;
    float acc_y;
    float acc_z;
    int16_t temperature_raw;
    uint8_t centered;
    uint8_t bias_locked;
    uint64_t timestamp_ns;
    uint64_t sample_count;
    uint64_t heartbeat_count;
    uint64_t menu_clicks;
} xreal_xbx_pose;

typedef struct xreal_xbx_device_info {
    uint16_t vid;
    uint16_t pid;
    char product[128];
    char serial[64];
    char firmware[64];
} xreal_xbx_device_info;

typedef void (*xreal_xbx_imu_cb)(const xreal_xbx_imu_sample* sample, void* user_data);

int xreal_xbx_count_interfaces(void);
xreal_xbx_handle* xreal_xbx_create(void);
void xreal_xbx_destroy(xreal_xbx_handle* h);
int xreal_xbx_open_mcu(xreal_xbx_handle* h, int send_sdk_handshake);
int xreal_xbx_start_imu(xreal_xbx_handle* h, xreal_xbx_imu_cb cb, void* user_data);
int xreal_xbx_start_3dof(xreal_xbx_handle* h);
int xreal_xbx_get_pose(xreal_xbx_handle* h, xreal_xbx_pose* out);
void xreal_xbx_recenter(xreal_xbx_handle* h);
int xreal_xbx_get_info(xreal_xbx_handle* h, xreal_xbx_device_info* out);
void xreal_xbx_stop_imu(xreal_xbx_handle* h);
void xreal_xbx_close(xreal_xbx_handle* h);
const char* xreal_xbx_firmware_version(xreal_xbx_handle* h);
const char* xreal_xbx_last_error(xreal_xbx_handle* h);

#ifdef __cplusplus
}
#endif
