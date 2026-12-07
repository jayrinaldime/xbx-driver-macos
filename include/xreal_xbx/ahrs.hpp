#pragma once

#include "xreal_xbx/types.hpp"

#include <cstdint>

namespace xreal_xbx {

struct Pose3DoF {
    float yaw_deg = 0.0f;    // (+) Turn head right
    float pitch_deg = 0.0f;  // (+) Look up
    float roll_deg = 0.0f;   // (+) Tilt right ear down
    float qw = 1.0f;
    float qx = 0.0f;
    float qy = 0.0f;
    float qz = 0.0f;
    float bias_x_dps = 0.0f;
    float bias_y_dps = 0.0f;
    float bias_z_dps = 0.0f;
    float gyro_x_dps = 0.0f;
    float gyro_y_dps = 0.0f;
    float gyro_z_dps = 0.0f;
    float acc_x = 0.0f;
    float acc_y = 0.0f;
    float acc_z = 0.0f;
    int16_t temperature_raw = 0;
    uint64_t timestamp_ns = 0;
    uint64_t sample_count = 0;
    bool centered = false;
    bool bias_locked = false;
};

// 6-axis Mahony AHRS + online stationary gyro-bias estimator (FusionOffset-style)
// operating in Pilot / X-Plane right-handed frame (+X Right, +Y Up, +Z Back).
class Ahrs3DoF {
public:
    Ahrs3DoF();

    void reset();
    void recenter();
    void set_initial_bias(float bx_dps, float by_dps, float bz_dps);

    // Process one raw XREAL xbx IMU sample (at ~1000 Hz) and update orientation.
    void update(const ImuSample& sample);

    Pose3DoF pose() const { return pose_; }

private:
    struct Quat {
        double w = 1.0, x = 0.0, y = 0.0, z = 0.0;
    };

    static Quat q_mul(const Quat& a, const Quat& b);
    static Quat q_conj(const Quat& q);
    static Quat q_norm(const Quat& q);
    static void quat_to_euler_pilot(const Quat& q, float& yaw_deg, float& pitch_deg, float& roll_deg);
    // Yaw-only (about world +Y) component of q, from the sensor's horizontal forward heading.
    static Quat yaw_only(const Quat& q);
    void set_zero(const Quat& q);

    Quat q_{};
    Quat q_zero_{};
    Quat q_yaw_zero_{};
    bool initialized_ = false;
    bool centered_ = false;
    bool recenter_pending_ = false;
    double elapsed_sec_ = 0.0;
    uint64_t last_ts_ns_ = 0;

    // Stationary gyro-bias estimator (in pilot frame, deg/s)
    double bias_x_ = 0.0;
    double bias_y_ = 0.0;
    double bias_z_ = 0.0;
    double g_ema_x_ = 0.0;
    double g_ema_y_ = 0.0;
    double g_ema_z_ = 0.0;
    bool g_ema_initialized_ = false;
    double still_sec_x_ = 0.0;
    double still_sec_y_ = 0.0;
    double still_sec_z_ = 0.0;
    bool bias_locked_ = false;

    Pose3DoF pose_{};
};

}  // namespace xreal_xbx
