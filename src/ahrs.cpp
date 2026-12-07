#include "xreal_xbx/ahrs.hpp"

#include <algorithm>
#include <cmath>

namespace xreal_xbx {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;

constexpr double kStillJitterInitDps = 0.8;
constexpr double kStillJitterSteadyDps = 0.5;
constexpr double kStillMaxDeltaFromBiasDps = 0.8;
constexpr double kMaxPlausibleBiasDps = 15.0;
constexpr double kStillInitSec = 0.30;
constexpr double kStillLockSec = 0.85;
constexpr double kStillSteadySec = 1.50;
constexpr double kBiasCutoffInitHz = 2.0;
constexpr double kBiasCutoffSteadyHz = 0.02;
constexpr double kGyroEmaCutoffHz = 2.0;
constexpr double kYawMicroDriftDeadzoneDps = 0.35;

}  // namespace

Ahrs3DoF::Ahrs3DoF() {
    reset();
}

void Ahrs3DoF::reset() {
    q_ = Quat{1.0, 0.0, 0.0, 0.0};
    q_zero_ = Quat{1.0, 0.0, 0.0, 0.0};
    q_yaw_zero_ = Quat{1.0, 0.0, 0.0, 0.0};
    initialized_ = false;
    centered_ = false;
    recenter_pending_ = false;
    elapsed_sec_ = 0.0;
    last_ts_ns_ = 0;
    bias_x_ = bias_y_ = bias_z_ = 0.0;
    g_ema_x_ = g_ema_y_ = g_ema_z_ = 0.0;
    g_ema_initialized_ = false;
    still_sec_x_ = still_sec_y_ = still_sec_z_ = 0.0;
    bias_locked_ = false;
    pose_ = Pose3DoF{};
}

void Ahrs3DoF::set_initial_bias(float bx_dps, float by_dps, float bz_dps) {
    if (!std::isfinite(bx_dps) || !std::isfinite(by_dps) || !std::isfinite(bz_dps)) {
        return;
    }
    if (std::fabs(bx_dps) > kMaxPlausibleBiasDps ||
        std::fabs(by_dps) > kMaxPlausibleBiasDps ||
        std::fabs(bz_dps) > kMaxPlausibleBiasDps) {
        return;
    }
    bias_x_ = static_cast<double>(bx_dps);
    bias_y_ = static_cast<double>(by_dps);
    bias_z_ = static_cast<double>(bz_dps);
    g_ema_x_ = bias_x_;
    g_ema_y_ = bias_y_;
    g_ema_z_ = bias_z_;
    g_ema_initialized_ = true;
    bias_locked_ = true;
}

Ahrs3DoF::Quat Ahrs3DoF::yaw_only(const Quat& q) {
    // Sensor forward (-Z) in world: f = -col2(R) = -(r02, r12, r22).
    // Ry(theta) maps (0,0,-1) -> (-sin, 0, -cos)  =>  theta = atan2(r02, r22).
    const double r02 = 2.0 * (q.x * q.z + q.w * q.y);
    const double r22 = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
    if (std::fabs(r02) + std::fabs(r22) < 1e-6) return Quat{1.0, 0.0, 0.0, 0.0};
    const double theta = std::atan2(r02, r22);
    return Quat{std::cos(0.5 * theta), 0.0, std::sin(0.5 * theta), 0.0};
}

void Ahrs3DoF::set_zero(const Quat& q) {
    q_zero_ = q;
    q_yaw_zero_ = yaw_only(q);
    centered_ = true;
    recenter_pending_ = false;
}

void Ahrs3DoF::recenter() {
    if (initialized_) {
        set_zero(q_);
    } else {
        recenter_pending_ = true;
    }
}

Ahrs3DoF::Quat Ahrs3DoF::q_mul(const Quat& a, const Quat& b) {
    return Quat{
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    };
}

Ahrs3DoF::Quat Ahrs3DoF::q_conj(const Quat& q) {
    return Quat{q.w, -q.x, -q.y, -q.z};
}

Ahrs3DoF::Quat Ahrs3DoF::q_norm(const Quat& q) {
    const double n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    if (n < 1e-12) return Quat{1.0, 0.0, 0.0, 0.0};
    const double inv = 1.0 / n;
    return Quat{q.w * inv, q.x * inv, q.y * inv, q.z * inv};
}

void Ahrs3DoF::quat_to_euler_pilot(const Quat& q, float& yaw_deg, float& pitch_deg, float& roll_deg) {
    // R = R(q), extract intrinsic R = Ry(-yaw) @ Rx(+pitch) @ Rz(-roll)
    // Matches src/track6dof/math3d.py::mat3_to_euler identically.
    const double xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
    const double xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
    const double wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;

    const double r02 = 2.0 * (xz + wy);
    const double r10 = 2.0 * (xy + wz);
    const double r11 = 1.0 - 2.0 * (xx + zz);
    const double r12 = 2.0 * (yz - wx);
    const double r20 = 2.0 * (xz - wy);
    const double r22 = 1.0 - 2.0 * (xx + yy);
    const double r00 = 1.0 - 2.0 * (yy + zz);

    const double sp = std::max(-1.0, std::min(1.0, -r12));
    const double pitch = std::asin(sp);
    double yaw = 0.0;
    double roll = 0.0;
    if (std::fabs(std::cos(pitch)) > 1e-6) {
        yaw = std::atan2(-r02, r22);
        roll = std::atan2(-r10, r11);
    } else {
        yaw = std::atan2(r20, r00);
        roll = 0.0;
    }
    yaw_deg = static_cast<float>(yaw * kRadToDeg);
    pitch_deg = static_cast<float>(pitch * kRadToDeg);
    roll_deg = static_cast<float>(roll * kRadToDeg);
}

void Ahrs3DoF::update(const ImuSample& sample) {
    // Map raw XREAL xbx IMU axes -> Pilot frame (+X Right, +Y Up, +Z Back)
    // Empirically verified on xbx a01+ (Story 5.4): right = -raw_x, up = +raw_z, back = +raw_y
    const double gx = -static_cast<double>(sample.gyro_x_dps);
    const double gy = static_cast<double>(sample.gyro_z_dps);
    const double gz = static_cast<double>(sample.gyro_y_dps);

    const double ax = -static_cast<double>(sample.acc_x);
    const double ay = static_cast<double>(sample.acc_z);
    const double az = static_cast<double>(sample.acc_y);

    double dt = 0.001;
    if (last_ts_ns_ > 0 && sample.timestamp_ns > last_ts_ns_) {
        dt = static_cast<double>(sample.timestamp_ns - last_ts_ns_) * 1e-9;
        if (dt <= 0.0 || dt > 0.05) dt = 0.001;
    }
    last_ts_ns_ = sample.timestamp_ns;
    elapsed_sec_ += dt;

    const double a_norm = std::sqrt(ax * ax + ay * ay + az * az);

    // Initialize orientation immediately from first valid gravity vector
    if (!initialized_) {
        if (a_norm > 0.5 && a_norm < 1.5) {
            const double ux = ax / a_norm;
            const double uy = ay / a_norm;
            const double uz = az / a_norm;
            // Shortest-arc quaternion mapping u_sensor -> world_up (0, 1, 0)
            // cross(u, (0,1,0)) = (-uz, 0, ux), dot = uy
            const double dot = std::max(-1.0, std::min(1.0, uy));
            if (dot < -0.9999) {
                q_ = Quat{0.0, 1.0, 0.0, 0.0};
            } else {
                q_ = q_norm(Quat{1.0 + dot, -uz, 0.0, ux});
            }
            initialized_ = true;
            if (recenter_pending_) {
                set_zero(q_);
            }
        }
        return;
    }

    // Per-axis online stationary gyro-bias estimation using local jitter (deviation from EMA).
    // Per-axis tracking ensures natural head nodding/breathing on pitch/roll never blocks
    // thermal yaw-bias convergence while wearing the glasses.
    if (!g_ema_initialized_) {
        g_ema_x_ = gx;
        g_ema_y_ = gy;
        g_ema_z_ = gz;
        g_ema_initialized_ = true;
    } else {
        const double ema_alpha = std::min(1.0, 2.0 * kPi * kGyroEmaCutoffHz * dt);
        g_ema_x_ += ema_alpha * (gx - g_ema_x_);
        g_ema_y_ += ema_alpha * (gy - g_ema_y_);
        g_ema_z_ += ema_alpha * (gz - g_ema_z_);
    }

    const double jitter_thresh = bias_locked_ ? kStillJitterSteadyDps : kStillJitterInitDps;
    const double req_sec = bias_locked_ ? kStillSteadySec : kStillInitSec;
    const double cutoff = bias_locked_ ? kBiasCutoffSteadyHz : kBiasCutoffInitHz;
    const double bias_alpha = std::min(1.0, 2.0 * kPi * cutoff * dt);

    auto update_axis_bias = [&](double g, double g_ema, double& bias, double& still_sec) {
        const bool within_bounds = bias_locked_
            ? (std::fabs(g - bias) < kStillMaxDeltaFromBiasDps)
            : (std::fabs(g_ema) < kMaxPlausibleBiasDps);
        if (within_bounds && std::fabs(g - g_ema) < jitter_thresh) {
            still_sec += dt;
            if (still_sec >= req_sec) {
                bias += bias_alpha * (g - bias);
            }
        } else {
            still_sec = std::max(0.0, still_sec - 2.5 * dt);
        }
    };

    update_axis_bias(gx, g_ema_x_, bias_x_, still_sec_x_);
    update_axis_bias(gy, g_ema_y_, bias_y_, still_sec_y_);
    update_axis_bias(gz, g_ema_z_, bias_z_, still_sec_z_);

    if (!bias_locked_ &&
        still_sec_x_ >= kStillLockSec &&
        still_sec_y_ >= kStillLockSec &&
        still_sec_z_ >= kStillLockSec) {
        bias_locked_ = true;
    }

    // Bias-corrected angular rate (deg/s -> rad/s), with a soft micro-drift deadzone on yaw
    // when stationary to suppress sub-0.2 deg/s thermal residual creep.
    const double corr_gx = gx - bias_x_;
    double corr_gy = gy - bias_y_;
    const double corr_gz = gz - bias_z_;
    if (bias_locked_ && std::fabs(corr_gy) < kYawMicroDriftDeadzoneDps) {
        const double ratio = std::fabs(corr_gy) / kYawMicroDriftDeadzoneDps;
        corr_gy *= ratio * ratio;
    }

    double wx = corr_gx * kDegToRad;
    double wy = corr_gy * kDegToRad;
    double wz = corr_gz * kDegToRad;

    // Mahony gravity feedback when accel is near 1g
    if (a_norm > 0.75 && a_norm < 1.25) {
        const double inv_a = 1.0 / a_norm;
        const double amx = ax * inv_a;
        const double amy = ay * inv_a;
        const double amz = az * inv_a;

        // Estimated world UP (0, 1, 0) in sensor frame = row 1 of R(q)
        const double ex_up = 2.0 * (q_.x * q_.y + q_.w * q_.z);
        const double ey_up = 1.0 - 2.0 * (q_.x * q_.x + q_.z * q_.z);
        const double ez_up = 2.0 * (q_.y * q_.z - q_.w * q_.x);

        // Error = a_meas x u_est
        const double err_x = amy * ez_up - amz * ey_up;
        const double err_y = amz * ex_up - amx * ez_up;
        const double err_z = amx * ey_up - amy * ex_up;

        const double kp = (elapsed_sec_ < 1.0) ? 2.5 : 0.5;
        wx += kp * err_x;
        wy += kp * err_y;
        wz += kp * err_z;
    }

    // Quaternion integration: q_dot = 0.5 * q * (0, w)
    const Quat q_dot{
        0.5 * (-q_.x * wx - q_.y * wy - q_.z * wz),
        0.5 * ( q_.w * wx + q_.y * wz - q_.z * wy),
        0.5 * ( q_.w * wy - q_.x * wz + q_.z * wx),
        0.5 * ( q_.w * wz + q_.x * wy - q_.y * wx),
    };
    q_ = q_norm(Quat{
        q_.w + q_dot.w * dt,
        q_.x + q_dot.x * dt,
        q_.y + q_dot.y * dt,
        q_.z + q_dot.z * dt,
    });

    // Auto-center once settled (~0.15s) ONLY when glasses are right-side-up (ay > 0.3g)
    // so launching while the glasses sit upside-down on a desk never bakes a 180-deg roll into q_zero_.
    if (!centered_ && elapsed_sec_ >= 0.15 && ay > 0.3) {
        set_zero(q_);
    }

    // Head rotation relative to the recentered neutral pose, expressed in the NEUTRAL HEAD frame:
    //   q_head = conj(Y0) * (q * conj(q_zero)) * Y0
    // q * conj(q_zero) is the relative rotation in WORLD axes (cancels the ~31 deg PCB mount pitch);
    // conjugating by the recenter yaw Y0 re-expresses it in the user's forward-facing frame, so
    // pitch/roll never swap when recentering while facing away from the AHRS's initial yaw.
    const Quat q_head = centered_
        ? q_mul(q_mul(q_conj(q_yaw_zero_), q_mul(q_, q_conj(q_zero_))), q_yaw_zero_)
        : q_;

    float yaw_d = 0.0f, pitch_d = 0.0f, roll_d = 0.0f;
    quat_to_euler_pilot(q_head, yaw_d, pitch_d, roll_d);

    pose_.yaw_deg = yaw_d;
    pose_.pitch_deg = pitch_d;
    pose_.roll_deg = roll_d;
    pose_.qw = static_cast<float>(q_head.w);
    pose_.qx = static_cast<float>(q_head.x);
    pose_.qy = static_cast<float>(q_head.y);
    pose_.qz = static_cast<float>(q_head.z);
    pose_.bias_x_dps = static_cast<float>(bias_x_);
    pose_.bias_y_dps = static_cast<float>(bias_y_);
    pose_.bias_z_dps = static_cast<float>(bias_z_);
    pose_.gyro_x_dps = static_cast<float>(gx - bias_x_);
    pose_.gyro_y_dps = static_cast<float>(gy - bias_y_);
    pose_.gyro_z_dps = static_cast<float>(gz - bias_z_);
    pose_.acc_x = static_cast<float>(ax);
    pose_.acc_y = static_cast<float>(ay);
    pose_.acc_z = static_cast<float>(az);
    pose_.temperature_raw = sample.temperature_raw;
    pose_.timestamp_ns = sample.timestamp_ns;
    pose_.sample_count += 1;
    pose_.centered = centered_;
    pose_.bias_locked = bias_locked_;
}

}  // namespace xreal_xbx
