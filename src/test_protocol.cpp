#include "xreal_xbx/protocol.hpp"
#include <array>
#include "xreal_xbx/ahrs.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>

int main() {
    using namespace xreal_xbx;

    // 1. Standard IEEE CRC-32 vector ("123456789" -> 0xCBF43926)
    const char* vec = "123456789";
    uint32_t crc = crc32_ieee(reinterpret_cast<const uint8_t*>(vec), 9);
    assert(crc == 0xCBF43926u);

    // 2. MCU SDK-version handshake frame (0x31, "3.1.1")
    uint8_t mcu[kMaxReportSize];
    const uint8_t sdk[] = {'3', '.', '1', '.', '1'};
    int n = build_mcu_command(mcu, kMcuMsgSdkVersion, sdk, sizeof(sdk));
    assert(n == 27);
    assert(mcu[0] == 0xFD);
    assert(mcu[5] == 22 && mcu[6] == 0);  // 17 + 5
    assert(parse_mcu_msg_id(mcu, static_cast<size_t>(n)) == 0x31);
    auto extracted = extract_mcu_data(mcu, static_cast<size_t>(n));
    assert(extracted.size() == 5 && std::memcmp(extracted.data(), sdk, 5) == 0);

    // 3. IMU start command (0x19, {0x01})
    uint8_t imu_cmd[kMaxReportSize];
    const uint8_t start_byte = 0x01;
    int m = build_imu_command(imu_cmd, kImuMsgStartStop, &start_byte, 1);
    assert(m == 9);
    assert(imu_cmd[0] == 0xAA);
    assert(imu_cmd[5] == 4 && imu_cmd[6] == 0);  // 3 + 1
    assert(parse_imu_reply_msg_id(imu_cmd, static_cast<size_t>(m)) == 0x19);

    // 4. Synthetic 64-byte IMU sample packet (verify signed 24-bit LE negative & positive)
    uint8_t pkt[kMaxReportSize] = {0};
    pkt[0] = 0x01;
    pkt[1] = 0x02;
    // timestamp = 1,000,000 ns
    pkt[4] = 0x40; pkt[5] = 0x42; pkt[6] = 0x0F;
    // gyro mul = 2000, div = 100000 -> scale = 0.02
    pkt[12] = 0xD0; pkt[13] = 0x07;
    pkt[14] = 0xA0; pkt[15] = 0x86; pkt[16] = 0x01; pkt[17] = 0x00;
    // gyro_x = +500 (0x0001F4), gyro_y = -500 (0xFFFE0C), gyro_z = 0
    pkt[18] = 0xF4; pkt[19] = 0x01; pkt[20] = 0x00;
    pkt[21] = 0x0C; pkt[22] = 0xFE; pkt[23] = 0xFF;
    // acc mul = 1, div = 1000, acc_z = +1000 -> 1.0g
    pkt[27] = 0x01; pkt[28] = 0x00;
    pkt[29] = 0xE8; pkt[30] = 0x03;
    pkt[39] = 0xE8; pkt[40] = 0x03; pkt[41] = 0x00;

    ImuSample s {};
    assert(parse_imu_report(pkt, sizeof(pkt), s) == ImuParseResult::Sample);
    assert(s.timestamp_ns == 1000000ULL);
    assert(std::fabs(s.gyro_x_dps - 10.0f) < 1e-4f);
    assert(std::fabs(s.gyro_y_dps + 10.0f) < 1e-4f);
    assert(std::fabs(s.acc_z - 1.0f) < 1e-4f);

    // 5. AHRS world-frame recenter test with 31 deg internal PCB mount pitch:
    // Simulate a pure +30 deg horizontal yaw RIGHT around world UP (0, 0.515, 0.857) in raw sensor frame!
    Ahrs3DoF ahrs;
    const double mount_rad = 31.0 * 3.14159265358979323846 / 180.0;
    const float sy = static_cast<float>(std::sin(mount_rad));
    const float sz = static_cast<float>(std::cos(mount_rad));
    // Hold stationary for 0.3s to initialize & auto-center
    uint64_t ts = 1000000000ULL;
    for (int i = 0; i < 300; ++i) {
        ImuSample st {};
        st.timestamp_ns = ts;
        st.acc_x = 0.0f; st.acc_y = sy; st.acc_z = sz;
        ahrs.update(st);
        ts += 1000000ULL;
    }
    ahrs.recenter();
    // Rotate RIGHT (+30 deg yaw) over 1.0s = -30 dps around world UP -> raw_gy = -30*sin(31), raw_gz = -30*cos(31)
    for (int i = 0; i < 1000; ++i) {
        ImuSample rot {};
        rot.timestamp_ns = ts;
        rot.gyro_x_dps = 0.0f;
        rot.gyro_y_dps = -30.0f * sy;
        rot.gyro_z_dps = -30.0f * sz;
        rot.acc_x = 0.0f; rot.acc_y = sy; rot.acc_z = sz;
        ahrs.update(rot);
        ts += 1000000ULL;
    }
    Pose3DoF p_yaw = ahrs.pose();
    assert(std::fabs(p_yaw.yaw_deg - 30.0f) < 1.0f);
    assert(std::fabs(p_yaw.pitch_deg) < 1.0f);
    assert(std::fabs(p_yaw.roll_deg) < 1.0f);

    // Now test Look UP (+20 deg pitch) -> raw_gx = -20 dps for 1.0s
    ahrs.reset();
    for (int i = 0; i < 300; ++i) {
        ImuSample st {};
        st.timestamp_ns = ts;
        st.acc_x = 0.0f; st.acc_y = sy; st.acc_z = sz;
        ahrs.update(st);
        ts += 1000000ULL;
    }
    ahrs.recenter();
    for (int i = 0; i < 1000; ++i) {
        ImuSample rot {};
        rot.timestamp_ns = ts;
        rot.gyro_x_dps = -20.0f;
        const double ang = mount_rad - (20.0 * (i + 1) / 1000.0) * 3.14159265358979323846 / 180.0;
        rot.acc_x = 0.0f; rot.acc_y = static_cast<float>(std::sin(ang)); rot.acc_z = static_cast<float>(std::cos(ang));
        ahrs.update(rot);
        ts += 1000000ULL;
    }
    Pose3DoF p_pitch = ahrs.pose();
    assert(std::fabs(p_pitch.pitch_deg - 20.0f) < 1.0f);
    assert(std::fabs(p_pitch.yaw_deg) < 1.0f);
    assert(std::fabs(p_pitch.roll_deg) < 1.0f);

    // 6. Regression (pitch/roll swap): turn 90 deg right, RECENTER, then look up 20 deg and
    //    tilt right 15 deg. Simulates true head motion with the 31 deg PCB mount (M = Rx(-31)).
    {
        using M3 = std::array<std::array<double, 3>, 3>;
        auto mul = [](const M3& a, const M3& b) {
            M3 r{};
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j)
                    r[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
            return r;
        };
        auto tr = [](const M3& a) {
            M3 r{};
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j) r[i][j] = a[j][i];
            return r;
        };
        auto mv = [](const M3& a, const double v[3], double out[3]) {
            for (int i = 0; i < 3; ++i) out[i] = a[i][0] * v[0] + a[i][1] * v[1] + a[i][2] * v[2];
        };
        auto rodrigues = [](const double w[3], double dt) {
            const double ang = std::sqrt(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]) * dt;
            M3 r{{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
            if (ang < 1e-12) return r;
            const double k[3] = {w[0] * dt / ang, w[1] * dt / ang, w[2] * dt / ang};
            const double c = std::cos(ang), s = std::sin(ang), v = 1.0 - c;
            r = {{{c + k[0] * k[0] * v, k[0] * k[1] * v - k[2] * s, k[0] * k[2] * v + k[1] * s},
                  {k[1] * k[0] * v + k[2] * s, c + k[1] * k[1] * v, k[1] * k[2] * v - k[0] * s},
                  {k[2] * k[0] * v - k[1] * s, k[2] * k[1] * v + k[0] * s, c + k[2] * k[2] * v}}};
            return r;
        };
        const double d2r = 3.14159265358979323846 / 180.0;
        const double cm = std::cos(-mount_rad), sm = std::sin(-mount_rad);
        const M3 mount{{{1, 0, 0}, {0, cm, -sm}, {0, sm, cm}}};  // sensor = head * mount
        M3 head{{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};

        Ahrs3DoF a2;
        // Step the simulated head with head-frame body rate w_head (deg/s) for n ms.
        auto run = [&](double wx, double wy, double wz, int n) {
            const double wh[3] = {wx * d2r, wy * d2r, wz * d2r};
            for (int i = 0; i < n; ++i) {
                head = mul(head, rodrigues(wh, 0.001));
                const M3 sensor = mul(head, mount);
                double ws[3], up_s[3];
                mv(tr(mount), wh, ws);               // body rate in sensor (pilot) frame, rad/s
                const double up_w[3] = {0.0, 1.0, 0.0};
                mv(tr(sensor), up_w, up_s);          // world up seen by sensor (pilot frame)
                ImuSample smp{};
                smp.timestamp_ns = ts;
                // pilot (x,y,z) = (-raw_x, raw_z, raw_y)
                smp.gyro_x_dps = static_cast<float>(-ws[0] / d2r);
                smp.gyro_y_dps = static_cast<float>(ws[2] / d2r);
                smp.gyro_z_dps = static_cast<float>(ws[1] / d2r);
                smp.acc_x = static_cast<float>(-up_s[0]);
                smp.acc_y = static_cast<float>(up_s[2]);
                smp.acc_z = static_cast<float>(up_s[1]);
                a2.update(smp);
                ts += 1000000ULL;
            }
        };
        run(0, 0, 0, 300);        // init + auto-center
        run(0, -90, 0, 1000);     // yaw RIGHT 90 deg (yaw+ right => Ry(-yaw))
        run(0, 0, 0, 200);
        a2.recenter();
        run(20, 0, 0, 1000);      // look UP 20 deg (Rx(+pitch))
        const Pose3DoF pu = a2.pose();
        std::printf("  after 90deg-turn recenter + look up 20: yaw=%.2f pitch=%.2f roll=%.2f\n",
                    pu.yaw_deg, pu.pitch_deg, pu.roll_deg);
        assert(std::fabs(pu.pitch_deg - 20.0f) < 1.0f);
        assert(std::fabs(pu.roll_deg) < 1.0f);
        assert(std::fabs(pu.yaw_deg) < 1.0f);
        run(-20, 0, 0, 1000);     // back to level
        run(0, 0, -15, 1000);     // tilt RIGHT 15 deg (Rz(-roll))
        const Pose3DoF pr = a2.pose();
        std::printf("  after 90deg-turn recenter + tilt right 15: yaw=%.2f pitch=%.2f roll=%.2f\n",
                    pr.yaw_deg, pr.pitch_deg, pr.roll_deg);
        assert(std::fabs(pr.roll_deg - 15.0f) < 1.0f);
        assert(std::fabs(pr.pitch_deg) < 1.0f);
        assert(std::fabs(pr.yaw_deg) < 1.0f);
    }

    std::printf("All xreal_xbx protocol & AHRS unit tests PASSED (yaw=%.2f, pitch=%.2f).\n",
                p_yaw.yaw_deg, p_pitch.pitch_deg);
    return 0;
}
