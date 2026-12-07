#include "xreal_xbx/device.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <thread>

namespace {

std::atomic<bool> g_stop{false};

void handle_signal(int) {
    g_stop.store(true);
}

int cmd_list() {
    const auto devs = xreal_xbx::Device::enumerate();
    if (devs.empty()) {
        std::printf("No XREAL HID interfaces found (VID 0x%04x).\n", xreal_xbx::kVendorId);
        return 1;
    }
    std::printf("Found %zu XREAL HID interface(s):\n", devs.size());
    for (const auto& d : devs) {
        const char* role = (d.interface_number == 0) ? "MCU"
                         : (d.interface_number == 1) ? "IMU"
                         : "OTHER";
        std::printf("  if=%d (%s) VID=0x%04x PID=0x%04x supported=%s Product=\"%s\" Serial=\"%s\" "
                    "UsagePage=0x%04x Usage=0x%04x In=%dB Out=%dB Loc=0x%08x\n",
                    d.interface_number, role, d.vendor_id, d.product_id,
                    xreal_xbx::is_supported_pid(d.product_id) ? "yes" : "no",
                    d.product.c_str(), d.serial.c_str(),
                    d.usage_page, d.usage, d.max_input_report, d.max_output_report, d.location_id);
    }
    return 0;
}

int cmd_mcu_test(double duration_sec, bool send_sdk_handshake) {
    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);

    xreal_xbx::Device dev;
    dev.set_button_callback([](const xreal_xbx::ButtonEvent& ev) {
        std::printf("[BUTTON] btn=%u event=%u val=%u\n", ev.button, ev.event, ev.value);
        std::fflush(stdout);
    });

    std::printf("Opening XREAL XBX MCU (send_sdk_handshake=%s)...\n", send_sdk_handshake ? "true" : "false");
    if (!dev.open_mcu(send_sdk_handshake)) {
        std::fprintf(stderr, "ERROR: open_mcu failed: %s\n", dev.last_error().c_str());
        return 1;
    }

    std::printf("MCU OPEN OK: PID=0x%04x Serial=\"%s\" Firmware=\"%s\"\n",
                dev.product_id(), dev.serial_number().c_str(), dev.firmware_version().c_str());

    const int disp_mode = dev.query_display_mode();
    if (disp_mode >= 0) {
        const char* mode_name = (disp_mode == static_cast<int>(xreal_xbx::kDisplayMode2D)) ? "2D"
                              : (disp_mode == static_cast<int>(xreal_xbx::kDisplayMode3DHalfSbs)) ? "3D half-SBS"
                              : "unknown";
        std::printf("Display mode (0x07): 0x%02x (%s)\n", disp_mode, mode_name);
    } else {
        std::printf("Display mode query (0x07) failed: %s\n", dev.last_error().c_str());
    }

    const auto t0 = std::chrono::steady_clock::now();
    while (!g_stop.load()) {
        const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        if (duration_sec > 0.0 && elapsed >= duration_sec) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    const uint64_t hbs = dev.heartbeat_count();
    dev.close();
    std::printf("MCU closed cleanly. Heartbeats sent: %llu\n", static_cast<unsigned long long>(hbs));
    return 0;
}

int cmd_stream(double duration_sec, int print_hz) {
    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);

    xreal_xbx::Device dev;
    dev.set_button_callback([](const xreal_xbx::ButtonEvent& ev) {
        std::printf("[BUTTON] btn=%u event=%u val=%u\n", ev.button, ev.event, ev.value);
        std::fflush(stdout);
    });

    if (!dev.open_mcu(true)) {
        std::fprintf(stderr, "ERROR: open_mcu failed: %s\n", dev.last_error().c_str());
        return 1;
    }
    std::printf("MCU OPEN OK: PID=0x%04x Serial=\"%s\" Firmware=\"%s\"\n",
                dev.product_id(), dev.serial_number().c_str(), dev.firmware_version().c_str());

    std::mutex stat_mu;
    xreal_xbx::ImuSample latest {};
    bool have_sample = false;
    uint64_t first_dev_ts = 0;
    uint64_t last_dev_ts = 0;
    uint64_t non_monotonic = 0;
    double sum_gx = 0, sum_gy = 0, sum_gz = 0;
    double sum_ax = 0, sum_ay = 0, sum_az = 0;
    uint64_t mag_nonzero = 0;
    uint64_t sample_count = 0;

    if (!dev.start_imu([&](const xreal_xbx::ImuSample& s) {
            std::lock_guard<std::mutex> lk(stat_mu);
            if (!have_sample) {
                first_dev_ts = s.timestamp_ns;
                have_sample = true;
            } else if (s.timestamp_ns <= last_dev_ts) {
                ++non_monotonic;
            }
            last_dev_ts = s.timestamp_ns;
            latest = s;
            sum_gx += s.gyro_x_dps;
            sum_gy += s.gyro_y_dps;
            sum_gz += s.gyro_z_dps;
            sum_ax += s.acc_x;
            sum_ay += s.acc_y;
            sum_az += s.acc_z;
            if (s.mag_x_raw != 0 || s.mag_y_raw != 0 || s.mag_z_raw != 0) ++mag_nonzero;
            ++sample_count;
        })) {
        std::fprintf(stderr, "ERROR: start_imu failed: %s\n", dev.last_error().c_str());
        dev.close();
        return 1;
    }

    std::printf("IMU stream started (duration=%.1fs)...\n", duration_sec);
    const auto t0 = std::chrono::steady_clock::now();
    const int sleep_ms = (print_hz > 0) ? std::max(10, 1000 / print_hz) : 100;

    while (!g_stop.load()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(sleep_ms));
        const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        xreal_xbx::ImuSample snap {};
        uint64_t cnt = 0;
        {
            std::lock_guard<std::mutex> lk(stat_mu);
            snap = latest;
            cnt = sample_count;
        }
        if (cnt > 0) {
            const double hz = cnt / std::max(elapsed, 1e-6);
            const double acc_norm = std::sqrt(
                snap.acc_x * snap.acc_x + snap.acc_y * snap.acc_y + snap.acc_z * snap.acc_z);
            std::printf("t=%5.2fs n=%6llu (%6.1f Hz) | gyro=(%+7.2f,%+7.2f,%+7.2f) dps | "
                        "acc=(%+6.3f,%+6.3f,%+6.3f) |a|=%.3f | mag=(%d,%d,%d) temp=%d\n",
                        elapsed, static_cast<unsigned long long>(cnt), hz,
                        snap.gyro_x_dps, snap.gyro_y_dps, snap.gyro_z_dps,
                        snap.acc_x, snap.acc_y, snap.acc_z, acc_norm,
                        snap.mag_x_raw, snap.mag_y_raw, snap.mag_z_raw, snap.temperature_raw);
            std::fflush(stdout);
        } else {
            std::printf("t=%5.2fs waiting for IMU samples (hb=%llu)...\n",
                        elapsed, static_cast<unsigned long long>(dev.heartbeat_count()));
            std::fflush(stdout);
        }
        if (duration_sec > 0.0 && elapsed >= duration_sec) break;
    }

    const double total_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    dev.close();

    std::lock_guard<std::mutex> lk(stat_mu);
    const double dev_s = (last_dev_ts > first_dev_ts) ? (last_dev_ts - first_dev_ts) * 1e-9 : 0.0;
    std::printf("\n=== SUMMARY ===\n");
    std::printf("Samples: %llu in %.3fs (host %.1f Hz, device-ts %.1f Hz) | non_monotonic=%llu | heartbeats=%llu\n",
                static_cast<unsigned long long>(sample_count), total_s,
                sample_count / std::max(total_s, 1e-6),
                (dev_s > 0.0) ? ((sample_count > 1 ? sample_count - 1 : 0) / dev_s) : 0.0,
                static_cast<unsigned long long>(non_monotonic),
                static_cast<unsigned long long>(dev.heartbeat_count()));
    if (sample_count > 0) {
        const double inv = 1.0 / static_cast<double>(sample_count);
        const double mx = sum_ax * inv, my = sum_ay * inv, mz = sum_az * inv;
        std::printf("Mean gyro (dps):  x=%+.4f  y=%+.4f  z=%+.4f\n",
                    sum_gx * inv, sum_gy * inv, sum_gz * inv);
        std::printf("Mean accel:       x=%+.4f  y=%+.4f  z=%+.4f  (|a|=%.4f)\n",
                    mx, my, mz, std::sqrt(mx * mx + my * my + mz * mz));
        std::printf("Mag nonzero pkts: %llu / %llu (mag_mul=%d, mag_div=%d)\n",
                    static_cast<unsigned long long>(mag_nonzero),
                    static_cast<unsigned long long>(sample_count),
                    latest.mag_mul, latest.mag_div);
    }
    return (sample_count > 0) ? 0 : 1;
}

void print_usage(const char* argv0) {
    std::printf("Usage: %s <command> [options]\n"
                "Commands:\n"
                "  list                          Enumerate connected XREAL HID interfaces\n"
                "  mcu-test [sec] [--no-sdk]     Run MCU bootstrap + heartbeat test (default 2.0s)\n"
                "  stream [sec] [print_hz]       Unlock MCU + stream live IMU packets (default 3.0s, 5 Hz print)\n"
                "  axis-cal                      Guided voice-cued physical axis & magnetometer calibration\n",
                argv0);
}

int cmd_axis_cal() {
    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);

    xreal_xbx::Device dev;
    if (!dev.open_mcu(true)) {
        std::fprintf(stderr, "ERROR: open_mcu failed: %s\n", dev.last_error().c_str());
        return 1;
    }

    struct PhaseStats {
        uint64_t n = 0;
        double sum_gx = 0, sum_gy = 0, sum_gz = 0;
        double int_gx = 0, int_gy = 0, int_gz = 0;
        uint64_t hold_n = 0;
        double hold_ax = 0, hold_ay = 0, hold_az = 0;
        double hold_mx = 0, hold_my = 0, hold_mz = 0;
        uint64_t prev_ts = 0;
        uint64_t hold_start_ns = 0;
    };

    std::mutex mu;
    bool recording = false;
    PhaseStats cur {};
    double bias_x = 0, bias_y = 0, bias_z = 0;

    if (!dev.start_imu([&](const xreal_xbx::ImuSample& s) {
            std::lock_guard<std::mutex> lk(mu);
            if (!recording) return;
            double dt = 0.0;
            if (cur.prev_ts > 0 && s.timestamp_ns > cur.prev_ts) {
                dt = static_cast<double>(s.timestamp_ns - cur.prev_ts) * 1e-9;
                if (dt > 0.05) dt = 0.0;
            }
            cur.prev_ts = s.timestamp_ns;
            cur.sum_gx += s.gyro_x_dps;
            cur.sum_gy += s.gyro_y_dps;
            cur.sum_gz += s.gyro_z_dps;
            cur.int_gx += (s.gyro_x_dps - bias_x) * dt;
            cur.int_gy += (s.gyro_y_dps - bias_y) * dt;
            cur.int_gz += (s.gyro_z_dps - bias_z) * dt;
            if (s.host_monotonic_ns >= cur.hold_start_ns) {
                cur.hold_ax += s.acc_x;
                cur.hold_ay += s.acc_y;
                cur.hold_az += s.acc_z;
                const double mx = static_cast<double>(static_cast<uint16_t>(s.mag_x_raw)) - 32768.0;
                const double my = static_cast<double>(static_cast<uint16_t>(s.mag_y_raw)) - 32768.0;
                const double mz = static_cast<double>(static_cast<uint16_t>(s.mag_z_raw)) - 32768.0;
                cur.hold_mx += mx;
                cur.hold_my += my;
                cur.hold_mz += mz;
                ++cur.hold_n;
            }
            ++cur.n;
        })) {
        std::fprintf(stderr, "ERROR: start_imu failed: %s\n", dev.last_error().c_str());
        dev.close();
        return 1;
    }

    auto speak_sync = [](const char* text) {
        char cmd[512];
        std::snprintf(cmd, sizeof(cmd), "say -r 145 \"%s\"", text);
        std::system(cmd);
    };
    auto speak_async = [](const char* text) {
        char cmd[512];
        std::snprintf(cmd, sizeof(cmd), "say -r 145 \"%s\" &", text);
        std::system(cmd);
    };

    auto run_phase = [&](const char* name, const char* cue, int ms, int hold_last_ms, bool do_record) -> PhaseStats {
        std::printf("\n>>> %s (%s) [%.1fs]...\n", name, cue, ms / 1000.0);
        std::fflush(stdout);
        const uint64_t now_ns = xreal_xbx::monotonic_time_ns();
        const int wait_before_hold_ms = std::max(0, ms - hold_last_ms);
        if (do_record) {
            std::lock_guard<std::mutex> lk(mu);
            cur = PhaseStats {};
            cur.hold_start_ns = now_ns + static_cast<uint64_t>(wait_before_hold_ms) * 1000000ULL;
            recording = true;
        }
        speak_async(cue);
        std::this_thread::sleep_for(std::chrono::milliseconds(ms));
        PhaseStats out {};
        if (do_record) {
            std::lock_guard<std::mutex> lk(mu);
            recording = false;
            out = cur;
        }
        return out;
    };

    // Discard buffered startup packets while giving clear lead-in
    std::printf("Starting axis calibration...\n");
    std::fflush(stdout);
    speak_sync("Starting calibration. Look straight ahead and keep your head level.");
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));

    PhaseStats level = run_phase("PHASE 1: LEVEL STILL", "Step 1. Hold still.", 4000, 3000, true);
    if (level.n > 0) {
        bias_x = level.sum_gx / level.n;
        bias_y = level.sum_gy / level.n;
        bias_z = level.sum_gz / level.n;
    }

    PhaseStats yaw_l = run_phase("PHASE 2: TURN LEFT", "Step 2. Slowly turn your head left, and hold.", 6000, 1500, true);
    run_phase("PAUSE", "Return to center.", 4000, 0, false);

    PhaseStats pitch_u = run_phase("PHASE 3: LOOK UP", "Step 3. Slowly look up, and hold.", 6000, 1500, true);
    run_phase("PAUSE", "Return to center.", 4000, 0, false);

    PhaseStats roll_r = run_phase("PHASE 4: TILT RIGHT", "Step 4. Slowly tilt your right ear down, and hold.", 6000, 1500, true);
    speak_sync("Calibration complete. Thank you.");

    dev.close();

    auto dump = [](const char* label, const PhaseStats& p) {
        if (p.n == 0) {
            std::printf("%-18s: NO SAMPLES\n", label);
            return;
        }
        const double hinv = (p.hold_n > 0) ? (1.0 / static_cast<double>(p.hold_n)) : 0.0;
        std::printf("%-18s (n=%4llu, hold=%4llu): int_deg=(%+6.1f, %+6.1f, %+6.1f) | "
                    "hold_acc=(%+.3f, %+.3f, %+.3f) | hold_mag_off=(%+.1f, %+.1f, %+.1f)\n",
                    label, static_cast<unsigned long long>(p.n), static_cast<unsigned long long>(p.hold_n),
                    p.int_gx, p.int_gy, p.int_gz,
                    p.hold_ax * hinv, p.hold_ay * hinv, p.hold_az * hinv,
                    p.hold_mx * hinv, p.hold_my * hinv, p.hold_mz * hinv);
    };

    std::printf("\n=== XREAL XBX A01+ AXIS CALIBRATION RESULTS ===\n");
    std::printf("Stationary gyro bias (dps): x=%+.4f  y=%+.4f  z=%+.4f\n", bias_x, bias_y, bias_z);
    dump("1. LEVEL STILL", level);
    dump("2. TURN LEFT", yaw_l);
    dump("3. LOOK UP", pitch_u);
    dump("4. TILT RIGHT", roll_r);

    auto dominant = [](double x, double y, double z, const char* motion) {
        const double ax = std::fabs(x), ay = std::fabs(y), az = std::fabs(z);
        char axis = 'X';
        double val = x;
        if (ay >= ax && ay >= az) { axis = 'Y'; val = y; }
        else if (az >= ax && az >= ay) { axis = 'Z'; val = z; }
        std::printf("  %-14s -> dominant raw gyro axis = %c%c (%+.1f deg)\n",
                    motion, (val >= 0.0) ? '+' : '-', axis, val);
    };
    std::printf("\nDominant rotation axes:\n");
    dominant(yaw_l.int_gx, yaw_l.int_gy, yaw_l.int_gz, "Yaw LEFT");
    dominant(pitch_u.int_gx, pitch_u.int_gy, pitch_u.int_gz, "Pitch UP");
    dominant(roll_r.int_gx, roll_r.int_gy, roll_r.int_gz, "Roll RIGHT");
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2 || std::strcmp(argv[1], "list") == 0) {
        return cmd_list();
    }
    if (std::strcmp(argv[1], "mcu-test") == 0) {
        double sec = 2.0;
        bool sdk = true;
        for (int i = 2; i < argc; ++i) {
            if (std::strcmp(argv[i], "--no-sdk") == 0) sdk = false;
            else sec = std::atof(argv[i]);
        }
        return cmd_mcu_test(sec, sdk);
    }
    if (std::strcmp(argv[1], "stream") == 0) {
        double sec = (argc >= 3) ? std::atof(argv[2]) : 3.0;
        int hz = (argc >= 4) ? std::atoi(argv[3]) : 5;
        return cmd_stream(sec, hz);
    }
    if (std::strcmp(argv[1], "axis-cal") == 0) {
        return cmd_axis_cal();
    }
    print_usage(argv[0]);
    return 1;
}
