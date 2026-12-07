#include "xreal_xbx/device.hpp"
#include "xreal_xbx/protocol.hpp"

#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOKitLib.h>
#include <IOKit/hid/IOHIDKeys.h>
#include <IOKit/hid/IOHIDManager.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <ctime>

namespace xreal_xbx {
namespace {

int get_int_prop(IOHIDDeviceRef dev, CFStringRef key, int defval) {
    CFTypeRef ref = IOHIDDeviceGetProperty(dev, key);
    if (!ref || CFGetTypeID(ref) != CFNumberGetTypeID()) return defval;
    int val = defval;
    CFNumberGetValue(reinterpret_cast<CFNumberRef>(ref), kCFNumberIntType, &val);
    return val;
}

std::string get_str_prop(IOHIDDeviceRef dev, CFStringRef key) {
    CFTypeRef ref = IOHIDDeviceGetProperty(dev, key);
    if (!ref || CFGetTypeID(ref) != CFStringGetTypeID()) return {};
    char buf[256] = {0};
    if (CFStringGetCString(reinterpret_cast<CFStringRef>(ref), buf, sizeof(buf), kCFStringEncodingUTF8)) {
        return std::string(buf);
    }
    return {};
}

int get_usb_interface_number(IOHIDDeviceRef dev) {
    int ifnum = get_int_prop(dev, CFSTR("bInterfaceNumber"), -1);
    if (ifnum >= 0) return ifnum;
    io_service_t svc = IOHIDDeviceGetService(dev);
    io_registry_entry_t parent = 0;
    if (svc && IORegistryEntryGetParentEntry(svc, kIOServicePlane, &parent) == KERN_SUCCESS) {
        CFTypeRef ref = IORegistryEntryCreateCFProperty(parent, CFSTR("bInterfaceNumber"), kCFAllocatorDefault, 0);
        if (ref && CFGetTypeID(ref) == CFNumberGetTypeID()) {
            CFNumberGetValue(reinterpret_cast<CFNumberRef>(ref), kCFNumberIntType, &ifnum);
        }
        if (ref) CFRelease(ref);
        IOObjectRelease(parent);
    }
    return ifnum;
}

struct ReportPacket {
    std::array<uint8_t, kMaxReportSize> bytes{};
    size_t len = 0;
};

}  // namespace

uint64_t monotonic_time_ns() {
    struct timespec ts {};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL + static_cast<uint64_t>(ts.tv_nsec);
}

struct Device::Impl {
    Device* owner = nullptr;
    IOHIDManagerRef mgr = nullptr;
    IOHIDDeviceRef mcu_dev = nullptr;
    IOHIDDeviceRef imu_dev = nullptr;

    uint8_t mcu_rx_buf[kMaxReportSize] = {0};
    uint8_t imu_rx_buf[kMaxReportSize] = {0};

    // Dedicated CFRunLoop thread for async HID input callbacks
    std::thread runloop_thread;
    std::mutex rl_mutex;
    std::condition_variable rl_cv;
    CFRunLoopRef run_loop = nullptr;
    bool rl_ready = false;

    // MCU input report queue (protected by mcu_rx_mutex)
    std::mutex mcu_rx_mutex;
    std::condition_variable mcu_rx_cv;
    std::deque<ReportPacket> mcu_rx_queue;

    // IMU command reply queue (0xAA frames)
    std::mutex imu_reply_mutex;
    std::condition_variable imu_reply_cv;
    std::deque<ReportPacket> imu_reply_queue;

    // MCU write serialization (heartbeat thread vs commands)
    std::mutex mcu_tx_mutex;
    std::atomic<bool> hb_running{false};
    std::thread hb_thread;
    std::atomic<bool> detached{false};
    uint64_t mcu_connected_ns = 0;

    static void mcu_input_cb(void* ctx, IOReturn result, void* /*sender*/,
                             IOHIDReportType /*type*/, uint32_t /*report_id*/,
                             uint8_t* report, CFIndex report_length) {
        auto* self = static_cast<Impl*>(ctx);
        if (!self || result != kIOReturnSuccess || !report || report_length <= 0) return;

        ReportPacket pkt;
        pkt.len = std::min(static_cast<size_t>(report_length), static_cast<size_t>(kMaxReportSize));
        std::memcpy(pkt.bytes.data(), report, pkt.len);

        // Check for async button event (0x6C05)
        ButtonEvent ev {};
        if (parse_mcu_button_event(pkt.bytes.data(), pkt.len, ev)) {
            ev.host_monotonic_ns = monotonic_time_ns();
            // Ignore stale queued button presses within 500 ms of connect
            if (ev.host_monotonic_ns >= self->mcu_connected_ns + 500000000ULL) {
                ButtonCallback cb;
                {
                    std::lock_guard<std::mutex> lk(self->owner->cb_mutex_);
                    cb = self->owner->button_cb_;
                }
                if (cb) cb(ev);
            }
        }

        {
            std::lock_guard<std::mutex> lk(self->mcu_rx_mutex);
            if (self->mcu_rx_queue.size() >= 64) {
                self->mcu_rx_queue.pop_front();
            }
            self->mcu_rx_queue.push_back(pkt);
        }
        self->mcu_rx_cv.notify_all();
    }

    static void imu_input_cb(void* ctx, IOReturn result, void* /*sender*/,
                             IOHIDReportType /*type*/, uint32_t /*report_id*/,
                             uint8_t* report, CFIndex report_length) {
        auto* self = static_cast<Impl*>(ctx);
        if (!self || result != kIOReturnSuccess || !report || report_length <= 0) return;

        const size_t len = std::min(static_cast<size_t>(report_length), static_cast<size_t>(kMaxReportSize));

        // Check if this is an IMU command reply (head 0xAA, excluding 0xAA 0x53 init packet)
        if (len >= static_cast<size_t>(kImuHeaderSize) && report[0] == kImuHead && report[1] != 0x53) {
            ReportPacket pkt;
            pkt.len = len;
            std::memcpy(pkt.bytes.data(), report, len);
            {
                std::lock_guard<std::mutex> lk(self->imu_reply_mutex);
                if (self->imu_reply_queue.size() >= 16) self->imu_reply_queue.pop_front();
                self->imu_reply_queue.push_back(pkt);
            }
            self->imu_reply_cv.notify_all();
            return;
        }

        ImuSample sample {};
        if (parse_imu_report(report, len, sample) == ImuParseResult::Sample) {
            sample.host_monotonic_ns = monotonic_time_ns();
            self->owner->imu_packets_.fetch_add(1, std::memory_order_relaxed);
            ImuCallback cb;
            {
                std::lock_guard<std::mutex> lk(self->owner->cb_mutex_);
                cb = self->owner->imu_cb_;
            }
            if (cb) cb(sample);
        }
    }

    static void device_removal_cb(void* ctx, IOReturn /*result*/, void* /*sender*/) {
        auto* self = static_cast<Impl*>(ctx);
        if (!self) return;
        self->detached.store(true);
        self->hb_running.store(false);
        self->mcu_rx_cv.notify_all();
        self->imu_reply_cv.notify_all();
    }

    void start_runloop() {
        if (runloop_thread.joinable()) return;
        rl_ready = false;
        runloop_thread = std::thread([this]() {
            CFRunLoopRef rl = CFRunLoopGetCurrent();
            CFRetain(rl);
            // Add a dummy timer so CFRunLoopRun stays alive until stopped explicitly.
            CFRunLoopTimerContext tctx {};
            CFRunLoopTimerRef keepalive = CFRunLoopTimerCreate(
                kCFAllocatorDefault, CFAbsoluteTimeGetCurrent() + 3600.0, 3600.0, 0, 0,
                [](CFRunLoopTimerRef, void*) {}, &tctx);
            CFRunLoopAddTimer(rl, keepalive, kCFRunLoopDefaultMode);
            {
                std::lock_guard<std::mutex> lk(rl_mutex);
                run_loop = rl;
                rl_ready = true;
            }
            rl_cv.notify_all();

            CFRunLoopRun();

            CFRunLoopRemoveTimer(rl, keepalive, kCFRunLoopDefaultMode);
            CFRelease(keepalive);
            CFRelease(rl);
        });
        std::unique_lock<std::mutex> lk(rl_mutex);
        rl_cv.wait(lk, [this]() { return rl_ready; });
    }

    void stop_runloop() {
        CFRunLoopRef rl = nullptr;
        {
            std::lock_guard<std::mutex> lk(rl_mutex);
            rl = run_loop;
        }
        if (rl) {
            CFRunLoopStop(rl);
        }
        if (runloop_thread.joinable()) {
            runloop_thread.join();
        }
        std::lock_guard<std::mutex> lk(rl_mutex);
        run_loop = nullptr;
        rl_ready = false;
    }

    bool send_mcu_frame(const uint8_t frame[kMaxReportSize]) {
        if (!mcu_dev || detached.load()) return false;
        std::lock_guard<std::mutex> lk(mcu_tx_mutex);
        IOReturn r = IOHIDDeviceSetReport(mcu_dev, kIOHIDReportTypeOutput, 0, frame, kMaxReportSize);
        return r == kIOReturnSuccess;
    }

    void drain_mcu_queue() {
        std::lock_guard<std::mutex> lk(mcu_rx_mutex);
        mcu_rx_queue.clear();
    }

    bool pop_mcu_packet(ReportPacket& out, int timeout_ms) {
        std::unique_lock<std::mutex> lk(mcu_rx_mutex);
        if (!mcu_rx_cv.wait_for(lk, std::chrono::milliseconds(timeout_ms), [this]() {
                return !mcu_rx_queue.empty() || detached.load();
            })) {
            return false;
        }
        if (mcu_rx_queue.empty()) return false;
        out = mcu_rx_queue.front();
        mcu_rx_queue.pop_front();
        return true;
    }

    bool mcu_bootstrap_cmd(uint16_t msg_id, const uint8_t* data, size_t data_len, ReportPacket* reply_out = nullptr) {
        uint8_t frame[kMaxReportSize];
        if (build_mcu_command(frame, msg_id, data, data_len) < 0) return false;
        if (!send_mcu_frame(frame)) return false;

        for (int attempt = 0; attempt < kMcuResponseAttempts; ++attempt) {
            ReportPacket pkt;
            if (!pop_mcu_packet(pkt, kMcuResponseTimeoutMs)) {
                if (detached.load()) return false;
                continue;
            }
            if (pkt.len > 0 && pkt.bytes[0] == kMcuHead) {
                if (reply_out) *reply_out = pkt;
                return true;
            }
        }
        return false;
    }

    bool send_heartbeat_once(bool wait_ack) {
        uint8_t frame[kMaxReportSize];
        if (build_mcu_heartbeat(frame, monotonic_time_ns()) < 0) return false;
        if (!send_mcu_frame(frame)) return false;
        owner->heartbeats_sent_.fetch_add(1, std::memory_order_relaxed);
        if (!wait_ack) return true;

        for (int attempt = 0; attempt < kMcuResponseAttempts; ++attempt) {
            ReportPacket pkt;
            if (!pop_mcu_packet(pkt, kMcuResponseTimeoutMs)) {
                if (detached.load()) return false;
                continue;
            }
            if (pkt.len > 0 && pkt.bytes[0] == kMcuHead) return true;
        }
        return false;
    }

    void start_heartbeat_thread() {
        hb_running.store(true);
        hb_thread = std::thread([this]() {
            while (hb_running.load() && !detached.load()) {
                if (!send_heartbeat_once(false)) {
                    break;
                }
                // Sleep 100 ms in 10 ms slices so stop is responsive
                for (int i = 0; i < kHeartbeatIntervalMs / 10 && hb_running.load() && !detached.load(); ++i) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(10));
                }
            }
        });
    }

    void stop_heartbeat_thread() {
        hb_running.store(false);
        if (hb_thread.joinable()) {
            hb_thread.join();
        }
    }
};

Device::Device() : impl_(new Impl()) {
    impl_->owner = this;
}

Device::~Device() {
    close();
    delete impl_;
    impl_ = nullptr;
}

std::vector<DeviceInterfaceInfo> Device::enumerate() {
    std::vector<DeviceInterfaceInfo> out;
    IOHIDManagerRef mgr = IOHIDManagerCreate(kCFAllocatorDefault, kIOHIDOptionsTypeNone);
    if (!mgr) return out;

    CFMutableDictionaryRef match = CFDictionaryCreateMutable(
        kCFAllocatorDefault, 0, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
    int vid = static_cast<int>(kVendorId);
    CFNumberRef vid_num = CFNumberCreate(kCFAllocatorDefault, kCFNumberIntType, &vid);
    CFDictionarySetValue(match, CFSTR(kIOHIDVendorIDKey), vid_num);
    IOHIDManagerSetDeviceMatching(mgr, match);
    CFRelease(vid_num);
    CFRelease(match);

    if (IOHIDManagerOpen(mgr, kIOHIDOptionsTypeNone) != kIOReturnSuccess) {
        CFRelease(mgr);
        return out;
    }

    CFSetRef devs = IOHIDManagerCopyDevices(mgr);
    if (devs) {
        const CFIndex count = CFSetGetCount(devs);
        std::vector<const void*> arr(static_cast<size_t>(count));
        CFSetGetValues(devs, arr.data());
        for (CFIndex i = 0; i < count; ++i) {
            IOHIDDeviceRef d = reinterpret_cast<IOHIDDeviceRef>(const_cast<void*>(arr[static_cast<size_t>(i)]));
            DeviceInterfaceInfo info;
            info.vendor_id = static_cast<uint16_t>(get_int_prop(d, CFSTR(kIOHIDVendorIDKey), 0));
            info.product_id = static_cast<uint16_t>(get_int_prop(d, CFSTR(kIOHIDProductIDKey), 0));
            info.location_id = static_cast<uint32_t>(get_int_prop(d, CFSTR(kIOHIDLocationIDKey), 0));
            info.interface_number = get_usb_interface_number(d);
            info.usage_page = get_int_prop(d, CFSTR(kIOHIDPrimaryUsagePageKey), 0);
            info.usage = get_int_prop(d, CFSTR(kIOHIDPrimaryUsageKey), 0);
            info.max_input_report = get_int_prop(d, CFSTR(kIOHIDMaxInputReportSizeKey), 0);
            info.max_output_report = get_int_prop(d, CFSTR(kIOHIDMaxOutputReportSizeKey), 0);
            info.product = get_str_prop(d, CFSTR(kIOHIDProductKey));
            info.serial = get_str_prop(d, CFSTR(kIOHIDSerialNumberKey));
            out.push_back(std::move(info));
        }
        CFRelease(devs);
    }

    IOHIDManagerClose(mgr, kIOHIDOptionsTypeNone);
    CFRelease(mgr);

    std::sort(out.begin(), out.end(), [](const DeviceInterfaceInfo& a, const DeviceInterfaceInfo& b) {
        if (a.location_id != b.location_id) return a.location_id < b.location_id;
        return a.interface_number < b.interface_number;
    });
    return out;
}

bool Device::open_mcu(bool send_sdk_handshake) {
    close();
    last_error_.clear();
    firmware_version_.clear();
    impl_->detached.store(false);
    heartbeats_sent_.store(0);
    imu_packets_.store(0);

    impl_->mgr = IOHIDManagerCreate(kCFAllocatorDefault, kIOHIDOptionsTypeNone);
    if (!impl_->mgr) {
        last_error_ = "IOHIDManagerCreate failed";
        return false;
    }

    CFMutableDictionaryRef match = CFDictionaryCreateMutable(
        kCFAllocatorDefault, 0, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
    int vid = static_cast<int>(kVendorId);
    CFNumberRef vid_num = CFNumberCreate(kCFAllocatorDefault, kCFNumberIntType, &vid);
    CFDictionarySetValue(match, CFSTR(kIOHIDVendorIDKey), vid_num);
    IOHIDManagerSetDeviceMatching(impl_->mgr, match);
    CFRelease(vid_num);
    CFRelease(match);

    IOReturn r = IOHIDManagerOpen(impl_->mgr, kIOHIDOptionsTypeNone);
    if (r != kIOReturnSuccess) {
        last_error_ = "IOHIDManagerOpen failed";
        close();
        return false;
    }

    CFSetRef devs = IOHIDManagerCopyDevices(impl_->mgr);
    if (!devs) {
        last_error_ = "No XREAL HID devices found (VID 0x3318)";
        close();
        return false;
    }

    const CFIndex count = CFSetGetCount(devs);
    std::vector<const void*> arr(static_cast<size_t>(count));
    CFSetGetValues(devs, arr.data());
    for (CFIndex i = 0; i < count; ++i) {
        IOHIDDeviceRef d = reinterpret_cast<IOHIDDeviceRef>(const_cast<void*>(arr[static_cast<size_t>(i)]));
        const uint16_t pid = static_cast<uint16_t>(get_int_prop(d, CFSTR(kIOHIDProductIDKey), 0));
        if (!is_supported_pid(pid)) continue;
        const int ifnum = get_usb_interface_number(d);
        if (ifnum == kMcuInterfaceNumber && !impl_->mcu_dev) {
            impl_->mcu_dev = d;
            CFRetain(impl_->mcu_dev);
            product_id_ = pid;
            serial_number_ = get_str_prop(d, CFSTR(kIOHIDSerialNumberKey));
        } else if (ifnum == kImuInterfaceNumber && !impl_->imu_dev) {
            impl_->imu_dev = d;
            CFRetain(impl_->imu_dev);
        }
    }
    CFRelease(devs);

    if (!impl_->mcu_dev) {
        last_error_ = "XREAL XBX MCU interface (if=0) not found";
        close();
        return false;
    }

    r = IOHIDDeviceOpen(impl_->mcu_dev, kIOHIDOptionsTypeNone);
    if (r != kIOReturnSuccess) {
        last_error_ = "IOHIDDeviceOpen(MCU if=0) failed";
        close();
        return false;
    }

    impl_->start_runloop();
    impl_->mcu_connected_ns = monotonic_time_ns();

    IOHIDDeviceRegisterRemovalCallback(impl_->mcu_dev, &Impl::device_removal_cb, impl_);
    IOHIDDeviceRegisterInputReportCallback(
        impl_->mcu_dev, impl_->mcu_rx_buf, kMaxReportSize, &Impl::mcu_input_cb, impl_);
    IOHIDDeviceScheduleWithRunLoop(impl_->mcu_dev, impl_->run_loop, kCFRunLoopDefaultMode);

    // Give runloop a brief moment to receive & drain any stale queued MCU packets
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    impl_->drain_mcu_queue();

    // Bootstrap commands in exact order: 0x26, 0x57, 0x12(1), 0x02(1), 0x34, 0x35
    const uint8_t one[4] = {0x01, 0x00, 0x00, 0x00};
    struct Step {
        uint16_t id;
        const uint8_t* data;
        size_t len;
    };
    const Step steps[] = {
        {0x0026, nullptr, 0},
        {0x0057, nullptr, 0},
        {0x0012, one, sizeof(one)},
        {0x0002, one, sizeof(one)},
        {0x0034, nullptr, 0},
        {0x0035, nullptr, 0},
    };

    for (const auto& s : steps) {
        ReportPacket reply;
        if (!impl_->mcu_bootstrap_cmd(s.id, s.data, s.len, &reply)) {
            char err[128];
            std::snprintf(err, sizeof(err), "MCU bootstrap command 0x%04x failed/timed out", s.id);
            last_error_ = err;
            close();
            return false;
        }
        if (s.id == kMcuMsgFirmwareVersion) {
            auto payload = extract_mcu_data(reply.bytes.data(), reply.len);
            // Payload starts with status byte (0x00), followed by ASCII firmware string
            size_t start = (!payload.empty() && payload[0] == 0x00) ? 1 : 0;
            std::string fw;
            for (size_t k = start; k < payload.size(); ++k) {
                if (payload[k] == 0) break;
                if (payload[k] >= 0x20 && payload[k] <= 0x7E) fw.push_back(static_cast<char>(payload[k]));
            }
            firmware_version_ = fw;
        }
    }

    if (send_sdk_handshake) {
        const uint8_t sdk_ver[] = {'3', '.', '1', '.', '1'};
        if (!impl_->mcu_bootstrap_cmd(kMcuMsgSdkVersion, sdk_ver, sizeof(sdk_ver))) {
            last_error_ = "MCU SDK-version handshake (0x31 \"3.1.1\") failed";
            close();
            return false;
        }
    }

    // Two initial acknowledged heartbeats
    for (int i = 0; i < 2; ++i) {
        if (!impl_->send_heartbeat_once(true)) {
            last_error_ = "MCU initial heartbeat (0x1A) failed";
            close();
            return false;
        }
    }

    // Start continuous 100 ms heartbeat thread
    impl_->start_heartbeat_thread();
    mcu_open_.store(true);
    return true;
}

int Device::query_display_mode() {
    if (!mcu_open_.load() || !impl_->mcu_dev || impl_->detached.load()) {
        last_error_ = "MCU not open";
        return -1;
    }
    impl_->drain_mcu_queue();
    uint8_t frame[kMaxReportSize];
    build_mcu_command(frame, kMcuMsgGetDisplayMode, nullptr, 0);
    if (!impl_->send_mcu_frame(frame)) {
        last_error_ = "Failed sending 0x07 get display mode";
        return -1;
    }
    for (int attempt = 0; attempt < kMcuResponseAttempts; ++attempt) {
        ReportPacket pkt;
        if (!impl_->pop_mcu_packet(pkt, kMcuResponseTimeoutMs)) continue;
        if (parse_mcu_msg_id(pkt.bytes.data(), pkt.len) == static_cast<int>(kMcuMsgGetDisplayMode)) {
            auto data = extract_mcu_data(pkt.bytes.data(), pkt.len);
            if (data.size() >= 5 && data[0] == 0x00) {
                return static_cast<int>(static_cast<uint32_t>(data[1]) |
                                        (static_cast<uint32_t>(data[2]) << 8) |
                                        (static_cast<uint32_t>(data[3]) << 16) |
                                        (static_cast<uint32_t>(data[4]) << 24));
            }
            if (data.size() >= 2 && data[0] == 0x00) {
                return static_cast<int>(data[1]);
            }
            return -1;
        }
    }
    last_error_ = "Timed out waiting for 0x07 display mode reply";
    return -1;
}

bool Device::start_imu(ImuCallback on_sample) {
    if (!mcu_open_.load()) {
        last_error_ = "MCU must be opened before starting IMU";
        return false;
    }
    if (!impl_->imu_dev) {
        last_error_ = "XREAL XBX IMU interface (if=1) not found";
        return false;
    }
    if (imu_streaming_.load()) {
        stop_imu();
    }

    {
        std::lock_guard<std::mutex> lk(cb_mutex_);
        imu_cb_ = std::move(on_sample);
    }

    IOReturn r = IOHIDDeviceOpen(impl_->imu_dev, kIOHIDOptionsTypeNone);
    if (r != kIOReturnSuccess) {
        last_error_ = "IOHIDDeviceOpen(IMU if=1) failed";
        return false;
    }

    {
        std::lock_guard<std::mutex> lk(impl_->imu_reply_mutex);
        impl_->imu_reply_queue.clear();
    }

    IOHIDDeviceRegisterInputReportCallback(
        impl_->imu_dev, impl_->imu_rx_buf, kMaxReportSize, &Impl::imu_input_cb, impl_);
    IOHIDDeviceScheduleWithRunLoop(impl_->imu_dev, impl_->run_loop, kCFRunLoopDefaultMode);

    uint8_t cmd[kMaxReportSize];
    const uint8_t on_byte = 0x01;
    build_imu_command(cmd, kImuMsgStartStop, &on_byte, 1);

    r = IOHIDDeviceSetReport(impl_->imu_dev, kIOHIDReportTypeOutput, 0, cmd, kMaxReportSize);
    if (r != kIOReturnSuccess) {
        last_error_ = "Failed sending IMU START (0x19 {0x01})";
        stop_imu();
        return false;
    }

    // Wait briefly for 0x19 ACK (non-fatal if samples already started arriving)
    {
        std::unique_lock<std::mutex> lk(impl_->imu_reply_mutex);
        impl_->imu_reply_cv.wait_for(lk, std::chrono::milliseconds(500), [this]() {
            return !impl_->imu_reply_queue.empty() || imu_packets_.load() > 0 || impl_->detached.load();
        });
    }

    imu_streaming_.store(true);
    return true;
}

void Device::stop_imu() {
    const bool was_streaming = imu_streaming_.exchange(false);
    if (impl_->imu_dev) {
        if (was_streaming && !impl_->detached.load()) {
            uint8_t cmd[kMaxReportSize];
            const uint8_t off_byte = 0x00;
            build_imu_command(cmd, kImuMsgStartStop, &off_byte, 1);
            IOHIDDeviceSetReport(impl_->imu_dev, kIOHIDReportTypeOutput, 0, cmd, kMaxReportSize);
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        if (impl_->run_loop) {
            IOHIDDeviceUnscheduleFromRunLoop(impl_->imu_dev, impl_->run_loop, kCFRunLoopDefaultMode);
        }
        IOHIDDeviceRegisterInputReportCallback(impl_->imu_dev, impl_->imu_rx_buf, kMaxReportSize, nullptr, nullptr);
        IOHIDDeviceClose(impl_->imu_dev, kIOHIDOptionsTypeNone);
    }
    {
        std::lock_guard<std::mutex> lk(cb_mutex_);
        imu_cb_ = nullptr;
    }
}

void Device::close() {
    stop_imu();
    impl_->stop_heartbeat_thread();

    if (impl_->mcu_dev) {
        if (impl_->run_loop) {
            IOHIDDeviceUnscheduleFromRunLoop(impl_->mcu_dev, impl_->run_loop, kCFRunLoopDefaultMode);
        }
        IOHIDDeviceRegisterInputReportCallback(impl_->mcu_dev, impl_->mcu_rx_buf, kMaxReportSize, nullptr, nullptr);
        IOHIDDeviceRegisterRemovalCallback(impl_->mcu_dev, nullptr, nullptr);
        IOHIDDeviceClose(impl_->mcu_dev, kIOHIDOptionsTypeNone);
        CFRelease(impl_->mcu_dev);
        impl_->mcu_dev = nullptr;
    }

    if (impl_->imu_dev) {
        CFRelease(impl_->imu_dev);
        impl_->imu_dev = nullptr;
    }

    impl_->stop_runloop();

    if (impl_->mgr) {
        IOHIDManagerClose(impl_->mgr, kIOHIDOptionsTypeNone);
        CFRelease(impl_->mgr);
        impl_->mgr = nullptr;
    }

    mcu_open_.store(false);
}

void Device::set_button_callback(ButtonCallback cb) {
    std::lock_guard<std::mutex> lk(cb_mutex_);
    button_cb_ = std::move(cb);
}

}  // namespace xreal_xbx
