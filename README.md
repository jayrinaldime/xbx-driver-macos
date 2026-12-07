# xbx-driver-macos

Native Apple Silicon (`arm64`) macOS **C++17** driver and **1 kHz Mahony AHRS** library for **XREAL `xbx a01+` / `a01`** AR glasses (`VID 0x3318`, `PID 0x0440` / `0x0442`), using Apple's native `IOKit` (`IOHIDManager` / `IOHIDDevice`) framework with **zero external dependencies**.

Works non-root alongside active DisplayPort Alt Mode video.

## Features
- Native `IOKit` async HID callbacks (~1,000 Hz 6-axis IMU)
- Automatic MCU bootstrap handshake (`0x31`) and 100 ms heartbeat (`0x1A`)
- Built-in Mahony AHRS sensor fusion + online stationary gyro bias calibration + level-horizon recentering
- Physical glasses button event detection (Menu/X, `+`, `-` click & hold)
- Exports static library (`libxreal_xbx.a`), shared library with C ABI (`libxreal_xbx.dylib`), and standalone CLI (`xreal_xbx_cli`)

## Build & Test
```bash
make        # builds build/libxreal_xbx.a, build/libxreal_xbx.dylib, build/xreal_xbx_cli
make test   # runs protocol & AHRS unit tests
```

## Protocol Documentation
See [docs/xreal_xbx_protocol.md](./docs/xreal_xbx_protocol.md) for the reverse-engineered USB HID protocol reference.

## License
[MIT](./LICENSE). XREAL is a trademark of XREAL, Inc. This project is an independent clean-room open-source implementation.
