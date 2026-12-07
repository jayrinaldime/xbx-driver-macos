# XREAL xbx (`a01` / `a01+`) Documentation & USB HID Protocol (`docs/xreal_xbx_protocol.md`)

Reference documentation for the **XREAL xbx** ("X by XREAL") lightweight AR/display glasses (**`xbx a01`** / **`xbx a01+`**), covering official SDK status, simultaneous monitor + sensor operation on macOS, and the community reverse-engineered USB HID protocol.

> **Important:** XREAL does **not** publish an official desktop/macOS SDK or USB HID protocol specification for the `xbx` series. All low-level protocol details below come from clean-room community reverse engineering and real-hardware testing.

---

## 1. Hardware & Product Overview

* **Models:** `xbx a01` (China) and `xbx a01+` (global/Japan, retail model `P1012`), launched July 2026 under XREAL's lightweight `xbx` sub-brand.
* **Weight:** ~62 g with detachable front frame / 56 g without.
* **Display:** Dual 0.6" SeeYa Micro-OLED, 50° FoV, up to 120 Hz, 1,600 nits eye brightness, native HDR10 / AI-HDR:
  * **2D Mode:** `1920 × 1080` per eye (mirrored)
  * **3D Mode:** `3840 × 1080` (full SBS) or `1920 × 1080` (half-width SBS)
* **Video & Power:** Single USB Type-C cable using **DisplayPort (DP) Alt Mode**; bus-powered (`5V / 1A`, no internal battery).
* **Onboard Sensors:** Built-in **6-axis IMU** (3-axis gyroscope + 3-axis accelerometer, streaming ~860–1000 Hz over USB HID). **No SLAM/tracking cameras** → **3DoF rotation only** (no native 6DoF positional translation).
* **Why reviews call it "0DoF":** Unlike XREAL One (which has an onboard X1 chip for standalone screen pinning), `xbx a01+` only uses its IMU natively for light spatial anti-shake/stabilization. Full 3DoF head tracking is achieved by reading the raw IMU over USB HID and running an AHRS sensor-fusion filter on the host.

---

## 2. Official Documentation & Developer API Status

| Resource | URL | Scope for `xbx a01 / a01+` |
| --- | --- | --- |
| User Tutorials & OSD Docs | https://tutorials.xreal.com | Official setup, OSD modes (Standard/Cinema/Eye Care), HDR, anti-shake, 3D SBS, button controls, and 3D-printable front frame files |
| XREAL Developer Hub | https://developer.xreal.com | Unified **XREAL SDK** for Unity (`com.xreal.xr` / `Unity.XR.XREAL`, replacing legacy NRSDK) |
| Official SDK Docs | https://docs.xreal.com | Targets **Unity on Android** (primarily XREAL Beam Pro / NebulaOS and select Snapdragon Samsung phones); lists Air, Air 2 Ultra, and One series |

* **No official macOS / Linux / C / Python / Swift API exists.**
* **Simultaneous Monitor + Sensor Use:** Over a full-featured USB-C cable connected to a Mac Thunderbolt/USB-C port, **DisplayPort Alt Mode** (standard external `1920 × 1080` monitor) and **USB 2.0 HID** (IMU + MCU telemetry) run on independent lanes simultaneously without interrupting video output.

---

## 3. Reverse-Engineered USB HID Protocol

**Primary Community Sources:**
* [`wheaney/XRLinuxDriver` PR #133](https://github.com/wheaney/XRLinuxDriver/pull/133) (merged 2026-08-16) & submodule `gitlab.com/wheaney/nrealAirLinuxDriver` (`hid_ids.c`, `device_mcu.c`, `imu_hid.c`), porting the XBX MCU unlock sequence originally discovered by `@taowen` (`taowen/ar-glass-lib`).
* [`ermay12/xrdesk`](https://github.com/ermay12/xrdesk) (`NOTES-xreal.md`, `XrealProtocol.java`, `XrealImuSource.java`) — independent verification on `xbx a01+` firmware `19.1.01.125_20260624`, including display-mode switching and button event measurements.

### 3.1 USB Identifiers & Interfaces

| Parameter | Value | Notes |
| --- | --- | --- |
| **Vendor ID (VID)** | `0x3318` | XREAL (Nreal / Gleaming Reality) |
| **Product ID — `xbx a01`** | `0x0440` | Standard model |
| **Product ID — `xbx a01+`** | `0x0442` | Plus model (global / Japan) |
| **MCU HID Interface** | Interface `0` | `EP 0x82 IN` / `EP 0x03 OUT` (64 B, 1 ms interrupt); bootstrap, heartbeat, display mode, buttons |
| **IMU HID Interface** | Interface `1` | `EP 0x84 IN` / `EP 0x05 OUT` (64 B, 1 ms interrupt); IMU start/stop command + raw sensor stream |
| **Extra HID Interface** | Interface `2` | `EP 0x86 IN` / `EP 0x07 OUT` (64 B, 1 ms interrupt); vendor HID (`UsagePage 0x41`), unused by IMU driver |
| **HID Report Descriptor** | 24 bytes (all 3) | `<05410900a101150025ff19012908954075088102190129089102c0>` — UsagePage `0x41`, Usage `0x00`, no numbered Report IDs, 64-byte Input & Output reports |
| **Max HID Report Size** | `64` bytes | Both interfaces (Air-family HID transport, *not* XREAL One TCP `169.254.2.1:52998`). Verified on macOS `arm64`: owned by `AppleUserUSBHostHIDDevice`, opens non-root via `IOHIDManager` / `IOHIDDeviceOpen` (both `None` and `SeizeDevice`) with zero privacy prompts while DP video (`1920 × 1080 @ 90 Hz`) remains active. |

### 3.2 Checksum & Packet Framing

Both interfaces use standard reflected **CRC-32** (polynomial `0xEDB88320`, init `0xFFFFFFFF`, final XOR `0xFFFFFFFF` — identical to Python `zlib.crc32` and `java.util.zip.CRC32`), calculated over `length` bytes starting at byte offset `[5]`.

#### MCU Frame (Interface `0`, total length = `22 + len(data)`, ≤ 64 bytes)

| Offset | Size | Type | Field | Description |
| --- | --- | --- | --- | --- |
| `0` | 1 | u8 | `head` | Always `0xFD` |
| `1..4` | 4 | u32 LE | `crc32` | CRC-32 of `frame[5 : 5 + length]` |
| `5..6` | 2 | u16 LE | `length` | `17 + len(data)` |
| `7..14` | 8 | u64 LE | `timestamp` | `0` for host commands |
| `15..16` | 2 | u16 LE | `msgid` | MCU command / event ID |
| `17..21` | 5 | bytes | `reserved` | `0x00` × 5 |
| `22..` | N | bytes | `data` | Payload bytes |

#### IMU Command Frame (Interface `1`, total length = `8 + len(data)`, ≤ 64 bytes)

| Offset | Size | Type | Field | Description |
| --- | --- | --- | --- | --- |
| `0` | 1 | u8 | `head` | Always `0xAA` |
| `1..4` | 4 | u32 LE | `crc32` | CRC-32 of `frame[5 : 5 + length]` |
| `5..6` | 2 | u16 LE | `length` | `3 + len(data)` |
| `7` | 1 | u8 | `msgid` | `0x19` (`START_IMU_DATA`) |
| `8..` | N | bytes | `data` | `{0x01}` start stream, `{0x00}` stop stream |

---

### 3.3 Mandatory Initialization & Heartbeat Sequence

> **Critical:** On `xbx a01 / a01+`, opening Interface `1` and sending `0x19 {0x01}` alone gets an ACK but **zero IMU packets**. The MCU on Interface `0` **must** be bootstrapped first, and the standard Air `R_ACTIVATION_TIME` (`0x29`) command **must be skipped** (XBX returns an error status for it).

1. **Open MCU (Interface `0`)** and drain up to 4 stale input packets (0 ms timeout).
2. **Send bootstrap commands in exact order**, waiting after each for any packet with `buf[0] == 0xFD` (up to 8 reads × 250 ms timeout; bootstrap ACKs do not follow the standard status-byte convention):
   1. `0x26` (empty) — firmware version query (e.g., `"19.1.01.125_20260624"`)
   2. `0x57` (empty)
   3. `0x12` (`01 00 00 00`)
   4. `0x02` (`01 00 00 00`)
   5. `0x34` (empty)
   6. `0x35` (empty)
3. **Send the SDK-Version Handshake (the IMU gate):**
   * `msgid = 0x31`, `data = b"3.1.1"` (5 ASCII bytes) → wait for `0xFD` reply.
4. **Send 2 initial heartbeats**, waiting for a `0xFD` reply after each:
   * `msgid = 0x1A`, `data =` 8-byte u64 LE monotonic timestamp in nanoseconds.
5. **Start background heartbeat thread on Interface `0`:**
   * Every **100 ms**, send `msgid = 0x1A` with the current monotonic timestamp (u64 LE ns) and drain pending MCU input packets so the USB buffer never fills up.
6. **Open IMU (Interface `1`)** and send `msgid = 0x19`, `data = {0x01}`.
   * Reply packet has `buf[0] == 0xAA` and `buf[7] == 0x19`.
   * Send `msgid = 0x19`, `data = {0x00}` on shutdown before stopping the MCU heartbeat thread.

---

### 3.4 IMU Sample Packet Format (Interface `1`, 64 bytes)

* Stream begins with an init marker packet (`buf[0..1] == 0xAA, 0x53`, timestamp at `[4..11]`).
* Subsequent sample packets arrive at **~860–1000 Hz** with signature `buf[0..1] == 0x01, 0x02` (skip any other signatures):

| Offset | Size | Type | Field | Scaling / Units |
| --- | --- | --- | --- | --- |
| `0..1` | 2 | bytes | `signature` | `0x01 0x02` |
| `2..3` | 2 | i16 LE | `temperature` | Raw sensor temp |
| `4..11` | 8 | u64 LE | `timestamp_ns` | Monotonic device timestamp (ns) |
| `12..13` | 2 | i16 LE | `gyro_mul` | Gyro scale numerator |
| `14..17` | 4 | i32 LE | `gyro_div` | Gyro scale denominator (reject if `0`) |
| `18..26` | 3×3 | i24 LE signed | `gyro_x, y, z` | `raw * gyro_mul / gyro_div` (**deg/s**) |
| `27..28` | 2 | i16 LE | `acc_mul` | Accel scale numerator |
| `29..32` | 4 | i32 LE | `acc_div` | Accel scale denominator |
| `33..41` | 3×3 | i24 LE signed | `acc_x, y, z` | `raw * acc_mul / acc_div` |
| `42..43` | 2 | i16 **BE** | `mag_mul` | Mag scale numerator (big-endian) |
| `44..47` | 4 | i32 **BE** | `mag_div` | Mag scale denominator (big-endian) |
| `48..53` | 6 | bytes | `mag_x, y, z` | Raw mag (note: availability/usefulness on `a01+` unverified) |
| `54..57` | 4 | u32 | `checksum` | Not validated by reference drivers |
| `58..63` | 6 | bytes | `padding` | Unused |

#### Axis Mapping (Verified on `xbx a01+` Hardware — Story 5.4)
* Empirically verified on `xbx a01+` (`0x3318:0x0442`, firmware `19.1.01.115_20260611`) — matches XREAL Air right-handed RUB viewer convention:
  * `viewer_right = -raw_x` (`Look Up` = `-raw_x`)
  * `viewer_up = +raw_z` (`Turn Left` = `+raw_z`, with small `+raw_y` projection from internal mount pitch)
  * `viewer_back = +raw_y` (`Roll Right` = `-raw_y` projection)
* **Internal Mount Pitch (~31°):** When held level, stationary gravity reads `acc ≈ (0.00, +0.514, +0.849) g` (`atan2(0.514, 0.849) ≈ 31.2°` pitch tilt of the IMU PCB inside the glasses). The world-frame relative rotation $q(t) \otimes q_0^{-1}$ cancels this mount tilt, **but is expressed in world axes**, so it must be re-expressed in the neutral head frame by conjugating with the recenter yaw $Y_0$: $q_{\text{head}}(t) = Y_0^{-1} \otimes q(t) \otimes q_0^{-1} \otimes Y_0$. Without the $Y_0$ conjugation, recentering while yawed away from the AHRS's initial heading rotates the pitch/roll axes (at ~90° pitch and roll swap; fixed and verified in [`story-4.2-ahrs-pitch-roll-swap-fix.txt`](../epics/epic-4-xplane12-integration/artifacts/story-4.2-ahrs-pitch-roll-swap-fix.txt)).
* **Magnetometer:** Confirmed **live and responsive** on `xbx a01+` (`mag_mul = 128`, `mag_div = 262144`, 16-bit offset-binary centered around `0x8000` / `32768`).

---

### 3.5 Additional MCU Commands & Events (Measured on `xbx a01+`)

* **Display Mode (`0x07` Get / `0x08` Set):**
  * Replies begin with a 1-byte status (`0x00` = OK) followed by a **4-byte u32 LE** mode value.
  * Mode values differ from XREAL Air: **`0x11` = 2D @ 90 Hz** (measured on our `a01+`, firmware `19.1.01.115_20260611`), **`0x12` = 2D @ 60 Hz**, **`0x13` = half-width SBS 3D**.
  * `0x08` requires a **4-byte u32 LE** payload (a 1-byte payload is rejected with status `0x01`).
  * Switching display mode causes a DisplayPort reconnect (~1–3 s) while the USB HID / IMU stream continues uninterrupted.
* **Button Events (`msgid = 0x6C05`, active after `0x31` handshake):**
  * `data[0]` = physical button (`1` = Menu / X, `2` = Volume+, `3` = Volume−)
  * `data[4]` = event (`16` = down, `17` = up, `1` = click after release, `3` = long press ~1 s after down)
  * `data[8]` = value
* **Periodic Status Messages:** `0x6C02` and `0x6C12` arrive roughly every 20 s; ignore them safely.

---

## 4. Known Quirks & macOS Considerations

1. **Button Hijack Side-Effect (`0x31`):** Once `0x31` (`"3.1.1"`) is sent, the glasses stop handling Menu / Volume / Brightness locally and forward all button presses to the host until the glasses are **physically unplugged**. Stopping the host app does not restore onboard button control. Set desired brightness/OSD mode before starting IMU streaming (or investigate brightness MCU commands separately).
2. **Stale Queued Button Press:** A button pressed while no host was reading Interface `0` may be buffered by the glasses and delivered within the first ~500 ms after connecting; ignore button events during initial connect grace period.
3. **Avoid Rapid MCU Open/Close Loops:** Repeatedly opening/closing Interface `0` in short succession can cause the MCU to stop ACKing `0x26` for ~20 s until USB self-re-enumerates. Keep a single long-lived MCU session.
4. **macOS `hidapi` / `IOHIDManager` Write Prefix:** On macOS `hidapi`, writing to a HID interface that does not use numbered Report IDs requires prepending a leading `0x00` report-ID byte (`65`-byte buffer: `[0x00] + 64-byte padded frame`).
5. **Yaw Drift (6-Axis IMU):** Pitch and roll stay anchored to gravity via the accelerometer, whereas yaw slowly drifts over time without magnetic/optical reference. Mitigations include online stationary gyro-bias estimation (e.g., `FusionOffset`), a manual recenter hotkey, or future **hybrid fusion with TrackIR 5** (TrackIR 5 anchors yaw + 3D position while `xbx` IMU provides ~1000 Hz ultra-low-latency rotation and seamless tracking past camera FOV limits).

---

## 5. Related Project Files

* [Epic 5: XREAL xbx (`a01`/`a01+`) macOS USB HID & 3DoF IMU POC](../epics/epic-5-xreal-xbx-macos-poc/README.md)
* [Decisions Log (`D-004`, `D-012`, `D-014`)](../decisions.md)
* [TrackIR 5 Side Status LED Feedback](./status_leds.md)
