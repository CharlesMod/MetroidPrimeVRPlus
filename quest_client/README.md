# PrimeVR Quest 3 Receiver Client

Ultra-thin Android NDK (C++20, `arm64-v8a`) receiver client for Meta Quest 3 speaking the native PrimeVR binary UDP protocol (`PVR1`).

## Architecture Highlights

- **Zero-Copy Hardware Decode (`src/av1_decoder.hpp/.cpp`)**: Uses Android NDK `AMediaCodec` targeting Quest 3's Snapdragon XR2 Gen 2 **AV1 10-bit** hardware decoder (`video/av01`) with automatic `video/hevc` fallback, Qualcomm low-latency vendor flags (`low-latency = 1`, `vendor.qti-ext-dec-low-latency.enable = 1`), and direct `ANativeWindow` / `SurfaceTexture` output.
- **0-Lag On-Device Async Timewarp (`src/atw_reprojector.hpp/.cpp` + `shaders/atw_warp.*`)**: Ring buffer of recent HMD poses keyed by `pose_id` matching `VideoFragmentHeader::pose_id`. Computes `delta_q = latest_head_pose * inverse(rendered_pose)` and builds the 4x4 homogeneous reprojection matrix for the GLES3 side-by-side `samplerExternalOES` warp shader.
- **High-Frequency Telemetry & PTP Clock Sync (`src/quest_session.hpp/.cpp`)**: Sends `PoseTelemetryPacket` frames, runs 4-timestamp PTP `ClockPing`/`ClockPong` synchronization, and feeds incoming `VideoFragment` packets through `primevr::stream::FrameReassembler` -> `Av1Decoder` -> `AtwReprojector`.

---

## Building & Installing on Meta Quest 3

### Prerequisites
- Android NDK r26+ (`ANDROID_NDK_HOME` set)
- Android SDK Build-Tools (`aapt2`, `apksigner`, `adb`) & Platform API 34 (`android.jar`)
- Meta Quest 3 with Developer Mode enabled and USB debugging authorized (`adb devices`)

### 1. Cross-Compile Native `arm64-v8a` Shared Library
```bash
cmake -S quest_client -B quest_client/build-android \
  -DCMAKE_TOOLCHAIN_FILE="${ANDROID_NDK_HOME}/build/cmake/android.toolchain.cmake" \
  -DANDROID_ABI=arm64-v8a \
  -DANDROID_PLATFORM=android-32 \
  -DCMAKE_BUILD_TYPE=Release

cmake --build quest_client/build-android -j
```
This produces `quest_client/build-android/libprimevr_quest.so`.

### 2. Package, Sign, and `adb install` the APK
Using Gradle (wrapping `CMakeLists.txt` + `AndroidManifest.xml`) or manual `aapt2` + `apksigner`:
```bash
# Stage native library and shaders into APK layout:
mkdir -p quest_client/build-apk/lib/arm64-v8a quest_client/build-apk/assets/shaders
cp quest_client/build-android/libprimevr_quest.so quest_client/build-apk/lib/arm64-v8a/
cp quest_client/shaders/atw_warp.* quest_client/build-apk/assets/shaders/

# Package with aapt2 & sign (debug keystore shown):
aapt2 link -o quest_client/build-apk/primevr_quest-unsigned.apk \
  -I "${ANDROID_SDK_ROOT}/platforms/android-34/android.jar" \
  --manifest quest_client/AndroidManifest.xml \
  -A quest_client/build-apk/assets
(cd quest_client/build-apk && zip -u primevr_quest-unsigned.apk lib/arm64-v8a/libprimevr_quest.so)
zipalign -f 4 quest_client/build-apk/primevr_quest-unsigned.apk quest_client/build-apk/primevr_quest-aligned.apk
apksigner sign --ks ~/.android/debug.keystore --ks-pass pass:android \
  --out quest_client/build-apk/primevr_quest.apk \
  quest_client/build-apk/primevr_quest-aligned.apk

# Install onto Quest 3:
adb install -r quest_client/build-apk/primevr_quest.apk
```

---

## Dedicated Wi-Fi 5 AP Connection Flags & Launch

For minimum jitter over a dedicated 5 GHz Wi-Fi 5 AP (80 MHz channel width, non-DFS channel `36`/`40`/`44`/`48` or `149`/`153`/`157`/`161`, PC connected via 2.5GbE Ethernet):

1. Ensure only the Quest 3 is connected to the dedicated 5 GHz SSID.
2. Acquire Android's low-latency Wi-Fi lock (`WIFI_MODE_FULL_LOW_LATENCY`, enabled by `CHANGE_WIFI_STATE` + `WAKE_LOCK` in `AndroidManifest.xml`) and DSCP EF (`0xB8`, WMM `AC_VO`/`AC_VI`) in `primevr::stream::UdpSocket`.
3. Launch the Quest 3 client pointing at the PC host IP and UDP port:

```bash
adb shell am start -n com.primevr.questclient/android.app.NativeActivity \
  --es primevr_host "192.168.50.2" \
  --ei primevr_port 9944 \
  --es primevr_codec "av1" \
  --ei primevr_refresh_hz 90 \
  --ez primevr_dscp_ef true \
  --ez primevr_low_latency_wifi true
```

| Flag / Extra | Default | Description |
|---|---|---|
| `primevr_host` | `192.168.50.2` | PC Host IPv4 address on the dedicated AP subnet |
| `primevr_port` | `9944` | `PVR1` UDP stream port (telemetry uplink + video downlink) |
| `primevr_codec` | `av1` | Preferred codec (`av1` 10-bit on Quest 3, `hevc` fallback) |
| `primevr_refresh_hz` | `90` | Target display & decoder operating rate (`90` or `120`) |
| `primevr_dscp_ef` | `true` | Marks UDP packets with DSCP EF (`0xB8`) for WMM priority |
| `primevr_low_latency_wifi` | `true` | Requests Android `WIFI_MODE_FULL_LOW_LATENCY` lock |

---

## Running Host-Side Unit Tests (Linux)

All core modules (`atw_reprojector`, `av1_decoder` host stub, and `quest_session`) compile natively on Linux with C++20:

```bash
g++ -std=c++20 -O2 -Wall -Wextra -Wpedantic \
  -Iengine -Iquest_client/src \
  quest_client/tests/quest_client_test.cpp \
  quest_client/src/atw_reprojector.cpp \
  quest_client/src/av1_decoder.cpp \
  quest_client/src/quest_session.cpp \
  engine/stream_protocol/packetizer.cpp \
  engine/stream_protocol/udp_transport.cpp \
  -o /tmp/quest_client_test && /tmp/quest_client_test
```
