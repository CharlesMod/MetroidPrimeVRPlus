# MetroidPrimeVRPlus

**A ground-up, zero-OpenXR VR engine, native Vulkan 1.4 multiview + PBR renderer, and multi-headset Linux VR stack for *Metroid Prime* (GameCube) — supporting Meta Quest 3 (wireless AV1), Valve Index (90/120/144 Hz), and HTC Vive (90 Hz OLED).**

> **Legal Notice:** This repository contains **zero copyrighted game assets, ROMs, keys, or proprietary binaries**. Playing *Metroid Prime* requires your own legally dumped GameCube disc image.

---

## Supported Headsets (Zero OpenXR)

| Headset | Transport / Backend | Refresh Rates | Key Hardware Features |
|---|---|---|---|
| **Meta Quest 3** | `QuestStreamHmdBackend` (`PVR1` paced UDP + DSCP EF) | 72 / 80 / 90 / 120 Hz | Zero-copy Vulkan AV1 10-bit, Foveated QP Map, Cyclic Intra-Refresh, On-Device 0-Lag ATW |
| **Valve Index** | `DirectDisplayHmdBackend` (Linux DRM/Vulkan) or `OpenVrHmdBackend` (dynamic `libopenvr_api.so`) | 80 / 90 / 120 / 144 Hz | 1440×1600/eye, **±5° canted display projection**, RGB chromatic-aberration distortion mesh, **Index Knuckles** 5-finger curl + grip force |
| **HTC Vive** | `DirectDisplayHmdBackend` (Linux DRM/Vulkan) or `OpenVrHmdBackend` (dynamic `libopenvr_api.so`) | 90 Hz | 1080×1200/eye, Fresnel RGB distortion mesh, **OLED black-smear floor clamp**, Vive Wand trackpad normalization |

---

## Why Build a New VR Engine?

Existing native *Metroid Prime* VR ports route GameCube GX graphics through WebGPU/Dawn (rendering two separate passes per eye), tie game logic tightly to OpenXR, only swap diffuse textures, and either run under mobile Quest GPU budgets or add extra PCVR compositor hops.

**MetroidPrimeVRPlus** pushes past the status quo across every layer:

* **Zero OpenXR in the Core Engine:** Custom 6DoF pose prediction, stereo frustum/culling math, arm-cannon stabilization, and binary UDP streaming protocol (`PVR1`). Only the thin Quest 3 Android receiver touches Meta's hardware display/sensor shim.
* **Single-Pass Vulkan 1.4 Multiview + Zero-Copy AV1 Hardware Encode:** Dynamic `libvulkan.so.1` loading (Bazzite / immutable Linux friendly—no system header layering needed) with `VK_KHR_multiview`, `VK_KHR_fragment_shading_rate`, `VK_KHR_video_encode_av1`, `VK_KHR_video_encode_intra_refresh`, and `VK_KHR_video_encode_quantization_map`.
* **Hardware Foveated Rendering + Hardware Foveated Encoding:** Concentrates shader and AV1 quantization budget in the Quest 3 pancake-lens sweet spot while using **Cyclic Intra-Refresh** to eliminate IDR keyframe bitrate spikes on Wi-Fi 5 APs.
* **Hybrid HD + PBR Material Engine:** Loads both **Dolphin HD texture packs** (`tex1_<W>x<H>_<hash>_<fmt>`) and **native Retro `TXTR` Asset ID PBR bundles** (`0xXXXXXXXX_albedo/_normal/_orm/_emissive` in `.ktx2`/`.dds`/`.png`) with an O(1) LRU cache and deterministic priority (**Native PBR > Dolphin HD > Original GC**).
* **0-Lag On-Device Async Timewarp (ATW):** Every encoded stereo video frame is tagged with the exact `pose_id` used to render it; the Quest 3 receiver warps the decoded AV1 10-bit `SurfaceTexture` against the latest IMU pose at scanout.
* **Built for *Metroid Prime* VR Comfort & Immersion:**
  * 6DoF smoothed arm cannon with optional **two-handed off-hand stabilization**
  * Horizon-locked, yaw-stabilized **Morph Ball** comfort camera
  * Clean `World` / `Visor` / `Menu` stereo draw pass routing and upright head-billboarding

---

## Architecture

```
PC Host (Linux / Bazzite + RTX 5080)                     Meta Quest 3 (Wi-Fi 5/6)
┌──────────────────────────────────────────┐             ┌──────────────────────────────┐
│ Metroid Prime Bridge (engine/prime_bridge│             │ Quest Receiver (quest_client)│
│  • Stereo Camera / Culling / Morph Ball  │             │  • UDP Reassembler (PVR1)    │
│  • 6DoF Arm Cannon + 2-Handed Stabilizer │             │  • AMediaCodec AV1 10-bit    │
│  • Hybrid TXTR / Dolphin PBR Hook        │             │  • On-Device 0-Lag ATW Warp  │
├──────────────────────────────────────────┤             │  • 1000 Hz Pose Uplink + PTP │
│ Native Vulkan 1.4 Renderer (renderer_vk) │             └──────────────▲───────────────┘
│  • VK_KHR_multiview + Reverse-Z Stereo   │                            │
│  • GLSL 4.60 TEV + PBR Shaders           │     DSCP EF (WMM VO/VI)    │
│  • Zero-Copy VK_KHR_video_encode_av1     │    Paced UDP Micro-Bursts  │
│  • Foveated QP Map + Cyclic Intra-Refresh├────────────────────────────┘
└──────────────────────────────────────────┘
```

See [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) for the full design specification and Wi-Fi 5 dedicated-AP tuning guide.

---

## Repository Layout

| Path | Description |
|---|---|
| `engine/vr_core/` | Pluggable `IHmdBackend` interface, Quest 3 / Index / Vive optical profiles, Prime ↔ VR math, 6DoF pose predictor, reverse-Z stereo projection, and arm-cannon smoother. |
| `engine/hmd_backends/` | `DirectDisplayHmdBackend` (Linux `VK_KHR_display` / `VK_EXT_direct_mode_display` / `VK_EXT_acquire_drm_display`), dynamic `OpenVrHmdBackend` (`libopenvr_api.so`), `QuestStreamHmdBackend`, and RGB lens distortion / canted-eye math. |
| `engine/renderer_vk/` | Dynamic Vulkan 1.4 loader (`dlopen`), RTX 5080 Graphics + Video Encode queue initialization, foveated QP map & cyclic intra-refresh planners, and `GL_EXT_multiview` PBR shaders. |
| `engine/stream_protocol/` | `PVR1` binary UDP wire protocol, MTU-safe frame fragmenter/reassembler, DSCP EF (`0xB8`) Linux UDP socket transport, and sub-ms micro-burst pacer. |
| `engine/hd_assets/` | Hybrid Dolphin HD pack + native `TXTR` PBR material scanner & registry. |
| `engine/prime_bridge/` | Zero-OpenXR *Metroid Prime* camera, arm cannon, Morph Ball comfort, visor routing, decoupled 60 Hz-sim / 90–144 Hz-VR `PrimeGameLoop`, and `TXTR` LRU hook layer. |
| `engine/launcher/` | Generic `IVrGamePlugin` interface & registry + **Ocarina of Time VR Plugin** (6DoF Master Sword velocity swing/damage, Hylian Shield parry, two-handed Fairy Bow, Ocarina-to-mouth gesture). |
| `quest_client/` | Android NDK `arm64-v8a` Quest 3 receiver scaffold, Snapdragon XR2 Gen 2 low-latency `AMediaCodec` AV1/HEVC decoder, ATW reprojector, and GLES3 warp shaders. |
| `tests/` & `tools/` | 7 unit/integration test suites, generic `vr_launcher` CLI, Bazzite NIC coalescing tuner (`tune_bazzite_nic.sh`), and 180 Mbps @ 90 Hz paced UDP latency benchmark. |

---

## Building & Running Tests (Linux / Bazzite & Windows)

### Linux / Bazzite (Zero-dependency `make`)
Requires only `g++` (C++20) and `make`—no Vulkan development headers or `rpm-ostree` layering required:

```bash
make test
make bench
```

### Windows (MSVC / Visual Studio) & Cross-Platform CMake
Uses Winsock2 (`ws2_32`) and dynamic `vulkan-1.dll` / `openvr_api.dll` loading—no Vulkan SDK or OpenVR headers required:

```powershell
cmake -B build
cmake --build build --config Release --parallel
ctest --test-dir build -C Release --output-on-failure
```

### Verified Reference Output (Bazzite Linux, Intel i7-12700KF, NVIDIA RTX 5080)

```text
[PASS] All PrimeVR Milestone 1 engine tests passed!
Selected GPU: NVIDIA GeForce RTX 5080 (Discrete GPU) [gfxQF=0, encQF=4]
Enabled Device Extensions (10): VK_KHR_multiview, VK_KHR_fragment_shading_rate,
  VK_KHR_video_queue, VK_KHR_video_encode_queue, VK_KHR_video_encode_av1,
  VK_KHR_video_encode_h265, VK_KHR_video_encode_intra_refresh,
  VK_KHR_video_encode_quantization_map, VK_KHR_external_memory_fd,
  VK_EXT_external_memory_dma_buf
[PASS] All PrimeVR renderer_vk tests passed!
[PASS] All PrimeBridge tests passed!
ALL QUEST CLIENT TESTS PASSED (0 failures)
[BENCH] PrimeVR Linux Paced UDP (180 Mbps @ 90 Hz AV1 sim, 2.0 ms pacing)
        Frames: 60/60 (0% loss)
        Transport Latency p50: 2.075 ms | p99: 2.194 ms
```

See [quest_client/README.md](quest_client/README.md) for Android NDK cross-compilation and `adb install` instructions for Meta Quest 3.

---

## Generic VR Launcher Usage

```bash
# Launch Metroid Prime VR (Quest 3 wireless, Valve Index, or HTC Vive)
./build/vr_launcher --game prime --hmd quest3 --hd-pack /path/to/hd_pack

# Launch Ocarina of Time VR (6DoF Master Sword swing, Shield Parry, Fairy Bow)
./build/vr_launcher --game oot --hmd index

# Optional (Linux/Bazzite): disable Ethernet interrupt coalescing for minimum Quest 3 jitter
sudo ./tools/tune_bazzite_nic.sh
```

## Roadmap

- [x] **Milestone 1:** Core VR math, 6DoF pose prediction, `PVR1` UDP protocol, DSCP EF paced transport, hybrid Dolphin + native PBR asset registry.
- [x] **Milestone 2:** Dynamic Vulkan 1.4 RTX 5080 multiview + AV1/Intra-Refresh/QP-Map infrastructure, Quest 3 ATW/MediaCodec receiver scaffold, zero-OpenXR *Metroid Prime* bridge.
- [ ] **Milestone 3:** Live Vulkan multiview PBR test scene → `VK_KHR_video_encode_av1` → live wireless Quest 3 APK streaming over dedicated Wi-Fi 5 AP.
- [ ] **Milestone 4:** Full *Metroid Prime* GameCube decomp game loop & GX draw-list integration.
