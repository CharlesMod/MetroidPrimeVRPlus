# PrimeVR Engine — Custom VR, HD/PBR, and Wireless Streaming Architecture

## 1. Lessons Learned from Reference Inspection (`MetroidPrimePortVR`)

After inspecting `reference/MetroidPrimePortVR` (`platform/vr/vr_view.cpp`, `platform/vr/openxr_vulkan_direct.h`, `platform/vr/openxr_integration.h`, and `platform/port_textures.cpp`), four major architectural bottlenecks stand out:

1. **WebGPU / Patched Dawn Overhead (`Aurora`)**:
   - The reference port translates GameCube GX calls through Aurora/Dawn (WebGPU), requiring custom-patched Dawn builds just to touch Vulkan swapchains, and still replays draw calls **twice (one full pass per eye)** instead of true single-pass GPU multiview.
2. **OpenXR Leaked into Core Game/VR Logic**:
   - `OpenXRFrameRequest`, `XrTime`, and OpenXR session pacing are threaded directly through `vr_view.cpp` and the game loop.
3. **Diffuse-Only Texture Replacements**:
   - `port_textures.cpp` only registers flat diffuse texture swaps via Aurora's replacement group—no normal/roughness/metallic/emissive PBR channels, no Dolphin hash compatibility layer, and no async VRAM streaming budget.
4. **No Native PC→Quest Low-Latency Wireless Pipeline**:
   - Running standalone on Quest restricts resolution, textures, and shaders to mobile budgets, while external PCVR streamers add extra OpenXR + compositor hops.

---

## 2. Our Superior Engine Architecture (Zero OpenXR in the Core)

```
┌────────────────────────────────────────────────────────────────────────────┐
│                         PC Host (Linux / Windows)                          │
│                                                                            │
│  ┌──────────────────────┐      ┌────────────────────────────────────────┐  │
│  │ Metroid Prime Game   │◄────►│           PrimeVR Core Engine          │  │
│  │ Logic (PrimeDecomp)  │      │ • 6DoF Pose Predictor (velocity/IMU)   │  │
│  │ • CCameraManager     │      │ • Stereo Frustum & Culling Override    │  │
│  │ • CPlayer / Cannon   │      │ • 3D Visor HUD & Morph Ball Comfort    │  │
│  │ • Visor / Scan / HUD │      │ • Room-Scale Collision & 6DoF Aiming   │  │
│  └──────────┬───────────┘      └───────────────────┬────────────────────┘  │
│             │ GX Calls + TXTR IDs                  │ Eye Matrices + Poses  │
│             ▼                                      ▼                       │
│  ┌──────────────────────────────────────────────────────────────────────┐  │
│  │          Native Vulkan Multiview GX + PBR Renderer (renderer_vk)     │  │
│  │ • Single-pass stereo (VK_KHR_multiview) — 1 draw submission, 2 eyes  │  │
│  │ • Hybrid HD Asset Loader (hd_assets): Dolphin hash + TXTR Asset IDs  │  │
│  │ • PBR Material Channels: Albedo, Normal, ORM, Emissive + TEV blend   │  │
│  │ • Foveated Rendering (VRS) & Zero-Copy DMA-BUF Export                │  │
│  └──────────────────────────────┬───────────────────────────────────────┘  │
│                                 │ Side-by-Side Stereo Frame + Pose Tag     │
│                                 ▼                                          │
│  ┌──────────────────────────────────────────────────────────────────────┐  │
│  │         Custom Wireless Stream Server (stream_protocol)              │  │
│  │ • Zero-copy HW Encode (NVENC / VA-API / Vulkan Video: HEVC / AV1)    │  │
│  │ • Custom UDP Packetizer with FEC/IDR Recovery & PTP Clock Sync       │  │
│  └──────────────────────────────┬───────────────────────────────────────┘  │
└─────────────────────────────────┼──────────────────────────────────────────┘
                         5GHz/6GHz Wi-Fi (UDP)
┌─────────────────────────────────┼──────────────────────────────────────────┐
│                 Lightweight Quest Receiver Client                          │
│ • Hardware MediaCodec Decoder (HEVC/AV1, zero-copy SurfaceTexture)         │
│ • On-Device Async Timewarp (ATW) using rendered pose_id vs latest IMU pose │
│ • 1000 Hz Pose/Controller Telemetry Uplink + Haptics Playback              │
│ • Isolated platform display shim (only layer touching Quest OS APIs)       │
└────────────────────────────────────────────────────────────────────────────┘
```

> **Note on the Quest OS boundary:** Our PC VR engine, renderer, pose predictor, and wireless streaming protocol contain **zero OpenXR**. Only the thin Quest receiver APK uses Meta's mandatory Android VR surface shim to read hardware sensors and present the decoded stereo texture with on-device Async Timewarp.

---

## 3. Module Breakdown

| Module | Directory | Responsibility |
|---|---|---|
| **VR Core** | `engine/vr_core/` | Prime↔VR coordinate math, 6DoF velocity pose prediction, asymmetric stereo projection, widened frustum culling, arm-cannon smoothing & stabilization. |
| **Stream Protocol** | `engine/stream_protocol/` | Binary UDP wire format for HMD/controller telemetry, PTP clock sync, fragmented stereo video frames tagged with `pose_id`, and haptics. |
| **HD & PBR Assets** | `engine/hd_assets/` | Parses both Dolphin HD pack filenames (`tex1_<W>x<H>_<hash>_<fmt>`) and native Retro `TXTR` Asset IDs with PBR companion maps (`_normal`, `_orm`, `_emissive`). |
| **Vulkan Renderer** | `engine/renderer_vk/` | Direct Vulkan GX translator with `VK_KHR_multiview`, TEV+PBR uber-shader pipeline, and DMA-BUF hardware encoder export. |
| **Quest Client** | `quest_client/` | Ultra-thin Android NDK receiver (UDP + MediaCodec + ATW reprojection shader + sensor uplink). |

---

## 4. Phased Build Milestones

1. **Milestone 1 (Current — Core Engine & Protocol Foundation):**
   - Implement & unit-test `vr_core` (pose predictor, Prime coordinate transforms, asymmetric stereo frustum/culling), `stream_protocol` (UDP telemetry + video fragmenter/reassembler + loopback simulator), and `hd_assets` (Dolphin + native PBR material registry).
2. **Milestone 2 (Vulkan Multiview + PBR Sandbox):**
   - Stand up the native Vulkan `VK_KHR_multiview` stereo renderer with PBR material loading and DMA-BUF / Vulkan Video / VA-API hardware encoding.
3. **Milestone 3 (Quest Receiver Client):**
   - Build the lightweight Android NDK Quest APK that streams 6DoF poses to the PC server, decodes the HEVC/AV1 stereo stream, and applies on-device Async Timewarp.
4. **Milestone 4 (Metroid Prime Integration):**
   - Wire `PrimeDecomp` game logic (`CCameraManager`, `CPlayer`, `CGameArea`, `GX` hooks, `TXTR` loader) into `PrimeVR` so the full GameCube game runs natively with HD/PBR textures and wireless VR!

---

## 5. Sprinter Host Profile (Verified Hardware on Bazzite Linux)

* **OS:** Bazzite Linux (Fedora Atomic, Kernel 7.3.5) — zero `rpm-ostree` layering required; `libvulkan.so.1.4.350` is loaded dynamically.
* **CPU:** Intel Core i7-12700KF (20 threads)
* **GPU:** **NVIDIA GeForce RTX 5080 (Blackwell GB203)** — Vulkan 1.4.350
* **NICs:** Realtek RTL8125 **2.5GbE Ethernet** + Intel Wi-Fi 6 AX200

### Verified RTX 5080 Extensions That Surpass Existing VR Streamers
Every one of these extensions is live on Sprinter's RTX 5080 and directly targets Quest 3's Snapdragon XR2 Gen 2 decoder + Wi-Fi 5 bandwidth ceiling:

1. **Zero-Copy Pure Vulkan Render → AV1/HEVC Encode** (`VK_KHR_video_encode_queue`, `VK_KHR_video_encode_av1`, `VK_KHR_video_encode_h265`):
   - Same `VkDevice` and GPU memory for rendering and encoding—no CUDA/NVENC interop hop, no CPU readback.
2. **Hardware Foveated Rendering + Hardware Foveated Encoding** (`VK_KHR_fragment_shading_rate` + `VK_KHR_video_encode_quantization_map`):
   - Matches Quest 3's pancake-lens optical sweet spot: full resolution and low QP in the center of each eye, higher compression in the periphery—delivering ~400+ Mbps perceived sharpness inside a **150–200 Mbps Wi-Fi 5** budget.
3. **Cyclic Intra-Refresh** (`VK_KHR_video_encode_intra_refresh`):
   - Eliminates huge IDR keyframe bitrate spikes that cause micro-stutters on Wi-Fi 5 routers; every frame has uniform byte size for razor-flat jitter.
4. **DSCP EF (`0xB8`) + 2 ms UDP Micro-Burst Pacing** (`engine/stream_protocol/udp_transport.cpp`):
   - Places VR packets into the Wi-Fi 5 WMM high-priority queue (`AC_VO`/`AC_VI`) and smooths packet transmission over 2 ms so the AP TX queue never overflows.

### Dedicated Wi-Fi 5 Router Setup (Google Home Wi-Fi vs. Amazon Wlink)
* **Connect Sprinter via Ethernet (RTL8125 2.5GbE)** directly to the dedicated AP's LAN/WAN port (bridge/AP mode, DHCP disabled if upstream router handles it, or isolated subnet dedicated solely to Quest 3).
* **Dedicated 5 GHz SSID (80 MHz channel width, clean non-DFS channel like 36/40/44/48 or 149/153/157/161)** with **only the Quest 3** connected—no phones, TVs, or IoT devices sharing airtime.
* **Google Home Wi-Fi vs. Amazon Wlink:** Whichever lets you lock a **dedicated 5 GHz-only SSID** and **AP/Bridge mode** (note: Google Wi-Fi forces combined 2.4/5 GHz band-steering and limits manual channel/bridge controls, whereas a standard standalone AP/router that lets you isolate 5 GHz @ 80 MHz in AP mode typically gives lower jitter).
* **Target Codec & Bitrate for Quest 3 over Wi-Fi 5:** **AV1 10-bit @ 150–200 Mbps** (with Cyclic Intra-Refresh + Quantization Map foveation) at **90 Hz or 120 Hz**, targeting **< 12–16 ms total motion-to-photon** (excluding on-headset 0-lag ATW).
