#pragma once

#include "stream_protocol/protocol.hpp"

#include <cstdint>
#include <optional>
#include <unordered_map>

#ifdef __ANDROID__
#include <android/native_window.h>
#include <media/NdkMediaCodec.h>
#include <media/NdkMediaFormat.h>
#else
struct ANativeWindow;
struct AMediaCodec;
#endif

namespace primevr::quest {

// Matches VideoFragmentHeader::codec (0 = H.264, 1 = HEVC, 2 = AV1).
enum class VideoCodec : uint8_t {
    H264 = 0,
    HEVC = 1,
    AV1 = 2,
};

struct DecoderConfig {
    VideoCodec preferred_codec = VideoCodec::AV1;
    bool allow_hevc_fallback = true;
    uint32_t width = 4128;        // Side-by-side stereo width (e.g. 2064 x 2 on Quest 3)
    uint32_t height = 2208;       // Per-eye height
    uint32_t refresh_rate_hz = 90;
    bool ten_bit = true;          // 10-bit AV1 / HEVC Main10 profile
    bool low_latency = true;      // Standard Android low-latency = 1
    bool qti_low_latency = true;  // Quest 3 Snapdragon XR2 Gen 2 vendor low-latency flag
};

struct DecodedFrameInfo {
    uint64_t frame_id = 0;
    uint64_t pose_id = 0;
    uint64_t render_timestamp_ns = 0;
    uint64_t submit_time_ns = 0;
    uint64_t complete_time_ns = 0;
    VideoCodec codec = VideoCodec::AV1;
    bool is_idr = false;
    bool rendered_to_surface = false;
};

struct DecoderStats {
    uint64_t frames_submitted = 0;
    uint64_t frames_decoded = 0;
    uint64_t frames_dropped = 0;
    uint64_t bytes_decoded = 0;
    double last_decode_ms = 0.0;
};

// Hardware AV1 10-bit MediaCodec wrapper for Meta Quest 3 (Snapdragon XR2 Gen 2)
// with automatic HEVC fallback and zero-copy ANativeWindow output.
// On non-Android Linux hosts, compiles in a clean deterministic stub mode so the
// entire Quest receiver pipeline can be unit-tested on desktop.
class Av1Decoder {
public:
    Av1Decoder() = default;
    ~Av1Decoder();

    Av1Decoder(const Av1Decoder&) = delete;
    Av1Decoder& operator=(const Av1Decoder&) = delete;

    // Initializes the MediaCodec instance targeting output_surface (zero-copy).
    // Attempts preferred_codec (AV1 -> "video/av01") and falls back to HEVC ("video/hevc")
    // when allow_hevc_fallback is enabled.
    bool Initialize(const DecoderConfig& config, ANativeWindow* output_surface = nullptr);

    void Shutdown() noexcept;
    void Flush() noexcept;

    bool IsInitialized() const noexcept { return initialized_; }
    VideoCodec ActiveCodec() const noexcept { return active_codec_; }
    const char* ActiveMimeType() const noexcept { return CodecMimeType(active_codec_); }
    const DecoderConfig& Config() const noexcept { return config_; }
    const DecoderStats& Stats() const noexcept { return stats_; }

    // Submits a reassembled encoded video frame to the hardware decoder and
    // releases any ready output buffer directly to the ANativeWindow surface.
    std::optional<DecodedFrameInfo> SubmitFrame(const primevr::stream::ReassembledFrame& frame,
                                                uint64_t now_ns = 0);

    static const char* CodecMimeType(VideoCodec codec) noexcept;

#ifndef __ANDROID__
    // Host-test hook to simulate a device without hardware AV1 decoding.
    void SetHostStubAv1Supported(bool supported) noexcept { stub_av1_supported_ = supported; }
#endif

private:
    struct PendingFrameMeta {
        uint64_t frame_id = 0;
        uint64_t pose_id = 0;
        uint64_t render_timestamp_ns = 0;
        uint64_t submit_time_ns = 0;
        VideoCodec codec = VideoCodec::AV1;
        bool is_idr = false;
    };

    bool ConfigureCodec(VideoCodec codec, ANativeWindow* output_surface);

    DecoderConfig config_{};
    DecoderStats stats_{};
    VideoCodec active_codec_ = VideoCodec::AV1;
    bool initialized_ = false;
    ANativeWindow* output_surface_ = nullptr;
    AMediaCodec* codec_ = nullptr;

    int64_t next_pts_us_ = 1;
    std::unordered_map<int64_t, PendingFrameMeta> pending_meta_;

#ifndef __ANDROID__
    bool stub_av1_supported_ = true;
#endif
};

} // namespace primevr::quest
