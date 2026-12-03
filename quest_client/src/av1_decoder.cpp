#include "av1_decoder.hpp"

#include "stream_protocol/udp_transport.hpp"

#include <cstring>

#ifdef __ANDROID__
#include <android/log.h>
#define PVR_LOGI(...) __android_log_print(ANDROID_LOG_INFO, "PrimeVR_AV1", __VA_ARGS__)
#define PVR_LOGW(...) __android_log_print(ANDROID_LOG_WARN, "PrimeVR_AV1", __VA_ARGS__)
#define PVR_LOGE(...) __android_log_print(ANDROID_LOG_ERROR, "PrimeVR_AV1", __VA_ARGS__)
#endif

namespace primevr::quest {

const char* Av1Decoder::CodecMimeType(VideoCodec codec) noexcept {
    switch (codec) {
        case VideoCodec::H264:
            return "video/avc";
        case VideoCodec::HEVC:
            return "video/hevc";
        case VideoCodec::AV1:
            return "video/av01";
    }
    return "video/av01";
}

Av1Decoder::~Av1Decoder() { Shutdown(); }

bool Av1Decoder::Initialize(const DecoderConfig& config, ANativeWindow* output_surface) {
    Shutdown();
    config_ = config;
    output_surface_ = output_surface;
    stats_ = DecoderStats{};
    pending_meta_.clear();
    next_pts_us_ = 1;

    if (ConfigureCodec(config_.preferred_codec, output_surface_)) {
        active_codec_ = config_.preferred_codec;
        initialized_ = true;
        return true;
    }

    if (config_.allow_hevc_fallback && config_.preferred_codec != VideoCodec::HEVC) {
        if (ConfigureCodec(VideoCodec::HEVC, output_surface_)) {
            active_codec_ = VideoCodec::HEVC;
            initialized_ = true;
            return true;
        }
    }

    return false;
}

bool Av1Decoder::ConfigureCodec(VideoCodec codec, ANativeWindow* output_surface) {
#ifdef __ANDROID__
    const char* mime = CodecMimeType(codec);
    AMediaCodec* dec = AMediaCodec_createDecoderByType(mime);
    if (!dec) {
        PVR_LOGW("Failed to create AMediaCodec for %s", mime);
        return false;
    }

    AMediaFormat* fmt = AMediaFormat_new();
    AMediaFormat_setString(fmt, AMEDIAFORMAT_KEY_MIME, mime);
    AMediaFormat_setInt32(fmt, AMEDIAFORMAT_KEY_WIDTH, static_cast<int32_t>(config_.width));
    AMediaFormat_setInt32(fmt, AMEDIAFORMAT_KEY_HEIGHT, static_cast<int32_t>(config_.height));
    AMediaFormat_setInt32(fmt, "operating-rate", static_cast<int32_t>(config_.refresh_rate_hz));
    AMediaFormat_setInt32(fmt, "priority", 0); // Real-time priority

    if (config_.low_latency) {
        AMediaFormat_setInt32(fmt, "low-latency", 1);
    }
    if (config_.qti_low_latency) {
        // Qualcomm Snapdragon XR2 Gen 2 (Meta Quest 3) zero-reordering low-latency keys.
        AMediaFormat_setInt32(fmt, "vendor.qti-ext-dec-low-latency.enable", 1);
        AMediaFormat_setInt32(fmt, "vendor.qti-ext-dec-picture-order.enable", 1);
    }
    if (config_.ten_bit) {
        // Request 10-bit surface output (COLOR_FormatSurface = 0x7F000789) for zero-copy HDR/10-bit.
        AMediaFormat_setInt32(fmt, AMEDIAFORMAT_KEY_COLOR_FORMAT, 0x7F000789);
    }

    media_status_t status = AMediaCodec_configure(dec, fmt, output_surface, nullptr, 0);
    AMediaFormat_delete(fmt);

    if (status != AMEDIA_OK) {
        PVR_LOGE("AMediaCodec_configure failed for %s (status=%d)", mime, static_cast<int>(status));
        AMediaCodec_delete(dec);
        return false;
    }

    status = AMediaCodec_start(dec);
    if (status != AMEDIA_OK) {
        PVR_LOGE("AMediaCodec_start failed for %s (status=%d)", mime, static_cast<int>(status));
        AMediaCodec_delete(dec);
        return false;
    }

    codec_ = dec;
    PVR_LOGI("Started Quest HW decoder %s (%ux%u @ %uHz, low_latency=%d, qti=%d)",
             mime,
             config_.width,
             config_.height,
             config_.refresh_rate_hz,
             config_.low_latency ? 1 : 0,
             config_.qti_low_latency ? 1 : 0);
    return true;
#else
    (void)output_surface;
    if (codec == VideoCodec::AV1 && !stub_av1_supported_) {
        return false;
    }
    codec_ = nullptr;
    return true;
#endif
}

void Av1Decoder::Shutdown() noexcept {
#ifdef __ANDROID__
    if (codec_) {
        AMediaCodec_stop(codec_);
        AMediaCodec_delete(codec_);
        codec_ = nullptr;
    }
#endif
    pending_meta_.clear();
    initialized_ = false;
    output_surface_ = nullptr;
}

void Av1Decoder::Flush() noexcept {
#ifdef __ANDROID__
    if (codec_ && initialized_) {
        AMediaCodec_flush(codec_);
    }
#endif
    pending_meta_.clear();
}

std::optional<DecodedFrameInfo> Av1Decoder::SubmitFrame(
    const primevr::stream::ReassembledFrame& frame,
    uint64_t now_ns) {
    if (!initialized_ || frame.payload.empty()) {
        stats_.frames_dropped++;
        return std::nullopt;
    }

    const uint64_t submit_ns = (now_ns != 0) ? now_ns : primevr::stream::NowNanos();
    const int64_t pts_us = next_pts_us_++;

    PendingFrameMeta meta{};
    meta.frame_id = frame.frame_id;
    meta.pose_id = frame.pose_id;
    meta.render_timestamp_ns = frame.render_timestamp_ns;
    meta.submit_time_ns = submit_ns;
    meta.codec = static_cast<VideoCodec>(frame.codec);
    meta.is_idr = frame.is_idr;

#ifdef __ANDROID__
    // Dequeue an input buffer with a tight 2 ms timeout to preserve 90/120 Hz pacing.
    const ssize_t input_idx = AMediaCodec_dequeueInputBuffer(codec_, 2000);
    if (input_idx < 0) {
        stats_.frames_dropped++;
        return std::nullopt;
    }

    size_t buf_capacity = 0;
    uint8_t* input_buf =
        AMediaCodec_getInputBuffer(codec_, static_cast<size_t>(input_idx), &buf_capacity);
    if (!input_buf || frame.payload.size() > buf_capacity) {
        AMediaCodec_queueInputBuffer(codec_, static_cast<size_t>(input_idx), 0, 0, pts_us, 0);
        stats_.frames_dropped++;
        return std::nullopt;
    }

    std::memcpy(input_buf, frame.payload.data(), frame.payload.size());
    const uint32_t flags = frame.is_idr ? AMEDIACODEC_BUFFER_FLAG_KEY_FRAME : 0;
    const media_status_t q_status = AMediaCodec_queueInputBuffer(
        codec_, static_cast<size_t>(input_idx), 0, frame.payload.size(), pts_us, flags);
    if (q_status != AMEDIA_OK) {
        stats_.frames_dropped++;
        return std::nullopt;
    }

    pending_meta_[pts_us] = meta;
    stats_.frames_submitted++;
    stats_.bytes_decoded += frame.payload.size();

    // Drain any immediately available decoded frame directly to the zero-copy ANativeWindow.
    AMediaCodecBufferInfo out_info{};
    const ssize_t out_idx = AMediaCodec_dequeueOutputBuffer(codec_, &out_info, 2000);
    if (out_idx >= 0) {
        const bool render = (output_surface_ != nullptr) && (out_info.size > 0);
        AMediaCodec_releaseOutputBuffer(codec_, static_cast<size_t>(out_idx), render);

        const uint64_t complete_ns = primevr::stream::NowNanos();
        DecodedFrameInfo decoded{};
        auto it = pending_meta_.find(out_info.presentationTimeUs);
        if (it != pending_meta_.end()) {
            decoded.frame_id = it->second.frame_id;
            decoded.pose_id = it->second.pose_id;
            decoded.render_timestamp_ns = it->second.render_timestamp_ns;
            decoded.submit_time_ns = it->second.submit_time_ns;
            decoded.codec = it->second.codec;
            decoded.is_idr = it->second.is_idr;
            pending_meta_.erase(it);
        } else {
            decoded.frame_id = frame.frame_id;
            decoded.pose_id = frame.pose_id;
            decoded.render_timestamp_ns = frame.render_timestamp_ns;
            decoded.submit_time_ns = submit_ns;
            decoded.codec = active_codec_;
            decoded.is_idr = frame.is_idr;
        }
        decoded.complete_time_ns = complete_ns;
        decoded.rendered_to_surface = render;

        stats_.frames_decoded++;
        if (complete_ns >= decoded.submit_time_ns) {
            stats_.last_decode_ms =
                static_cast<double>(complete_ns - decoded.submit_time_ns) * 1e-6;
        }
        return decoded;
    }
    return std::nullopt;
#else
    (void)pts_us;
    stats_.frames_submitted++;
    stats_.frames_decoded++;
    stats_.bytes_decoded += frame.payload.size();
    const uint64_t complete_ns = submit_ns;
    stats_.last_decode_ms = 0.0;

    DecodedFrameInfo decoded{};
    decoded.frame_id = meta.frame_id;
    decoded.pose_id = meta.pose_id;
    decoded.render_timestamp_ns = meta.render_timestamp_ns;
    decoded.submit_time_ns = submit_ns;
    decoded.complete_time_ns = complete_ns;
    decoded.codec = active_codec_;
    decoded.is_idr = meta.is_idr;
    decoded.rendered_to_surface = (output_surface_ != nullptr);
    return decoded;
#endif
}

} // namespace primevr::quest
