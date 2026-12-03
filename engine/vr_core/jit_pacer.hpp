#pragma once

#include <cstdint>

namespace primevr {

struct JitPacerConfig {
    float target_refresh_hz = 90.0f;
    double ema_alpha = 0.15;          // Smoothing weight for GPU+Encode duration EMA
    double min_margin_ms = 0.75;      // Minimum safety cushion before scanout deadline
    double max_margin_ms = 2.50;      // Cap cushion during transient spikes
    double jitter_multiplier = 2.0;   // Safety margin = clamp(min, max, jitter_mult * mad)
    uint64_t spin_threshold_ns = 150'000ULL; // Busy-wait final 150 us for sub-0.1ms accuracy
};

struct JitPacerStats {
    double ema_work_ms = 0.0;
    double mad_jitter_ms = 0.0;
    double current_margin_ms = 0.75;
    double last_saved_latency_ms = 0.0;
    uint64_t paced_frames = 0;
};

// Just-In-Time (JIT) Running-Start Frame Pacer.
// Delays frame start until the latest safe instant before the display scanout deadline
// so the pose sampled for rendering is as fresh as physically possible (saving 4-8 ms
// when rendering on a fast GPU like an RTX 5080).
class JitFramePacer {
public:
    explicit JitFramePacer(const JitPacerConfig& cfg = {}) noexcept;

    // Computes the monotonic timestamp (ns) at which rendering should begin for a frame
    // targeting scanout_deadline_ns.
    uint64_t ComputeWakeTimeNs(uint64_t scanout_deadline_ns) const noexcept;

    // Sleeps until ComputeWakeTimeNs(scanout_deadline_ns) using coarse sleep + fine spin.
    // Returns the latency saved (in milliseconds) compared to starting immediately.
    double WaitUntilRunningStart(uint64_t now_ns, uint64_t scanout_deadline_ns) noexcept;

    // Feeds back measured CPU+GPU+Encode duration for the completed frame.
    void RecordWorkDurationNs(uint64_t work_ns) noexcept;

    const JitPacerStats& Stats() const noexcept { return stats_; }

    // Configures the current thread for low-latency VR pacing (Linux timer slack = 1 ns +
    // optional P-core affinity; Windows THREAD_PRIORITY_TIME_CRITICAL).
    static void ConfigureLowLatencyThread(int pin_cpu_core = -1) noexcept;

private:
    JitPacerConfig cfg_{};
    JitPacerStats stats_{};
    bool initialized_ = false;
};

} // namespace primevr
