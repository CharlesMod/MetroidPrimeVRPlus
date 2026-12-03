#include "jit_pacer.hpp"

#include "../stream_protocol/udp_transport.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <thread>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <pthread.h>
#include <sched.h>
#include <sys/prctl.h>
#endif

namespace primevr {

JitFramePacer::JitFramePacer(const JitPacerConfig& cfg) noexcept : cfg_(cfg) {
    stats_.current_margin_ms = cfg_.min_margin_ms;
}

uint64_t JitFramePacer::ComputeWakeTimeNs(uint64_t scanout_deadline_ns) const noexcept {
    const double frame_period_ms = 1000.0 / std::max(cfg_.target_refresh_hz, 30.0f);
    const double predicted_ms = initialized_ ? stats_.ema_work_ms : (frame_period_ms * 0.35);
    const double lead_ms = std::min(predicted_ms + stats_.current_margin_ms, frame_period_ms);
    const uint64_t lead_ns = static_cast<uint64_t>(lead_ms * 1'000'000.0);
    return (scanout_deadline_ns > lead_ns) ? (scanout_deadline_ns - lead_ns) : 0ULL;
}

double JitFramePacer::WaitUntilRunningStart(uint64_t now_ns,
                                            uint64_t scanout_deadline_ns) noexcept {
    const uint64_t wake_ns = ComputeWakeTimeNs(scanout_deadline_ns);
    if (wake_ns <= now_ns) {
        stats_.last_saved_latency_ms = 0.0;
        stats_.paced_frames++;
        return 0.0;
    }

    const double saved_ms = static_cast<double>(wake_ns - now_ns) * 1e-6;
    while (true) {
        const uint64_t cur = stream::NowNanos();
        if (cur >= wake_ns) {
            break;
        }
        const uint64_t rem = wake_ns - cur;
        if (rem > cfg_.spin_threshold_ns) {
            std::this_thread::sleep_for(std::chrono::nanoseconds(rem - cfg_.spin_threshold_ns));
        }
    }

    stats_.last_saved_latency_ms = saved_ms;
    stats_.paced_frames++;
    return saved_ms;
}

void JitFramePacer::RecordWorkDurationNs(uint64_t work_ns) noexcept {
    const double work_ms = static_cast<double>(work_ns) * 1e-6;
    if (!initialized_) {
        stats_.ema_work_ms = work_ms;
        stats_.mad_jitter_ms = 0.25;
        initialized_ = true;
    } else {
        const double dev = std::fabs(work_ms - stats_.ema_work_ms);
        stats_.ema_work_ms =
            (1.0 - cfg_.ema_alpha) * stats_.ema_work_ms + cfg_.ema_alpha * work_ms;
        stats_.mad_jitter_ms =
            (1.0 - cfg_.ema_alpha) * stats_.mad_jitter_ms + cfg_.ema_alpha * dev;
    }

    stats_.current_margin_ms = std::clamp(
        cfg_.min_margin_ms + cfg_.jitter_multiplier * stats_.mad_jitter_ms,
        cfg_.min_margin_ms,
        cfg_.max_margin_ms);
}

void JitFramePacer::ConfigureLowLatencyThread(int pin_cpu_core) noexcept {
#ifdef _WIN32
    ::SetThreadPriority(::GetCurrentThread(), THREAD_PRIORITY_TIME_CRITICAL);
    if (pin_cpu_core >= 0 && pin_cpu_core < 64) {
        ::SetThreadAffinityMask(::GetCurrentThread(), static_cast<DWORD_PTR>(1ULL << pin_cpu_core));
    }
#else
    // Eliminate Linux 50 us default timer slack for sub-millisecond JIT wake accuracy.
    ::prctl(PR_SET_TIMERSLACK, 1, 0, 0, 0);
    if (pin_cpu_core >= 0) {
        cpu_set_t cpuset;
        CPU_ZERO(&cpuset);
        CPU_SET(pin_cpu_core, &cpuset);
        ::pthread_setaffinity_np(::pthread_self(), sizeof(cpu_set_t), &cpuset);
    }
#endif
}

} // namespace primevr
