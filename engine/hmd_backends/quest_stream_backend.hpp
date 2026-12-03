#pragma once

#include "../stream_protocol/udp_transport.hpp"
#include "../vr_core/hmd_backend.hpp"

#include <cstdint>
#include <string>

namespace primevr::hmd {

// Wraps our custom PVR1 wireless UDP streamer as a pluggable IHmdBackend for Meta Quest 3.
class QuestStreamHmdBackend final : public IHmdBackend {
public:
    QuestStreamHmdBackend(uint16_t listen_port, uint32_t pacing_window_us = 2000);
    ~QuestStreamHmdBackend() override;

    const char* BackendName() const noexcept override { return "Quest3Wireless(PVR1/UDP)"; }
    const HmdOpticalProfile& Profile() const noexcept override { return profile_; }

    bool Initialize() override;
    void Shutdown() noexcept override;
    bool IsConnected() const noexcept override { return has_peer_; }

    bool PollFrameState(uint64_t target_display_time_ns, HmdFrameState& out) override;
    bool SubmitStereoFrame(const StereoFrameSubmission& submission) override;
    void TriggerHaptic(uint8_t hand, float amplitude, float frequency_hz,
                       uint32_t duration_us) override;

    uint16_t BoundPort() const noexcept { return socket_.BoundPort(); }

private:
    HmdOpticalProfile profile_;
    uint16_t listen_port_;
    uint32_t pacing_window_us_;
    stream::UdpSocket socket_;
    sockaddr_in peer_addr_{};
    bool has_peer_ = false;
    HmdFrameState latest_state_{};
    uint32_t seq_counter_ = 1;
};

} // namespace primevr::hmd
