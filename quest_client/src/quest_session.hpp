#pragma once

#include "atw_reprojector.hpp"
#include "av1_decoder.hpp"
#include "stream_protocol/protocol.hpp"
#include "stream_protocol/udp_transport.hpp"
#include "vr_core/pose_predictor.hpp"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>

namespace primevr::quest {

struct QuestSessionConfig {
    std::string host_ip = "192.168.50.2";
    uint16_t host_port = 9944;
    uint16_t local_bind_port = 0; // 0 = ephemeral OS port
    bool enable_dscp_ef = true;
    size_t max_inflight_frames = 4;
    size_t atw_ring_capacity = AtwReprojector::kDefaultRingCapacity;
    DecoderConfig decoder{};
};

struct ControllerInputs {
    uint32_t buttons_mask = 0;
    float trigger_left = 0.0f;
    float trigger_right = 0.0f;
    float grip_left = 0.0f;
    float grip_right = 0.0f;
    float thumbstick_left[2] = {0.0f, 0.0f};
    float thumbstick_right[2] = {0.0f, 0.0f};
};

struct PoseTelemetrySample {
    uint64_t pose_id = 0; // If 0, QuestSession assigns the next monotonic pose_id.
    uint64_t client_time_ns = 0;
    uint64_t predicted_display_time_ns = 0;
    Pose6DoF head{};
    Pose6DoF left_hand{};
    Pose6DoF right_hand{};
    EyeFov left_eye_fov{};
    EyeFov right_eye_fov{};
    float ipd_meters = 0.064f;
    ControllerInputs controls{};
};

struct SessionStats {
    uint64_t telemetry_packets_built = 0;
    uint64_t telemetry_packets_sent = 0;
    uint64_t clock_pings_built = 0;
    uint64_t clock_pongs_received = 0;
    uint64_t video_fragments_received = 0;
    uint64_t video_frames_reassembled = 0;
    uint64_t video_frames_decoded = 0;
    uint64_t haptic_pulses_received = 0;
    uint64_t invalid_packets_dropped = 0;
};

// Core Quest 3 receiver session:
//  - Serializes high-frequency PVR1 PoseTelemetryPacket uplinks and records
//    each head pose in AtwReprojector keyed by pose_id.
//  - Runs 4-timestamp PTP ClockPing/ClockPong synchronization.
//  - Feeds incoming VideoFragment packets through FrameReassembler -> Av1Decoder -> AtwReprojector.
class QuestSession {
public:
    using HapticCallback = std::function<void(const primevr::stream::HapticPulsePacket&)>;

    explicit QuestSession(const QuestSessionConfig& config = {});
    ~QuestSession();

    QuestSession(const QuestSession&) = delete;
    QuestSession& operator=(const QuestSession&) = delete;

    // Initializes the AV1/HEVC hardware decoder (or Linux host stub).
    bool InitializeDecoder(ANativeWindow* output_surface = nullptr);

    // Opens the low-latency UDP socket (DSCP EF) and resolves host_ip:host_port.
    bool ConnectNetwork();
    void DisconnectNetwork() noexcept;
    bool IsNetworkConnected() const noexcept { return socket_.IsOpen() && host_addr_valid_; }
    uint16_t LocalPort() const noexcept { return socket_.BoundPort(); }

    void SetHapticCallback(HapticCallback cb) { haptic_cb_ = std::move(cb); }

    // Builds a PVR1 PoseTelemetryPacket and records the head pose in the ATW ring buffer.
    primevr::stream::PoseTelemetryPacket BuildPoseTelemetryPacket(
        const PoseTelemetrySample& sample);

    // Builds and transmits a PoseTelemetryPacket over UDP.
    bool SendPoseTelemetry(const PoseTelemetrySample& sample);

    // Builds a PVR1 ClockPingPacket for PTP clock synchronization.
    primevr::stream::ClockPingPacket BuildClockPingPacket(uint64_t client_send_ns = 0);

    // Builds and transmits a ClockPingPacket over UDP.
    bool SendClockPing(uint64_t client_send_ns = 0);

    // Processes a PVR1 ClockPongPacket and updates the PTP clock offset / RTT estimate.
    primevr::stream::ClockSyncEstimate HandleClockPong(
        const primevr::stream::ClockPongPacket& pong,
        uint64_t client_recv_ns) noexcept;

    // Processes a single incoming PVR1 UDP datagram (VideoFragment, ClockPong, HapticPulse).
    // Returns DecodedFrameInfo when a reassembled video frame finishes decoding.
    std::optional<DecodedFrameInfo> HandleIncomingPacket(const uint8_t* data,
                                                         size_t size,
                                                         uint64_t now_ns = 0);

    // Non-blocking drain of incoming UDP packets from the socket.
    // Returns the number of valid packets processed.
    size_t PollNetwork(uint64_t now_ns = 0, size_t max_packets = 64);

    // Computes the 0-lag Async Timewarp reprojection matrix for the most recently
    // decoded video frame against the latest display-time HMD orientation.
    std::optional<AtwWarpResult> ComputeLatestAtwWarp(
        const Quat& latest_head_pose) const noexcept;

    AtwReprojector& Atw() noexcept { return atw_; }
    const AtwReprojector& Atw() const noexcept { return atw_; }

    Av1Decoder& Decoder() noexcept { return decoder_; }
    const Av1Decoder& Decoder() const noexcept { return decoder_; }

    const primevr::stream::ClockSyncEstimate& ClockSync() const noexcept { return clock_sync_; }
    const SessionStats& Stats() const noexcept { return stats_; }
    const std::optional<DecodedFrameInfo>& LatestDecodedFrame() const noexcept {
        return latest_decoded_frame_;
    }

private:
    static primevr::stream::WirePose ToWirePose(const Pose6DoF& pose) noexcept;

    QuestSessionConfig config_;
    primevr::stream::UdpSocket socket_;
    sockaddr_in host_addr_{};
    bool host_addr_valid_ = false;

    primevr::stream::FrameReassembler reassembler_;
    Av1Decoder decoder_;
    AtwReprojector atw_;

    uint32_t tx_sequence_ = 0;
    uint64_t next_pose_id_ = 1;
    primevr::stream::ClockSyncEstimate clock_sync_{};
    std::optional<DecodedFrameInfo> latest_decoded_frame_;
    SessionStats stats_{};
    HapticCallback haptic_cb_;
};

} // namespace primevr::quest
