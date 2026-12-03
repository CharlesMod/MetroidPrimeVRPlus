#include "quest_session.hpp"

#include <array>
#include <cstring>

namespace primevr::quest {

QuestSession::QuestSession(const QuestSessionConfig& config)
    : config_(config),
      reassembler_(config.max_inflight_frames),
      atw_(config.atw_ring_capacity) {}

QuestSession::~QuestSession() {
    DisconnectNetwork();
    decoder_.Shutdown();
}

bool QuestSession::InitializeDecoder(ANativeWindow* output_surface) {
    return decoder_.Initialize(config_.decoder, output_surface);
}

bool QuestSession::ConnectNetwork() {
    DisconnectNetwork();
    if (!primevr::stream::UdpSocket::MakeAddress(config_.host_ip, config_.host_port, host_addr_)) {
        return false;
    }
    if (!socket_.Open(config_.local_bind_port, config_.enable_dscp_ef)) {
        return false;
    }
    host_addr_valid_ = true;
    return true;
}

void QuestSession::DisconnectNetwork() noexcept {
    socket_.Close();
    host_addr_valid_ = false;
}

primevr::stream::WirePose QuestSession::ToWirePose(const Pose6DoF& pose) noexcept {
    primevr::stream::WirePose out{};
    out.pos[0] = pose.position.x;
    out.pos[1] = pose.position.y;
    out.pos[2] = pose.position.z;

    const Quat q = pose.orientation.Normalized();
    out.quat[0] = q.x;
    out.quat[1] = q.y;
    out.quat[2] = q.z;
    out.quat[3] = q.w;

    out.lin_vel[0] = pose.linear_velocity.x;
    out.lin_vel[1] = pose.linear_velocity.y;
    out.lin_vel[2] = pose.linear_velocity.z;

    out.ang_vel[0] = pose.angular_velocity.x;
    out.ang_vel[1] = pose.angular_velocity.y;
    out.ang_vel[2] = pose.angular_velocity.z;

    out.valid = pose.valid ? 1 : 0;
    return out;
}

primevr::stream::PoseTelemetryPacket QuestSession::BuildPoseTelemetryPacket(
    const PoseTelemetrySample& sample) {
    const uint64_t pose_id = (sample.pose_id != 0) ? sample.pose_id : next_pose_id_++;
    if (sample.pose_id >= next_pose_id_) {
        next_pose_id_ = sample.pose_id + 1;
    }

    const uint64_t client_ns =
        (sample.client_time_ns != 0) ? sample.client_time_ns : primevr::stream::NowNanos();

    primevr::stream::PoseTelemetryPacket pkt{};
    pkt.header.magic = primevr::stream::kProtocolMagic;
    pkt.header.version = primevr::stream::kProtocolVersion;
    pkt.header.type = primevr::stream::PacketType::PoseTelemetry;
    pkt.header.flags = 0;
    pkt.header.sequence = tx_sequence_++;

    pkt.pose_id = pose_id;
    pkt.client_time_ns = client_ns;
    pkt.predicted_display_time_ns =
        (sample.predicted_display_time_ns != 0) ? sample.predicted_display_time_ns : client_ns;

    pkt.head = ToWirePose(sample.head);
    pkt.left_hand = ToWirePose(sample.left_hand);
    pkt.right_hand = ToWirePose(sample.right_hand);

    pkt.left_eye_fov[0] = sample.left_eye_fov.angle_left;
    pkt.left_eye_fov[1] = sample.left_eye_fov.angle_right;
    pkt.left_eye_fov[2] = sample.left_eye_fov.angle_up;
    pkt.left_eye_fov[3] = sample.left_eye_fov.angle_down;

    pkt.right_eye_fov[0] = sample.right_eye_fov.angle_left;
    pkt.right_eye_fov[1] = sample.right_eye_fov.angle_right;
    pkt.right_eye_fov[2] = sample.right_eye_fov.angle_up;
    pkt.right_eye_fov[3] = sample.right_eye_fov.angle_down;

    pkt.ipd_meters = sample.ipd_meters;
    pkt.buttons_mask = sample.controls.buttons_mask;
    pkt.trigger_left = sample.controls.trigger_left;
    pkt.trigger_right = sample.controls.trigger_right;
    pkt.grip_left = sample.controls.grip_left;
    pkt.grip_right = sample.controls.grip_right;
    pkt.thumbstick_left[0] = sample.controls.thumbstick_left[0];
    pkt.thumbstick_left[1] = sample.controls.thumbstick_left[1];
    pkt.thumbstick_right[0] = sample.controls.thumbstick_right[0];
    pkt.thumbstick_right[1] = sample.controls.thumbstick_right[1];

    // Record the head pose in the ATW ring buffer under the exact pose_id transmitted
    // to the PC host so returning VideoFragments can compute 0-lag rotational ATW.
    if (sample.head.valid) {
        atw_.RecordPose(pose_id, sample.head.orientation, sample.head.position, client_ns);
    }

    stats_.telemetry_packets_built++;
    return pkt;
}

bool QuestSession::SendPoseTelemetry(const PoseTelemetrySample& sample) {
    const auto pkt = BuildPoseTelemetryPacket(sample);
    if (!IsNetworkConnected()) {
        return false;
    }
    const bool sent = socket_.SendTo(&pkt, sizeof(pkt), host_addr_);
    if (sent) {
        stats_.telemetry_packets_sent++;
    }
    return sent;
}

primevr::stream::ClockPingPacket QuestSession::BuildClockPingPacket(uint64_t client_send_ns) {
    primevr::stream::ClockPingPacket ping{};
    ping.header.magic = primevr::stream::kProtocolMagic;
    ping.header.version = primevr::stream::kProtocolVersion;
    ping.header.type = primevr::stream::PacketType::ClockPing;
    ping.header.flags = 0;
    ping.header.sequence = tx_sequence_++;
    ping.client_send_ns = (client_send_ns != 0) ? client_send_ns : primevr::stream::NowNanos();
    stats_.clock_pings_built++;
    return ping;
}

bool QuestSession::SendClockPing(uint64_t client_send_ns) {
    const auto ping = BuildClockPingPacket(client_send_ns);
    if (!IsNetworkConnected()) {
        return false;
    }
    return socket_.SendTo(&ping, sizeof(ping), host_addr_);
}

primevr::stream::ClockSyncEstimate QuestSession::HandleClockPong(
    const primevr::stream::ClockPongPacket& pong,
    uint64_t client_recv_ns) noexcept {
    const int64_t t1 = static_cast<int64_t>(pong.client_send_ns);
    const int64_t t2 = static_cast<int64_t>(pong.host_recv_ns);
    const int64_t t3 = static_cast<int64_t>(pong.host_send_ns);
    const int64_t t4 = static_cast<int64_t>(client_recv_ns);

    const int64_t total_elapsed = t4 - t1;
    const int64_t host_processing = t3 - t2;
    const int64_t rtt_signed =
        (total_elapsed > host_processing) ? (total_elapsed - host_processing) : 0;
    const uint64_t rtt_ns = static_cast<uint64_t>(rtt_signed);

    // Standard PTP/NTP symmetric-path offset: client_time + offset_ns ~= host_time.
    const int64_t sample_offset_ns = ((t2 - t1) + (t3 - t4)) / 2;

    if (!clock_sync_.valid || rtt_ns <= clock_sync_.rtt_ns) {
        clock_sync_.offset_ns = sample_offset_ns;
        clock_sync_.rtt_ns = rtt_ns;
        clock_sync_.valid = true;
    } else {
        // Gentle EWMA to track crystal drift while ignoring Wi-Fi jitter spikes.
        clock_sync_.offset_ns =
            (clock_sync_.offset_ns * 7 + sample_offset_ns) / 8;
        clock_sync_.rtt_ns =
            (clock_sync_.rtt_ns * 7 + rtt_ns) / 8;
    }

    stats_.clock_pongs_received++;
    return clock_sync_;
}

std::optional<DecodedFrameInfo> QuestSession::HandleIncomingPacket(const uint8_t* data,
                                                                   size_t size,
                                                                   uint64_t now_ns) {
    if (!data || size < sizeof(primevr::stream::PacketHeader)) {
        stats_.invalid_packets_dropped++;
        return std::nullopt;
    }

    primevr::stream::PacketHeader hdr{};
    std::memcpy(&hdr, data, sizeof(hdr));
    if (hdr.magic != primevr::stream::kProtocolMagic ||
        hdr.version != primevr::stream::kProtocolVersion) {
        stats_.invalid_packets_dropped++;
        return std::nullopt;
    }

    switch (hdr.type) {
        case primevr::stream::PacketType::ClockPong: {
            if (size < sizeof(primevr::stream::ClockPongPacket)) {
                stats_.invalid_packets_dropped++;
                return std::nullopt;
            }
            primevr::stream::ClockPongPacket pong{};
            std::memcpy(&pong, data, sizeof(pong));
            const uint64_t recv_ns = (now_ns != 0) ? now_ns : primevr::stream::NowNanos();
            HandleClockPong(pong, recv_ns);
            return std::nullopt;
        }

        case primevr::stream::PacketType::HapticPulse: {
            if (size < sizeof(primevr::stream::HapticPulsePacket)) {
                stats_.invalid_packets_dropped++;
                return std::nullopt;
            }
            primevr::stream::HapticPulsePacket haptic{};
            std::memcpy(&haptic, data, sizeof(haptic));
            stats_.haptic_pulses_received++;
            if (haptic_cb_) {
                haptic_cb_(haptic);
            }
            return std::nullopt;
        }

        case primevr::stream::PacketType::VideoFragment: {
            stats_.video_fragments_received++;
            auto frame = reassembler_.PushFragment(data, size);
            if (!frame.has_value()) {
                return std::nullopt;
            }
            stats_.video_frames_reassembled++;

            auto decoded = decoder_.SubmitFrame(*frame, now_ns);
            if (decoded.has_value()) {
                stats_.video_frames_decoded++;
                latest_decoded_frame_ = decoded;
            }
            return decoded;
        }

        default:
            stats_.invalid_packets_dropped++;
            return std::nullopt;
    }
}

size_t QuestSession::PollNetwork(uint64_t now_ns, size_t max_packets) {
    if (!socket_.IsOpen()) {
        return 0;
    }

    std::array<uint8_t, 2048> rx_buf{};
    sockaddr_in src{};
    size_t processed = 0;

    for (size_t i = 0; i < max_packets; ++i) {
        const int n = socket_.RecvFrom(rx_buf.data(), rx_buf.size(), src);
        if (n <= 0) {
            break;
        }
        HandleIncomingPacket(rx_buf.data(), static_cast<size_t>(n), now_ns);
        processed++;
    }
    return processed;
}

std::optional<AtwWarpResult> QuestSession::ComputeLatestAtwWarp(
    const Quat& latest_head_pose) const noexcept {
    if (!latest_decoded_frame_.has_value()) {
        return std::nullopt;
    }
    return atw_.ComputeReprojection(latest_decoded_frame_->pose_id, latest_head_pose);
}

} // namespace primevr::quest
