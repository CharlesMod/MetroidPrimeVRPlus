#include "quest_stream_backend.hpp"

#include <cstring>

namespace primevr::hmd {
namespace {

Pose6DoF UnpackWirePose(const stream::WirePose& wp, uint64_t pose_id, uint64_t ts_ns) noexcept {
    Pose6DoF p{};
    p.position = {wp.pos[0], wp.pos[1], wp.pos[2]};
    p.orientation = Quat{wp.quat[0], wp.quat[1], wp.quat[2], wp.quat[3]}.Normalized();
    p.linear_velocity = {wp.lin_vel[0], wp.lin_vel[1], wp.lin_vel[2]};
    p.angular_velocity = {wp.ang_vel[0], wp.ang_vel[1], wp.ang_vel[2]};
    p.pose_id = pose_id;
    p.timestamp_ns = ts_ns;
    p.valid = wp.valid != 0;
    return p;
}

} // namespace

QuestStreamHmdBackend::QuestStreamHmdBackend(uint16_t listen_port, uint32_t pacing_window_us)
    : profile_(MakeQuest3Profile()),
      listen_port_(listen_port),
      pacing_window_us_(pacing_window_us) {}

QuestStreamHmdBackend::~QuestStreamHmdBackend() { Shutdown(); }

bool QuestStreamHmdBackend::Initialize() {
    has_peer_ = false;
    return socket_.Open(listen_port_, /*enable_dscp_ef=*/true);
}

void QuestStreamHmdBackend::Shutdown() noexcept {
    socket_.Close();
    has_peer_ = false;
}

bool QuestStreamHmdBackend::PollFrameState(uint64_t target_display_time_ns, HmdFrameState& out) {
    if (!socket_.IsOpen()) {
        return false;
    }

    uint8_t buf[2048];
    sockaddr_in src{};
    while (true) {
        const int n = socket_.RecvFrom(buf, sizeof(buf), src);
        if (n <= 0) {
            break;
        }
        if (static_cast<size_t>(n) < sizeof(stream::PacketHeader)) {
            continue;
        }

        stream::PacketHeader hdr{};
        std::memcpy(&hdr, buf, sizeof(hdr));
        if (hdr.magic != stream::kProtocolMagic || hdr.version != stream::kProtocolVersion) {
            continue;
        }

        if (hdr.type == stream::PacketType::ClockPing &&
            static_cast<size_t>(n) >= sizeof(stream::ClockPingPacket)) {
            stream::ClockPingPacket ping{};
            std::memcpy(&ping, buf, sizeof(ping));
            const uint64_t now = stream::NowNanos();
            stream::ClockPongPacket pong{};
            pong.header.magic = stream::kProtocolMagic;
            pong.header.version = stream::kProtocolVersion;
            pong.header.type = stream::PacketType::ClockPong;
            pong.header.sequence = seq_counter_++;
            pong.client_send_ns = ping.client_send_ns;
            pong.host_recv_ns = now;
            pong.host_send_ns = stream::NowNanos();
            socket_.SendTo(&pong, sizeof(pong), src);
        } else if (hdr.type == stream::PacketType::PoseTelemetry &&
                   static_cast<size_t>(n) >= sizeof(stream::PoseTelemetryPacket)) {
            stream::PoseTelemetryPacket pkt{};
            std::memcpy(&pkt, buf, sizeof(pkt));
            peer_addr_ = src;
            has_peer_ = true;

            latest_state_.frame_index++;
            latest_state_.predicted_display_time_ns = pkt.predicted_display_time_ns;
            latest_state_.head = UnpackWirePose(pkt.head, pkt.pose_id, pkt.client_time_ns);
            latest_state_.left_hand.pose =
                UnpackWirePose(pkt.left_hand, pkt.pose_id, pkt.client_time_ns);
            latest_state_.right_hand.pose =
                UnpackWirePose(pkt.right_hand, pkt.pose_id, pkt.client_time_ns);
            latest_state_.left_hand.type = ControllerType::QuestTouchPlus;
            latest_state_.right_hand.type = ControllerType::QuestTouchPlus;
            latest_state_.left_hand.trigger = pkt.trigger_left;
            latest_state_.right_hand.trigger = pkt.trigger_right;
            latest_state_.left_hand.grip = pkt.grip_left;
            latest_state_.right_hand.grip = pkt.grip_right;
            latest_state_.left_hand.stick_x = pkt.thumbstick_left[0];
            latest_state_.left_hand.stick_y = pkt.thumbstick_left[1];
            latest_state_.right_hand.stick_x = pkt.thumbstick_right[0];
            latest_state_.right_hand.stick_y = pkt.thumbstick_right[1];
            latest_state_.left_eye_fov = {pkt.left_eye_fov[0], pkt.left_eye_fov[1],
                                          pkt.left_eye_fov[2], pkt.left_eye_fov[3]};
            latest_state_.right_eye_fov = {pkt.right_eye_fov[0], pkt.right_eye_fov[1],
                                           pkt.right_eye_fov[2], pkt.right_eye_fov[3]};
            latest_state_.ipd_meters = pkt.ipd_meters;
            latest_state_.tracking_valid = latest_state_.head.valid;
        }
    }

    if (!has_peer_) {
        return false;
    }

    out = latest_state_;
    out.head = PredictPose(latest_state_.head, target_display_time_ns);
    return true;
}

bool QuestStreamHmdBackend::SubmitStereoFrame(const StereoFrameSubmission& submission) {
    if (!has_peer_ || !submission.encoded_payload || submission.encoded_bytes == 0) {
        return false;
    }
    auto frags = stream::FragmentVideoFrame(
        submission.frame_id,
        submission.pose_id,
        submission.render_timestamp_ns,
        submission.codec,
        submission.is_idr,
        submission.encoded_payload,
        submission.encoded_bytes,
        seq_counter_);
    return socket_.SendPacedFragments(frags, peer_addr_, pacing_window_us_) == frags.size();
}

void QuestStreamHmdBackend::TriggerHaptic(uint8_t hand, float amplitude, float frequency_hz,
                                          uint32_t duration_us) {
    if (!has_peer_) {
        return;
    }
    stream::HapticPulsePacket pkt{};
    pkt.header.magic = stream::kProtocolMagic;
    pkt.header.version = stream::kProtocolVersion;
    pkt.header.type = stream::PacketType::HapticPulse;
    pkt.header.sequence = seq_counter_++;
    pkt.hand = hand;
    pkt.amplitude = amplitude;
    pkt.frequency_hz = frequency_hz;
    pkt.duration_us = duration_us;
    socket_.SendTo(&pkt, sizeof(pkt), peer_addr_);
}

} // namespace primevr::hmd
