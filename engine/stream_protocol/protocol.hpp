#pragma once

#include "../vr_core/pose_predictor.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <unordered_map>
#include <vector>

namespace primevr::stream {

constexpr uint32_t kProtocolMagic = 0x50565231u; // "PVR1"
constexpr uint16_t kProtocolVersion = 1;
constexpr size_t kMaxUdpPayload = 1380; // Safe MTU below 1500B Ethernet/Wi-Fi

enum class PacketType : uint8_t {
    ClockPing = 1,
    ClockPong = 2,
    PoseTelemetry = 3,  // Headset -> PC (1000 Hz or frame-synced)
    VideoFragment = 4,  // PC -> Headset (HEVC/AV1 stereo frame slice)
    HapticPulse = 5,    // PC -> Headset (controller rumble)
    StreamFeedback = 6, // Headset -> PC (loss/IDR request, decode latency)
};

#pragma pack(push, 1)

struct PacketHeader {
    uint32_t magic = kProtocolMagic;
    uint16_t version = kProtocolVersion;
    PacketType type = PacketType::ClockPing;
    uint8_t flags = 0;
    uint32_t sequence = 0;
};

struct WirePose {
    float pos[3];
    float quat[4];
    float lin_vel[3];
    float ang_vel[3];
    uint8_t valid;
};

// Sent from Quest client to PC host at high frequency.
struct PoseTelemetryPacket {
    PacketHeader header;
    uint64_t pose_id;
    uint64_t client_time_ns;
    uint64_t predicted_display_time_ns;
    WirePose head;
    WirePose left_hand;
    WirePose right_hand;
    float left_eye_fov[4];   // left, right, up, down (radians)
    float right_eye_fov[4];
    float ipd_meters;
    uint32_t buttons_mask;
    float trigger_left;
    float trigger_right;
    float grip_left;
    float grip_right;
    float thumbstick_left[2];
    float thumbstick_right[2];
};

// Sent from PC host to Quest client. Every video frame carries the exact pose_id
// used to render it so the Quest performs 0-lag Async Timewarp on the GPU.
struct VideoFragmentHeader {
    PacketHeader header;
    uint64_t frame_id;
    uint64_t pose_id;
    uint64_t render_timestamp_ns;
    uint32_t total_frame_bytes;
    uint16_t fragment_index;
    uint16_t fragment_count;
    uint16_t payload_bytes;
    uint8_t codec; // 0 = H.264, 1 = HEVC, 2 = AV1
    uint8_t is_idr;
    uint8_t slice_index; // Sub-frame slice index [0, slice_count - 1]
    uint8_t slice_count; // Total horizontal slices in this stereo frame (1 = full frame)
};

struct HapticPulsePacket {
    PacketHeader header;
    uint8_t hand; // 0 = left, 1 = right
    float amplitude;
    float frequency_hz;
    uint32_t duration_us;
};

#pragma pack(pop)

// Splits an encoded stereo video slice (or full frame when slice_count == 1) into MTU-safe UDP fragments.
// Sub-frame slicing lets Quest 3 start hardware AV1 decoding on Slice 0 while Sprinter encodes Slice 1.
std::vector<std::vector<uint8_t>> FragmentVideoSlice(
    uint64_t frame_id,
    uint8_t slice_index,
    uint8_t slice_count,
    uint64_t pose_id,
    uint64_t render_timestamp_ns,
    uint8_t codec,
    bool is_idr,
    const uint8_t* data,
    size_t size,
    uint32_t& sequence_counter);

// Convenience wrapper for single-slice (whole-frame) streaming.
std::vector<std::vector<uint8_t>> FragmentVideoFrame(
    uint64_t frame_id,
    uint64_t pose_id,
    uint64_t render_timestamp_ns,
    uint8_t codec,
    bool is_idr,
    const uint8_t* data,
    size_t size,
    uint32_t& sequence_counter);

struct ReassembledFrame {
    uint64_t frame_id = 0;
    uint8_t slice_index = 0;
    uint8_t slice_count = 1;
    uint64_t pose_id = 0;
    uint64_t render_timestamp_ns = 0;
    uint8_t codec = 0;
    bool is_idr = false;
    std::vector<uint8_t> payload;
};

// Reassembles incoming UDP video fragments out-of-order on the Quest receiver.
// Supports independent sub-frame slices so each slice emits immediately upon completion.
class FrameReassembler {
public:
    explicit FrameReassembler(size_t max_inflight_slices = 16)
        : max_inflight_frames_(max_inflight_slices) {}

    std::optional<ReassembledFrame> PushFragment(const uint8_t* packet_data, size_t packet_size);

private:
    struct InFlight {
        uint64_t frame_id = 0;
        uint8_t slice_index = 0;
        uint8_t slice_count = 1;
        uint64_t pose_id = 0;
        uint64_t render_timestamp_ns = 0;
        uint32_t total_bytes = 0;
        uint16_t expected_fragments = 0;
        uint16_t received_fragments = 0;
        uint8_t codec = 0;
        bool is_idr = false;
        std::vector<uint8_t> buffer;
        std::vector<uint8_t> received_mask;
    };

    size_t max_inflight_frames_;
    std::unordered_map<uint64_t, InFlight> inflight_;
};

} // namespace primevr::stream
