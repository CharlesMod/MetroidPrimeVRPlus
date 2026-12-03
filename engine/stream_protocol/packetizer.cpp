#include "protocol.hpp"

#include <algorithm>
#include <cstring>

namespace primevr::stream {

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
    uint32_t& sequence_counter) {
    std::vector<std::vector<uint8_t>> packets;
    if (!data || size == 0 || slice_count == 0 || slice_index >= slice_count) {
        return packets;
    }

    constexpr size_t kHeaderSize = sizeof(VideoFragmentHeader);
    constexpr size_t kChunkCapacity = kMaxUdpPayload - kHeaderSize;
    const size_t fragment_count = (size + kChunkCapacity - 1) / kChunkCapacity;
    packets.reserve(fragment_count);

    for (size_t i = 0; i < fragment_count; ++i) {
        const size_t offset = i * kChunkCapacity;
        const size_t chunk_len = std::min(kChunkCapacity, size - offset);

        VideoFragmentHeader hdr{};
        hdr.header.magic = kProtocolMagic;
        hdr.header.version = kProtocolVersion;
        hdr.header.type = PacketType::VideoFragment;
        hdr.header.sequence = sequence_counter++;
        hdr.frame_id = frame_id;
        hdr.pose_id = pose_id;
        hdr.render_timestamp_ns = render_timestamp_ns;
        hdr.total_frame_bytes = static_cast<uint32_t>(size);
        hdr.fragment_index = static_cast<uint16_t>(i);
        hdr.fragment_count = static_cast<uint16_t>(fragment_count);
        hdr.payload_bytes = static_cast<uint16_t>(chunk_len);
        hdr.codec = codec;
        hdr.is_idr = is_idr ? 1 : 0;
        hdr.slice_index = slice_index;
        hdr.slice_count = slice_count;

        std::vector<uint8_t> pkt(kHeaderSize + chunk_len);
        std::memcpy(pkt.data(), &hdr, kHeaderSize);
        std::memcpy(pkt.data() + kHeaderSize, data + offset, chunk_len);
        packets.push_back(std::move(pkt));
    }

    return packets;
}

std::vector<std::vector<uint8_t>> FragmentVideoFrame(
    uint64_t frame_id,
    uint64_t pose_id,
    uint64_t render_timestamp_ns,
    uint8_t codec,
    bool is_idr,
    const uint8_t* data,
    size_t size,
    uint32_t& sequence_counter) {
    return FragmentVideoSlice(frame_id, 0, 1, pose_id, render_timestamp_ns, codec, is_idr, data,
                              size, sequence_counter);
}

std::optional<ReassembledFrame> FrameReassembler::PushFragment(const uint8_t* packet_data,
                                                               size_t packet_size) {
    constexpr size_t kHeaderSize = sizeof(VideoFragmentHeader);
    constexpr size_t kChunkCapacity = kMaxUdpPayload - kHeaderSize;

    if (!packet_data || packet_size < kHeaderSize) {
        return std::nullopt;
    }

    VideoFragmentHeader hdr{};
    std::memcpy(&hdr, packet_data, kHeaderSize);

    if (hdr.header.magic != kProtocolMagic ||
        hdr.header.version != kProtocolVersion ||
        hdr.header.type != PacketType::VideoFragment ||
        hdr.fragment_count == 0 ||
        hdr.fragment_index >= hdr.fragment_count ||
        hdr.slice_count == 0 ||
        hdr.slice_index >= hdr.slice_count ||
        packet_size < kHeaderSize + hdr.payload_bytes) {
        return std::nullopt;
    }

    const uint64_t slice_key = (hdr.frame_id << 8) | static_cast<uint64_t>(hdr.slice_index);
    auto it = inflight_.find(slice_key);
    if (it == inflight_.end()) {
        if (inflight_.size() >= max_inflight_frames_) {
            auto oldest = inflight_.begin();
            for (auto cur = inflight_.begin(); cur != inflight_.end(); ++cur) {
                if (cur->first < oldest->first) {
                    oldest = cur;
                }
            }
            inflight_.erase(oldest);
        }

        InFlight entry{};
        entry.frame_id = hdr.frame_id;
        entry.slice_index = hdr.slice_index;
        entry.slice_count = hdr.slice_count;
        entry.pose_id = hdr.pose_id;
        entry.render_timestamp_ns = hdr.render_timestamp_ns;
        entry.total_bytes = hdr.total_frame_bytes;
        entry.expected_fragments = hdr.fragment_count;
        entry.codec = hdr.codec;
        entry.is_idr = hdr.is_idr != 0;
        entry.buffer.resize(hdr.total_frame_bytes);
        entry.received_mask.assign(hdr.fragment_count, 0);
        it = inflight_.emplace(slice_key, std::move(entry)).first;
    }

    InFlight& frame = it->second;
    const size_t offset = static_cast<size_t>(hdr.fragment_index) * kChunkCapacity;
    if (offset + hdr.payload_bytes > frame.buffer.size()) {
        return std::nullopt;
    }

    if (!frame.received_mask[hdr.fragment_index]) {
        std::memcpy(frame.buffer.data() + offset, packet_data + kHeaderSize, hdr.payload_bytes);
        frame.received_mask[hdr.fragment_index] = 1;
        frame.received_fragments++;
    }

    if (frame.received_fragments == frame.expected_fragments) {
        ReassembledFrame done{};
        done.frame_id = frame.frame_id;
        done.slice_index = frame.slice_index;
        done.slice_count = frame.slice_count;
        done.pose_id = frame.pose_id;
        done.render_timestamp_ns = frame.render_timestamp_ns;
        done.codec = frame.codec;
        done.is_idr = frame.is_idr;
        done.payload = std::move(frame.buffer);
        inflight_.erase(it);
        return done;
    }

    return std::nullopt;
}

} // namespace primevr::stream
