#pragma once

#include "protocol.hpp"

#include <cstdint>
#include <netinet/in.h>
#include <string>
#include <vector>

namespace primevr::stream {

// Monotonic steady clock in nanoseconds (Linux CLOCK_MONOTONIC).
uint64_t NowNanos() noexcept;

struct ClockSyncEstimate {
    int64_t offset_ns = 0;   // client_time + offset_ns ~= host_time
    uint64_t rtt_ns = 0;
    bool valid = false;
};

#pragma pack(push, 1)
struct ClockPingPacket {
    PacketHeader header;
    uint64_t client_send_ns;
};

struct ClockPongPacket {
    PacketHeader header;
    uint64_t client_send_ns;
    uint64_t host_recv_ns;
    uint64_t host_send_ns;
};
#pragma pack(pop)

// Low-latency Linux UDP socket configured with DSCP EF (WMM Voice/Video queue)
// and tuned socket buffers for Wi-Fi 5/6 VR streaming.
class UdpSocket {
public:
    UdpSocket() = default;
    ~UdpSocket();

    UdpSocket(const UdpSocket&) = delete;
    UdpSocket& operator=(const UdpSocket&) = delete;

    bool Open(uint16_t bind_port, bool enable_dscp_ef = true);
    void Close() noexcept;
    bool IsOpen() const noexcept { return fd_ >= 0; }
    uint16_t BoundPort() const noexcept { return bound_port_; }

    // Non-blocking send/receive.
    bool SendTo(const void* data, size_t size, const sockaddr_in& dest) const noexcept;
    int RecvFrom(void* buffer, size_t max_size, sockaddr_in& src_out) const noexcept;

    // Paces a batch of video fragments smoothly over pacing_window_us microseconds
    // to avoid overflowing Wi-Fi 5 AP TX queues with back-to-back microbursts.
    size_t SendPacedFragments(const std::vector<std::vector<uint8_t>>& packets,
                              const sockaddr_in& dest,
                              uint32_t pacing_window_us) const noexcept;

    static bool MakeAddress(const std::string& ip, uint16_t port, sockaddr_in& out) noexcept;

private:
    int fd_ = -1;
    uint16_t bound_port_ = 0;
};

} // namespace primevr::stream
