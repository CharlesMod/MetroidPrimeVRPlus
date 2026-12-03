#pragma once

#include "protocol.hpp"

#include <cstdint>
#include <string>
#include <vector>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <netinet/in.h>
#endif

namespace primevr::stream {

// Monotonic steady clock in nanoseconds (Linux & Windows).
uint64_t NowNanos() noexcept;

struct ClockSyncEstimate {
    int64_t offset_ns = 0; // client_time + offset_ns ~= host_time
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

// Low-latency cross-platform (Linux + Windows Winsock2) UDP socket configured
// with DSCP EF (WMM Voice/Video queue) and tuned buffers for Wi-Fi 5/6 VR streaming.
class UdpSocket {
public:
    UdpSocket() = default;
    ~UdpSocket();

    UdpSocket(const UdpSocket&) = delete;
    UdpSocket& operator=(const UdpSocket&) = delete;

    bool Open(uint16_t bind_port, bool enable_dscp_ef = true);
    void Close() noexcept;
    bool IsOpen() const noexcept;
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
#ifdef _WIN32
    uintptr_t fd_ = ~static_cast<uintptr_t>(0); // INVALID_SOCKET
#else
    int fd_ = -1;
#endif
    uint16_t bound_port_ = 0;
};

} // namespace primevr::stream
