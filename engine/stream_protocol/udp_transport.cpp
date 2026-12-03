#include "udp_transport.hpp"

#include <arpa/inet.h>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <netinet/ip.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

namespace primevr::stream {

uint64_t NowNanos() noexcept {
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1'000'000'000ULL +
           static_cast<uint64_t>(ts.tv_nsec);
}

UdpSocket::~UdpSocket() { Close(); }

bool UdpSocket::Open(uint16_t bind_port, bool enable_dscp_ef) {
    Close();

    fd_ = ::socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, IPPROTO_UDP);
    if (fd_ < 0) {
        return false;
    }

    int reuse = 1;
    ::setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

    // Size socket buffers for 250 Mbps VR video bursts without kernel drops,
    // while keeping queue depth bounded for low latency.
    int buf_bytes = 2 * 1024 * 1024;
    ::setsockopt(fd_, SOL_SOCKET, SO_SNDBUF, &buf_bytes, sizeof(buf_bytes));
    ::setsockopt(fd_, SOL_SOCKET, SO_RCVBUF, &buf_bytes, sizeof(buf_bytes));

    if (enable_dscp_ef) {
        // DSCP 46 (Expedited Forwarding = 0xB8) maps to WMM AC_VO/AC_VI on Wi-Fi 5 APs.
        int tos = 0xB8;
        ::setsockopt(fd_, IPPROTO_IP, IP_TOS, &tos, sizeof(tos));
    }

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(bind_port);

    if (::bind(fd_, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) < 0) {
        Close();
        return false;
    }

    socklen_t len = sizeof(addr);
    if (::getsockname(fd_, reinterpret_cast<sockaddr*>(&addr), &len) == 0) {
        bound_port_ = ntohs(addr.sin_port);
    }
    return true;
}

void UdpSocket::Close() noexcept {
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
        bound_port_ = 0;
    }
}

bool UdpSocket::SendTo(const void* data, size_t size, const sockaddr_in& dest) const noexcept {
    if (fd_ < 0 || !data || size == 0) {
        return false;
    }
    const ssize_t sent = ::sendto(fd_, data, size, MSG_DONTWAIT,
                                  reinterpret_cast<const sockaddr*>(&dest), sizeof(dest));
    return sent == static_cast<ssize_t>(size);
}

int UdpSocket::RecvFrom(void* buffer, size_t max_size, sockaddr_in& src_out) const noexcept {
    if (fd_ < 0 || !buffer || max_size == 0) {
        return -1;
    }
    socklen_t src_len = sizeof(src_out);
    const ssize_t n = ::recvfrom(fd_, buffer, max_size, MSG_DONTWAIT,
                                 reinterpret_cast<sockaddr*>(&src_out), &src_len);
    if (n < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
            return 0;
        }
        return -1;
    }
    return static_cast<int>(n);
}

size_t UdpSocket::SendPacedFragments(const std::vector<std::vector<uint8_t>>& packets,
                                     const sockaddr_in& dest,
                                     uint32_t pacing_window_us) const noexcept {
    if (packets.empty()) {
        return 0;
    }
    const uint64_t start_ns = NowNanos();
    const uint64_t window_ns = static_cast<uint64_t>(pacing_window_us) * 1000ULL;
    size_t sent_count = 0;

    for (size_t i = 0; i < packets.size(); ++i) {
        if (pacing_window_us > 0 && packets.size() > 1 && i > 0) {
            const uint64_t target_ns = start_ns + (window_ns * i) / packets.size();
            while (NowNanos() < target_ns) {
                // Short busy-wait for sub-millisecond Wi-Fi packet spacing precision.
                // Yield if >150 us remaining to avoid hogging CPU.
                if (target_ns - NowNanos() > 150'000ULL) {
                    timespec req{0, 50'000};
                    ::nanosleep(&req, nullptr);
                }
            }
        }
        if (SendTo(packets[i].data(), packets[i].size(), dest)) {
            sent_count++;
        }
    }
    return sent_count;
}

bool UdpSocket::MakeAddress(const std::string& ip, uint16_t port, sockaddr_in& out) noexcept {
    std::memset(&out, 0, sizeof(out));
    out.sin_family = AF_INET;
    out.sin_port = htons(port);
    return ::inet_pton(AF_INET, ip.c_str(), &out.sin_addr) == 1;
}

} // namespace primevr::stream
