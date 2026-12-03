#include "udp_transport.hpp"

#include <chrono>
#include <cstring>
#include <thread>

#ifdef _WIN32
#include <mutex>
#else
#include <arpa/inet.h>
#include <cerrno>
#include <fcntl.h>
#include <netinet/ip.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>
#endif

namespace primevr::stream {
namespace {

#ifdef _WIN32
constexpr SOCKET kInvalidSock = INVALID_SOCKET;

void EnsureWinsockInitialized() {
    static std::once_flag flag;
    std::call_once(flag, []() {
        WSADATA wsa{};
        ::WSAStartup(MAKEWORD(2, 2), &wsa);
    });
}
#endif

} // namespace

uint64_t NowNanos() noexcept {
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(now).count());
}

UdpSocket::~UdpSocket() { Close(); }

bool UdpSocket::IsOpen() const noexcept {
#ifdef _WIN32
    return static_cast<SOCKET>(fd_) != kInvalidSock;
#else
    return fd_ >= 0;
#endif
}

bool UdpSocket::Open(uint16_t bind_port, bool enable_dscp_ef) {
    Close();

#ifdef _WIN32
    EnsureWinsockInitialized();
    SOCKET s = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (s == kInvalidSock) {
        return false;
    }
    fd_ = static_cast<uintptr_t>(s);

    u_long nonblock = 1;
    ::ioctlsocket(s, FIONBIO, &nonblock);

    BOOL reuse = TRUE;
    ::setsockopt(s, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&reuse), sizeof(reuse));

    int buf_bytes = 2 * 1024 * 1024;
    ::setsockopt(s, SOL_SOCKET, SO_SNDBUF, reinterpret_cast<const char*>(&buf_bytes),
                 sizeof(buf_bytes));
    ::setsockopt(s, SOL_SOCKET, SO_RCVBUF, reinterpret_cast<const char*>(&buf_bytes),
                 sizeof(buf_bytes));

    if (enable_dscp_ef) {
        int tos = 0xB8;
        ::setsockopt(s, IPPROTO_IP, IP_TOS, reinterpret_cast<const char*>(&tos), sizeof(tos));
    }
#else
    fd_ = ::socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, IPPROTO_UDP);
    if (fd_ < 0) {
        return false;
    }

    int reuse = 1;
    ::setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

    int buf_bytes = 2 * 1024 * 1024;
    ::setsockopt(fd_, SOL_SOCKET, SO_SNDBUF, &buf_bytes, sizeof(buf_bytes));
    ::setsockopt(fd_, SOL_SOCKET, SO_RCVBUF, &buf_bytes, sizeof(buf_bytes));

    if (enable_dscp_ef) {
        // DSCP 46 (Expedited Forwarding = 0xB8) maps to WMM AC_VO/AC_VI on Wi-Fi 5 APs.
        int tos = 0xB8;
        ::setsockopt(fd_, IPPROTO_IP, IP_TOS, &tos, sizeof(tos));
    }

#ifdef SO_BUSY_POLL
    // Best-effort Linux NIC busy-polling (50 us) to bypass interrupt coalescing latency.
    int busy_poll_us = 50;
    ::setsockopt(fd_, SOL_SOCKET, SO_BUSY_POLL, &busy_poll_us, sizeof(busy_poll_us));
#endif
#endif

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(bind_port);

#ifdef _WIN32
    if (::bind(static_cast<SOCKET>(fd_), reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) !=
        0) {
        Close();
        return false;
    }
    int len = sizeof(addr);
    if (::getsockname(static_cast<SOCKET>(fd_), reinterpret_cast<sockaddr*>(&addr), &len) == 0) {
        bound_port_ = ntohs(addr.sin_port);
    }
#else
    if (::bind(fd_, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) < 0) {
        Close();
        return false;
    }
    socklen_t len = sizeof(addr);
    if (::getsockname(fd_, reinterpret_cast<sockaddr*>(&addr), &len) == 0) {
        bound_port_ = ntohs(addr.sin_port);
    }
#endif
    return true;
}

void UdpSocket::Close() noexcept {
    if (IsOpen()) {
#ifdef _WIN32
        ::closesocket(static_cast<SOCKET>(fd_));
        fd_ = static_cast<uintptr_t>(kInvalidSock);
#else
        ::close(fd_);
        fd_ = -1;
#endif
        bound_port_ = 0;
    }
}

bool UdpSocket::SendTo(const void* data, size_t size, const sockaddr_in& dest) const noexcept {
    if (!IsOpen() || !data || size == 0) {
        return false;
    }
#ifdef _WIN32
    const int sent = ::sendto(static_cast<SOCKET>(fd_), static_cast<const char*>(data),
                              static_cast<int>(size), 0, reinterpret_cast<const sockaddr*>(&dest),
                              sizeof(dest));
    return sent == static_cast<int>(size);
#else
    const ssize_t sent = ::sendto(fd_, data, size, MSG_DONTWAIT,
                                  reinterpret_cast<const sockaddr*>(&dest), sizeof(dest));
    return sent == static_cast<ssize_t>(size);
#endif
}

int UdpSocket::RecvFrom(void* buffer, size_t max_size, sockaddr_in& src_out) const noexcept {
    if (!IsOpen() || !buffer || max_size == 0) {
        return -1;
    }
#ifdef _WIN32
    int src_len = sizeof(src_out);
    const int n = ::recvfrom(static_cast<SOCKET>(fd_), static_cast<char*>(buffer),
                             static_cast<int>(max_size), 0,
                             reinterpret_cast<sockaddr*>(&src_out), &src_len);
    if (n == SOCKET_ERROR) {
        const int err = ::WSAGetLastError();
        if (err == WSAEWOULDBLOCK) {
            return 0;
        }
        return -1;
    }
    return n;
#else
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
#endif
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
                const uint64_t rem = target_ns - NowNanos();
                if (rem > 150'000ULL) {
                    std::this_thread::sleep_for(std::chrono::microseconds(50));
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
