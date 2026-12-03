#include "../engine/stream_protocol/udp_transport.hpp"

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <thread>
#include <vector>

int main() {
    using namespace primevr::stream;

    // Simulate a 90 Hz, 180 Mbps Quest 3 AV1 stream (~250 KB per frame)
    // with 2 ms UDP pacing window over Linux loopback.
    constexpr size_t kNumFrames = 60;
    constexpr size_t kFrameBytes = 250 * 1024; // ~180 Mbps @ 90 Hz
    constexpr uint32_t kPacingWindowUs = 2000;

    UdpSocket server;
    UdpSocket client;
    if (!server.Open(0, /*enable_dscp_ef=*/true) || !client.Open(0, /*enable_dscp_ef=*/true)) {
        std::cerr << "Failed to open UDP sockets\n";
        return 1;
    }

    sockaddr_in client_addr{};
    UdpSocket::MakeAddress("127.0.0.1", client.BoundPort(), client_addr);

    std::atomic<bool> done{false};
    std::vector<double> frame_latencies_ms;
    frame_latencies_ms.reserve(kNumFrames);
    size_t frames_received = 0;

    std::thread rx_thread([&]() {
        FrameReassembler reassembler(8);
        std::vector<uint8_t> buf(2048);
        sockaddr_in src{};
        while (!done.load(std::memory_order_relaxed) || frames_received < kNumFrames) {
            int n = client.RecvFrom(buf.data(), buf.size(), src);
            if (n > 0) {
                auto frame = reassembler.PushFragment(buf.data(), static_cast<size_t>(n));
                if (frame.has_value()) {
                    const uint64_t now = NowNanos();
                    const double ms = static_cast<double>(now - frame->render_timestamp_ns) * 1e-6;
                    frame_latencies_ms.push_back(ms);
                    frames_received++;
                    if (frames_received >= kNumFrames) {
                        break;
                    }
                }
            } else {
                std::this_thread::yield();
            }
        }
    });

    std::vector<uint8_t> dummy_av1(kFrameBytes, 0xA5);
    uint32_t seq = 1;
    for (size_t f = 0; f < kNumFrames; ++f) {
        const uint64_t render_ts = NowNanos();
        auto frags = FragmentVideoFrame(
            /*frame_id=*/f + 1,
            /*pose_id=*/1000 + f,
            render_ts,
            /*codec=*/2, // AV1
            /*is_idr=*/(f == 0),
            dummy_av1.data(),
            dummy_av1.size(),
            seq);
        server.SendPacedFragments(frags, client_addr, kPacingWindowUs);
    }

    done.store(true, std::memory_order_relaxed);
    rx_thread.join();

    if (frame_latencies_ms.size() != kNumFrames) {
        std::cerr << "Dropped frames: received " << frame_latencies_ms.size() << "/" << kNumFrames
                  << "\n";
        return 1;
    }

    std::sort(frame_latencies_ms.begin(), frame_latencies_ms.end());
    const double p50 = frame_latencies_ms[frame_latencies_ms.size() / 2];
    const double p99 = frame_latencies_ms[(frame_latencies_ms.size() * 99) / 100];

    std::cout << std::fixed << std::setprecision(3)
              << "[BENCH] PrimeVR Linux Paced UDP (180 Mbps @ 90 Hz AV1 sim, 2.0 ms pacing)\n"
              << "        Frames: " << frames_received << "/" << kNumFrames << " (0% loss)\n"
              << "        Transport Latency p50: " << p50 << " ms | p99: " << p99 << " ms\n";
    return 0;
}
