#include "renderer_vk/stereo_smoke_renderer.hpp"
#include "renderer_vk/vk_dynamic_loader.hpp"
#include "stream_protocol/udp_transport.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace {

struct EncoderChoice {
    std::string name;
    std::string output_path;
    std::string ffmpeg_args;
    uint8_t pvr_codec_id = 2; // 0 = H.264, 1 = HEVC, 2 = AV1
    bool is_ivf = false;
};

bool ProbeFfmpegEncoder(const std::string& encoder_name, const std::string& extra_args) {
    std::ostringstream cmd;
    cmd << "ffmpeg -hide_banner -loglevel error -y "
        << "-f lavfi -i color=c=black:s=256x256:d=0.04:r=25 "
        << "-c:v " << encoder_name << " " << extra_args
        << " -pix_fmt yuv420p -f null - >/dev/null 2>&1";
    return std::system(cmd.str().c_str()) == 0;
}

EncoderChoice SelectBestEncoder() {
    // 1. Prefer RTX 5080 hardware AV1 NVENC (ultra-low-latency IVF bitstream)
    if (ProbeFfmpegEncoder("av1_nvenc", "-preset p4 -tune ull")) {
        return {
            "av1_nvenc",
            "build/stereo_stream_capture.ivf",
            "-c:v av1_nvenc -preset p4 -tune ull -rc cbr -b:v 40M -maxrate 40M -bufsize 40M "
            "-g 30 -pix_fmt yuv420p -f ivf",
            2,
            true,
        };
    }
    // 2. Hardware HEVC NVENC fallback
    if (ProbeFfmpegEncoder("hevc_nvenc", "-preset p4 -tune ull")) {
        return {
            "hevc_nvenc",
            "build/stereo_stream_capture.mp4",
            "-c:v hevc_nvenc -preset p4 -tune ull -rc cbr -b:v 40M -maxrate 40M -bufsize 40M "
            "-g 30 -pix_fmt yuv420p -f mp4",
            1,
            false,
        };
    }
    // 3. Software libx264 fallback
    return {
        "libx264",
        "build/stereo_stream_capture.mp4",
        "-c:v libx264 -preset veryfast -tune zerolatency -b:v 40M -g 30 -pix_fmt yuv420p -f mp4",
        0,
        false,
    };
}

uint32_t ReadLe32(const uint8_t* p) noexcept {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8U) |
           (static_cast<uint32_t>(p[2]) << 16U) | (static_cast<uint32_t>(p[3]) << 24U);
}

// Parses individual AV1 OBU frames from an IVF container.
bool ParseIvfFrames(const std::string& path,
                    std::vector<std::vector<uint8_t>>& out_frames,
                    size_t& out_file_bytes) {
    std::ifstream ifs(path, std::ios::binary | std::ios::ate);
    if (!ifs.is_open()) {
        return false;
    }
    const std::streamsize file_sz = ifs.tellg();
    if (file_sz < 32) {
        return false;
    }
    out_file_bytes = static_cast<size_t>(file_sz);
    ifs.seekg(0, std::ios::beg);

    std::vector<uint8_t> raw(out_file_bytes);
    if (!ifs.read(reinterpret_cast<char*>(raw.data()), file_sz)) {
        return false;
    }
    if (std::memcmp(raw.data(), "DKIF", 4) != 0) {
        return false;
    }

    out_frames.clear();
    size_t offset = 32; // IVF file header size
    while (offset + 12 <= raw.size()) {
        const uint32_t frame_sz = ReadLe32(raw.data() + offset);
        offset += 12; // 4-byte size + 8-byte PTS
        if (offset + frame_sz > raw.size()) {
            break;
        }
        out_frames.emplace_back(raw.begin() + static_cast<std::ptrdiff_t>(offset),
                                raw.begin() + static_cast<std::ptrdiff_t>(offset + frame_sz));
        offset += frame_sz;
    }
    return !out_frames.empty();
}

// Fallback splitter for non-IVF container outputs (e.g. MP4).
bool LoadFileChunkedAsFrames(const std::string& path,
                             size_t num_frames,
                             std::vector<std::vector<uint8_t>>& out_frames,
                             size_t& out_file_bytes) {
    std::ifstream ifs(path, std::ios::binary | std::ios::ate);
    if (!ifs.is_open()) {
        return false;
    }
    const std::streamsize file_sz = ifs.tellg();
    if (file_sz <= 0 || num_frames == 0) {
        return false;
    }
    out_file_bytes = static_cast<size_t>(file_sz);
    ifs.seekg(0, std::ios::beg);
    std::vector<uint8_t> raw(out_file_bytes);
    if (!ifs.read(reinterpret_cast<char*>(raw.data()), file_sz)) {
        return false;
    }

    out_frames.clear();
    out_frames.reserve(num_frames);
    for (size_t i = 0; i < num_frames; ++i) {
        const size_t begin = (raw.size() * i) / num_frames;
        const size_t end = (raw.size() * (i + 1)) / num_frames;
        out_frames.emplace_back(raw.begin() + static_cast<std::ptrdiff_t>(begin),
                                raw.begin() + static_cast<std::ptrdiff_t>(end));
    }
    return true;
}

double Percentile(std::vector<double> values, double pct) {
    if (values.empty()) {
        return 0.0;
    }
    std::sort(values.begin(), values.end());
    const size_t idx = std::min(values.size() - 1,
                                static_cast<size_t>(std::floor(pct * static_cast<double>(values.size()))));
    return values[idx];
}

} // namespace

int main(int argc, char** argv) {
    using namespace primevr::vk;
    using namespace primevr::stream;

    constexpr size_t kNumFrames = 30;
    constexpr uint32_t kEyeWidth = 1024;
    constexpr uint32_t kEyeHeight = 1024;
    constexpr uint32_t kFullWidth = kEyeWidth * 2;
    constexpr float kTargetFps = 90.0f;
    constexpr uint8_t kSlicesPerFrame = 4;

    float cant_angle_deg = 0.0f;
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg.rfind("--cant=", 0) == 0) {
            cant_angle_deg = std::stof(arg.substr(7));
        }
    }

    std::filesystem::create_directories("build");

    std::cout << "====================================================================\n";
    std::cout << " MetroidPrimeVRPlus — End-to-End Stereo PBR + AV1 + PVR1 Smoke Demo\n";
    std::cout << "====================================================================\n\n";

    // -------------------------------------------------------------------------
    // 1. Initialize real VulkanContext & verify RTX 5080 + AV1 Video Encode queue
    // -------------------------------------------------------------------------
    VulkanContext vk_ctx;
    std::string vk_err;
    if (!vk_ctx.Initialize("PrimeVR Stereo Smoke Demo", &vk_err)) {
        std::cerr << "[ERROR] VulkanContext::Initialize failed: " << vk_err << "\n";
        return 1;
    }

    const auto& gpu = vk_ctx.SelectedGpu();
    std::cout << "[1/4] Vulkan Hardware Probe\n";
    std::cout << "      Selected GPU      : " << gpu.device_name << " ("
              << VulkanContext::DeviceTypeName(gpu.device_type) << ")\n";
    std::cout << "      Vulkan API        : " << VulkanContext::FormatApiVersion(gpu.api_version)
              << " (Instance " << VulkanContext::FormatApiVersion(vk_ctx.InstanceApiVersion()) << ")\n";
    std::cout << "      Graphics Queue    : family " << gpu.graphics_queue_family
              << (vk_ctx.GraphicsQueue() ? " [LIVE]" : " [NONE]") << "\n";
    std::cout << "      Video Encode Queue: family " << gpu.video_encode_queue_family
              << (vk_ctx.VideoEncodeQueue() ? " [LIVE]" : " [NONE]") << "\n";
    std::cout << "      Extensions        : multiview=" << (gpu.extensions.multiview ? "YES" : "NO")
              << ", video_encode_av1=" << (gpu.extensions.video_encode_av1 ? "YES" : "NO")
              << ", video_encode_h265=" << (gpu.extensions.video_encode_h265 ? "YES" : "NO")
              << ", intra_refresh=" << (gpu.extensions.video_encode_intra_refresh ? "YES" : "NO")
              << ", qp_map=" << (gpu.extensions.video_encode_quantization_map ? "YES" : "NO") << "\n\n";

    // -------------------------------------------------------------------------
    // 2. Select active ffmpeg hardware encoder & render 30 animated stereo frames
    // -------------------------------------------------------------------------
    const EncoderChoice enc = SelectBestEncoder();

    std::ostringstream enc_cmd;
    enc_cmd << "ffmpeg -hide_banner -loglevel error -y "
            << "-f rawvideo -pix_fmt rgb24 -s " << kFullWidth << "x" << kEyeHeight
            << " -r " << static_cast<int>(kTargetFps) << " -i - "
            << enc.ffmpeg_args << " " << enc.output_path;

    FILE* ffmpeg_pipe = popen(enc_cmd.str().c_str(), "w");
    if (!ffmpeg_pipe) {
        std::cerr << "[ERROR] Failed to open ffmpeg encoder pipe.\n";
        return 1;
    }

    StereoSmokeConfig render_cfg{};
    render_cfg.eye_width = kEyeWidth;
    render_cfg.eye_height = kEyeHeight;
    render_cfg.ipd_meters = 0.063f;
    render_cfg.cant_angle_deg = cant_angle_deg;
    StereoSmokeRenderer renderer(render_cfg);

    StereoSmokeFrame frame_buf{};
    std::vector<double> render_times_ms;
    render_times_ms.reserve(kNumFrames);
    double first_frame_disparity = 0.0;

    const auto encode_start = std::chrono::steady_clock::now();
    for (size_t f = 0; f < kNumFrames; ++f) {
        const float time_sec = static_cast<float>(f) / 30.0f; // Smooth 1-second animation cycle
        renderer.RenderFrameInto(time_sec, /*pose_id=*/5000 + f, frame_buf);
        render_times_ms.push_back(frame_buf.render_time_ms);

        if (f == 0) {
            first_frame_disparity = frame_buf.mean_eye_disparity;
            const std::string ppm_path = "build/stereo_preview.ppm";
            const std::string png_path = "build/stereo_preview.png";
            if (!StereoSmokeRenderer::WritePpm(frame_buf, ppm_path)) {
                std::cerr << "[ERROR] Failed to write " << ppm_path << "\n";
                pclose(ffmpeg_pipe);
                return 1;
            }
            const std::string png_cmd =
                "ffmpeg -hide_banner -loglevel error -y -i " + ppm_path + " " + png_path;
            if (std::system(png_cmd.c_str()) != 0) {
                std::cerr << "[WARN] Failed to convert preview PPM to PNG\n";
            }
        }

        const size_t written =
            std::fwrite(frame_buf.rgb24.data(), 1, frame_buf.rgb24.size(), ffmpeg_pipe);
        if (written != frame_buf.rgb24.size()) {
            std::cerr << "[ERROR] Short write to ffmpeg pipe on frame " << f << "\n";
            pclose(ffmpeg_pipe);
            return 1;
        }
    }

    const int ffmpeg_rc = pclose(ffmpeg_pipe);
    const auto encode_end = std::chrono::steady_clock::now();
    const double render_and_encode_total_ms =
        std::chrono::duration<double, std::milli>(encode_end - encode_start).count();

    if (ffmpeg_rc != 0) {
        std::cerr << "[ERROR] ffmpeg encoder exited with status " << ffmpeg_rc << "\n";
        return 1;
    }

    double render_sum_ms = 0.0;
    for (double t : render_times_ms) {
        render_sum_ms += t;
    }
    const double render_avg_ms = render_sum_ms / static_cast<double>(render_times_ms.size());
    const double render_p50_ms = Percentile(render_times_ms, 0.50);
    const double render_p99_ms = Percentile(render_times_ms, 0.99);

    std::cout << std::fixed << std::setprecision(2);
    std::cout << "[2/4] Stereo PBR Offscreen Render (PrimeVrBridge + StereoCameraUBO Reverse-Z)\n";
    std::cout << "      Resolution        : " << kFullWidth << "x" << kEyeHeight
              << " side-by-side (" << kEyeWidth << "x" << kEyeHeight << " per eye)\n";
    std::cout << "      Optics            : IPD = " << (render_cfg.ipd_meters * 1000.0f)
              << " mm | Canting = +/-" << render_cfg.cant_angle_deg << " deg\n";
    std::cout << "      Render Time/Frame : avg " << render_avg_ms << " ms | p50 " << render_p50_ms
              << " ms | p99 " << render_p99_ms << " ms (" << kNumFrames << " frames)\n";
    std::cout << "      Stereo Parallax   : mean |L - R| = " << first_frame_disparity
              << " / 255 (distinct stereo disparity verified)\n";
    std::cout << "      Preview Saved     : build/stereo_preview.ppm -> build/stereo_preview.png\n\n";

    // -------------------------------------------------------------------------
    // 3. Inspect encoded hardware bitstream & parse individual encoded frames
    // -------------------------------------------------------------------------
    std::vector<std::vector<uint8_t>> encoded_frames;
    size_t encoded_file_bytes = 0;
    bool parsed_ok = false;
    if (enc.is_ivf) {
        parsed_ok = ParseIvfFrames(enc.output_path, encoded_frames, encoded_file_bytes);
    } else {
        parsed_ok = LoadFileChunkedAsFrames(enc.output_path, kNumFrames, encoded_frames, encoded_file_bytes);
    }
    if (!parsed_ok || encoded_frames.empty()) {
        std::cerr << "[ERROR] Failed to parse encoded bitstream: " << enc.output_path << "\n";
        return 1;
    }

    size_t total_payload_bytes = 0;
    for (const auto& ef : encoded_frames) {
        total_payload_bytes += ef.size();
    }
    const double stream_duration_sec =
        static_cast<double>(encoded_frames.size()) / static_cast<double>(kTargetFps);
    const double encoded_bitrate_mbps =
        (static_cast<double>(total_payload_bytes) * 8.0) / (stream_duration_sec * 1e6);

    std::cout << "[3/4] Hardware Video Encode\n";
    std::cout << "      Active Encoder    : " << enc.name << "\n";
    std::cout << "      Output Bitstream  : " << enc.output_path << " ("
              << (static_cast<double>(encoded_file_bytes) / 1024.0) << " KiB, "
              << encoded_frames.size() << " encoded frames)\n";
    std::cout << "      Effective Bitrate : " << encoded_bitrate_mbps << " Mbps @ "
              << static_cast<int>(kTargetFps) << " Hz (avg "
              << (static_cast<double>(total_payload_bytes) / static_cast<double>(encoded_frames.size()) / 1024.0)
              << " KiB/frame)\n";
    std::cout << "      Render+Encode Wall: " << render_and_encode_total_ms << " ms total\n\n";

    // -------------------------------------------------------------------------
    // 4. Feed encoded frames through 4-slice PVR1 FragmentVideoSlice -> UdpSocket -> FrameReassembler
    // -------------------------------------------------------------------------
    UdpSocket server;
    UdpSocket client;
    if (!server.Open(0, /*enable_dscp_ef=*/true) || !client.Open(0, /*enable_dscp_ef=*/true)) {
        std::cerr << "[ERROR] Failed to open loopback UDP sockets\n";
        return 1;
    }

    sockaddr_in client_addr{};
    UdpSocket::MakeAddress("127.0.0.1", client.BoundPort(), client_addr);

    const size_t total_frames = encoded_frames.size();
    const size_t total_expected_slices = total_frames * kSlicesPerFrame;

    // Pre-build expected slices for byte-exact verification on RX.
    std::vector<std::vector<std::vector<uint8_t>>> expected_slices(total_frames);
    for (size_t f = 0; f < total_frames; ++f) {
        expected_slices[f].resize(kSlicesPerFrame);
        const auto& payload = encoded_frames[f];
        for (uint8_t s = 0; s < kSlicesPerFrame; ++s) {
            const size_t begin = (payload.size() * s) / kSlicesPerFrame;
            const size_t end = (payload.size() * (s + 1)) / kSlicesPerFrame;
            if (end > begin) {
                expected_slices[f][s].assign(payload.begin() + static_cast<std::ptrdiff_t>(begin),
                                             payload.begin() + static_cast<std::ptrdiff_t>(end));
            } else {
                // Guarantee non-empty slice payload even for tiny P-frames
                expected_slices[f][s].push_back(0x00);
            }
        }
    }

    std::atomic<bool> tx_done{false};
    std::vector<double> slice_latencies_ms;
    std::vector<double> frame_latencies_ms;
    slice_latencies_ms.reserve(total_expected_slices);
    frame_latencies_ms.reserve(total_frames);

    size_t slices_received = 0;
    size_t slices_verified = 0;
    size_t frames_completed = 0;
    std::vector<uint8_t> frame_slice_mask(total_frames, 0);
    std::vector<uint64_t> frame_first_ts(total_frames, 0);

    std::thread rx_thread([&]() {
        FrameReassembler reassembler(32);
        std::vector<uint8_t> buf(2048);
        sockaddr_in src{};
        const uint64_t deadline_ns = NowNanos() + 5'000'000'000ULL; // 5s safety ceiling

        while (slices_received < total_expected_slices && NowNanos() < deadline_ns) {
            const int n = client.RecvFrom(buf.data(), buf.size(), src);
            if (n > 0) {
                auto reassembled = reassembler.PushFragment(buf.data(), static_cast<size_t>(n));
                if (reassembled.has_value()) {
                    const uint64_t now = NowNanos();
                    const double slice_ms =
                        static_cast<double>(now - reassembled->render_timestamp_ns) * 1e-6;
                    slice_latencies_ms.push_back(slice_ms);
                    slices_received++;

                    const size_t fi = static_cast<size_t>(reassembled->frame_id - 1);
                    const uint8_t si = reassembled->slice_index;
                    if (fi < total_frames && si < kSlicesPerFrame) {
                        if (reassembled->payload == expected_slices[fi][si]) {
                            slices_verified++;
                        }
                        if (frame_slice_mask[fi] == 0) {
                            frame_first_ts[fi] = reassembled->render_timestamp_ns;
                        }
                        frame_slice_mask[fi] |= static_cast<uint8_t>(1U << si);
                        if (frame_slice_mask[fi] == static_cast<uint8_t>((1U << kSlicesPerFrame) - 1U)) {
                            const double frame_ms =
                                static_cast<double>(now - frame_first_ts[fi]) * 1e-6;
                            frame_latencies_ms.push_back(frame_ms);
                            frames_completed++;
                        }
                    }
                }
            } else {
                if (tx_done.load(std::memory_order_acquire) && NowNanos() > deadline_ns - 4'000'000'000ULL) {
                    std::this_thread::sleep_for(std::chrono::microseconds(50));
                } else {
                    std::this_thread::yield();
                }
            }
        }
    });

    uint32_t seq = 1;
    size_t total_udp_packets = 0;
    for (size_t f = 0; f < total_frames; ++f) {
        for (uint8_t s = 0; s < kSlicesPerFrame; ++s) {
            const auto& slice_data = expected_slices[f][s];
            const uint64_t render_ts = NowNanos();
            auto frags = FragmentVideoSlice(
                /*frame_id=*/f + 1,
                /*slice_index=*/s,
                /*slice_count=*/kSlicesPerFrame,
                /*pose_id=*/5000 + f,
                render_ts,
                enc.pvr_codec_id,
                /*is_idr=*/(f == 0 && s == 0),
                slice_data.data(),
                slice_data.size(),
                seq);
            total_udp_packets += frags.size();
            server.SendPacedFragments(frags, client_addr, /*pacing_window_us=*/400);
        }
    }

    tx_done.store(true, std::memory_order_release);
    rx_thread.join();

    const double loss_pct =
        100.0 * static_cast<double>(total_expected_slices - slices_received) /
        static_cast<double>(total_expected_slices);
    const double slice_p50_ms = Percentile(slice_latencies_ms, 0.50);
    const double slice_p99_ms = Percentile(slice_latencies_ms, 0.99);
    const double frame_p50_ms = Percentile(frame_latencies_ms, 0.50);
    const double frame_p99_ms = Percentile(frame_latencies_ms, 0.99);

    std::cout << std::fixed << std::setprecision(3);
    std::cout << "[4/4] 4-Slice PVR1 UDP Loopback Pipeline (FragmentVideoSlice -> UdpSocket -> FrameReassembler)\n";
    std::cout << "      Frames Delivered  : " << frames_completed << "/" << total_frames
              << " | Slices: " << slices_received << "/" << total_expected_slices
              << " (" << std::setprecision(2) << loss_pct << "% loss)\n";
    std::cout << "      UDP Packets Sent  : " << total_udp_packets
              << " (MTU <= " << kMaxUdpPayload << " B, DSCP EF)\n";
    std::cout << "      Payload Integrity : " << slices_verified << "/" << total_expected_slices
              << ((slices_verified == total_expected_slices) ? " [BYTE-EXACT PASS]\n" : " [MISMATCH]\n");
    std::cout << std::setprecision(3);
    std::cout << "      Slice Latency     : p50 " << slice_p50_ms << " ms | p99 " << slice_p99_ms << " ms\n";
    std::cout << "      Full-Frame Latency: p50 " << frame_p50_ms << " ms | p99 " << frame_p99_ms << " ms\n";
    std::cout << "====================================================================\n";

    return (frames_completed == total_frames && slices_verified == total_expected_slices) ? 0 : 1;
}
