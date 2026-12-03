#include "atw_reprojector.hpp"
#include "av1_decoder.hpp"
#include "quest_session.hpp"
#include "stream_protocol/protocol.hpp"
#include "stream_protocol/udp_transport.hpp"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <vector>

namespace {

int g_failures = 0;

void Check(bool cond, const char* expr, int line) {
    if (!cond) {
        std::cerr << "[FAIL] line " << line << ": " << expr << "\n";
        g_failures++;
    }
}

void CheckNear(float actual, float expected, float eps, const char* label, int line) {
    if (std::fabs(actual - expected) > eps) {
        std::cerr << "[FAIL] line " << line << ": " << label << " actual=" << actual
                  << " expected=" << expected << " (eps=" << eps << ")\n";
        g_failures++;
    }
}

#define EXPECT_TRUE(x) Check((x), #x, __LINE__)
#define EXPECT_NEAR(a, e, eps) CheckNear((a), (e), (eps), #a, __LINE__)

void TestAtwRingBufferAnd15DegYaw() {
    using namespace primevr;
    using namespace primevr::quest;

    AtwReprojector atw(4); // Small capacity to test wrap-around eviction.

    const Quat q0 = Quat::Identity();
    const Quat q1 = Quat::FromAxisAngle({0.0f, 1.0f, 0.0f}, 10.0f * kDegToRad);
    const Quat q2 = Quat::FromAxisAngle({0.0f, 1.0f, 0.0f}, 20.0f * kDegToRad);
    const Quat q3 = Quat::FromAxisAngle({0.0f, 1.0f, 0.0f}, 30.0f * kDegToRad);
    const Quat q4 = Quat::FromAxisAngle({0.0f, 1.0f, 0.0f}, 40.0f * kDegToRad);

    atw.RecordPose(10, q0, {0.0f, 1.6f, 0.0f}, 1000);
    atw.RecordPose(11, q1, {0.0f, 1.6f, 0.0f}, 2000);
    atw.RecordPose(12, q2, {0.0f, 1.6f, 0.0f}, 3000);
    atw.RecordPose(13, q3, {0.0f, 1.6f, 0.0f}, 4000);
    EXPECT_TRUE(atw.StoredCount() == 4);
    EXPECT_TRUE(atw.FindPose(10).has_value());

    // Push 5th entry -> pose_id 10 should be evicted by ring wrap-around.
    atw.RecordPose(14, q4, {0.0f, 1.6f, 0.0f}, 5000);
    EXPECT_TRUE(atw.StoredCount() == 4);
    EXPECT_TRUE(!atw.FindPose(10).has_value());
    EXPECT_TRUE(atw.FindPose(14).has_value());

    // Missing pose_id must cleanly fall back to identity warp.
    const auto missing = atw.ComputeReprojection(999, q4);
    EXPECT_TRUE(!missing.pose_found);
    EXPECT_NEAR(missing.angular_delta_deg, 0.0f, 1e-4f);
    EXPECT_NEAR(missing.reprojection_matrix.At(0, 0), 1.0f, 1e-5f);
    EXPECT_NEAR(missing.reprojection_matrix.At(1, 1), 1.0f, 1e-5f);
    EXPECT_NEAR(missing.reprojection_matrix.At(2, 2), 1.0f, 1e-5f);

    // Exact 15-degree yaw delta test:
    // Rendered at pose_id 12 (20 deg yaw), latest head at 35 deg yaw -> +15 deg yaw delta.
    const Quat latest_35deg = Quat::FromAxisAngle({0.0f, 1.0f, 0.0f}, 35.0f * kDegToRad);
    const auto warp = atw.ComputeReprojection(12, latest_35deg);
    EXPECT_TRUE(warp.pose_found);
    EXPECT_TRUE(warp.rendered_pose_id == 12);
    EXPECT_NEAR(warp.angular_delta_deg, 15.0f, 1e-3f);

    const float rad15 = 15.0f * kDegToRad;
    const float c15 = std::cos(rad15);
    const float s15 = std::sin(rad15);

    // Column-major Y-axis rotation matrix:
    //   col 0 = ( cos, 0, -sin, 0)
    //   col 1 = (   0, 1,    0, 0)
    //   col 2 = ( sin, 0,  cos, 0)
    //   col 3 = (   0, 0,    0, 1)
    EXPECT_NEAR(warp.reprojection_matrix.At(0, 0), c15, 1e-5f);
    EXPECT_NEAR(warp.reprojection_matrix.At(0, 1), 0.0f, 1e-5f);
    EXPECT_NEAR(warp.reprojection_matrix.At(0, 2), -s15, 1e-5f);
    EXPECT_NEAR(warp.reprojection_matrix.At(1, 0), 0.0f, 1e-5f);
    EXPECT_NEAR(warp.reprojection_matrix.At(1, 1), 1.0f, 1e-5f);
    EXPECT_NEAR(warp.reprojection_matrix.At(1, 2), 0.0f, 1e-5f);
    EXPECT_NEAR(warp.reprojection_matrix.At(2, 0), s15, 1e-5f);
    EXPECT_NEAR(warp.reprojection_matrix.At(2, 1), 0.0f, 1e-5f);
    EXPECT_NEAR(warp.reprojection_matrix.At(2, 2), c15, 1e-5f);
    EXPECT_NEAR(warp.reprojection_matrix.At(3, 3), 1.0f, 1e-5f);

    // Verify matrix vector transform matches Quat::Rotate(v) on a non-trivial ray.
    const Vec3 forward_ray{0.25f, -0.15f, -1.0f};
    const Vec3 by_mat = TransformVec3(warp.reprojection_matrix, forward_ray);
    const Vec3 by_quat = warp.delta_q.Rotate(forward_ray);
    EXPECT_NEAR(by_mat.x, by_quat.x, 1e-5f);
    EXPECT_NEAR(by_mat.y, by_quat.y, 1e-5f);
    EXPECT_NEAR(by_mat.z, by_quat.z, 1e-5f);

    // Verify combined pitch+roll base pose rotated by an additional 15 deg yaw:
    // latest = delta_yaw_15 * rendered  =>  delta_q = latest * inv(rendered) == delta_yaw_15.
    const Quat base_pose =
        (Quat::FromAxisAngle({1.0f, 0.0f, 0.0f}, 25.0f * kDegToRad) *
         Quat::FromAxisAngle({0.0f, 0.0f, 1.0f}, -12.0f * kDegToRad))
            .Normalized();
    const Quat delta_yaw_15 = Quat::FromAxisAngle({0.0f, 1.0f, 0.0f}, 15.0f * kDegToRad);
    const Quat latest_combined = (delta_yaw_15 * base_pose).Normalized();
    atw.RecordPose(42, base_pose, {0.1f, 1.7f, -0.2f}, 6000);
    const auto combined_warp = atw.ComputeReprojection(42, latest_combined);
    EXPECT_TRUE(combined_warp.pose_found);
    EXPECT_NEAR(combined_warp.angular_delta_deg, 15.0f, 1e-3f);
    EXPECT_NEAR(combined_warp.reprojection_matrix.At(0, 0), c15, 1e-5f);
    EXPECT_NEAR(combined_warp.reprojection_matrix.At(2, 0), s15, 1e-5f);

    std::cout << "[PASS] TestAtwRingBufferAnd15DegYaw\n";
}

void TestAv1DecoderFallbackAndSubmit() {
    using namespace primevr::quest;
    using namespace primevr::stream;

    // 1. Default AV1 10-bit initialization on Quest 3.
    Av1Decoder av1;
    DecoderConfig cfg{};
    cfg.preferred_codec = VideoCodec::AV1;
    cfg.allow_hevc_fallback = true;
    EXPECT_TRUE(av1.Initialize(cfg, nullptr));
    EXPECT_TRUE(av1.IsInitialized());
    EXPECT_TRUE(av1.ActiveCodec() == VideoCodec::AV1);
    EXPECT_TRUE(std::strcmp(av1.ActiveMimeType(), "video/av01") == 0);

    // 2. Fallback to HEVC when AV1 hardware codec is unavailable.
    Av1Decoder fallback_dec;
    fallback_dec.SetHostStubAv1Supported(false);
    EXPECT_TRUE(fallback_dec.Initialize(cfg, nullptr));
    EXPECT_TRUE(fallback_dec.ActiveCodec() == VideoCodec::HEVC);
    EXPECT_TRUE(std::strcmp(fallback_dec.ActiveMimeType(), "video/hevc") == 0);

    // 3. Submit a reassembled frame and verify metadata propagation.
    ReassembledFrame frame{};
    frame.frame_id = 77;
    frame.pose_id = 555;
    frame.render_timestamp_ns = 123456789ULL;
    frame.codec = static_cast<uint8_t>(VideoCodec::AV1);
    frame.is_idr = true;
    frame.payload.assign(4096, 0xAB);

    const auto decoded = av1.SubmitFrame(frame, 200000000ULL);
    EXPECT_TRUE(decoded.has_value());
    EXPECT_TRUE(decoded->frame_id == 77);
    EXPECT_TRUE(decoded->pose_id == 555);
    EXPECT_TRUE(decoded->is_idr);
    EXPECT_TRUE(av1.Stats().frames_decoded == 1);
    EXPECT_TRUE(av1.Stats().bytes_decoded == 4096);

    std::cout << "[PASS] TestAv1DecoderFallbackAndSubmit\n";
}

void TestEndToEndQuestSessionPipeline() {
    using namespace primevr;
    using namespace primevr::quest;
    using namespace primevr::stream;

    QuestSessionConfig cfg{};
    cfg.host_ip = "127.0.0.1";
    cfg.host_port = 9944;
    cfg.decoder.preferred_codec = VideoCodec::AV1;
    cfg.decoder.ten_bit = true;

    QuestSession session(cfg);
    EXPECT_TRUE(session.InitializeDecoder(nullptr));

    // 1. PTP Clock Sync ping/pong verification.
    // Suppose host clock is +5,000,000 ns ahead of client clock, one-way link delay = 1,500,000 ns,
    // host processing time = 200,000 ns.
    const uint64_t t1 = 100'000'000ULL;
    const auto ping = session.BuildClockPingPacket(t1);
    EXPECT_TRUE(ping.header.magic == kProtocolMagic);
    EXPECT_TRUE(ping.header.version == kProtocolVersion);
    EXPECT_TRUE(ping.header.type == PacketType::ClockPing);
    EXPECT_TRUE(ping.client_send_ns == t1);

    ClockPongPacket pong{};
    pong.header.magic = kProtocolMagic;
    pong.header.version = kProtocolVersion;
    pong.header.type = PacketType::ClockPong;
    pong.header.sequence = 1;
    pong.client_send_ns = t1;
    pong.host_recv_ns = t1 + 5'000'000ULL + 1'500'000ULL; // t2
    pong.host_send_ns = pong.host_recv_ns + 200'000ULL;   // t3
    const uint64_t t4 = t1 + 3'000'000ULL + 200'000ULL;   // 3.0 ms wire RTT + 0.2 ms host proc

    std::vector<uint8_t> pong_bytes(sizeof(pong));
    std::memcpy(pong_bytes.data(), &pong, sizeof(pong));
    session.HandleIncomingPacket(pong_bytes.data(), pong_bytes.size(), t4);

    EXPECT_TRUE(session.ClockSync().valid);
    EXPECT_TRUE(session.ClockSync().offset_ns == 5'000'000LL);
    EXPECT_TRUE(session.ClockSync().rtt_ns == 3'000'000ULL);
    EXPECT_TRUE(session.Stats().clock_pongs_received == 1);

    // 2. Serialize high-frequency PoseTelemetryPackets (pose_id = 100, 101, 102).
    const Quat rendered_q101 = Quat::FromAxisAngle({0.0f, 1.0f, 0.0f}, 10.0f * kDegToRad);
    for (uint64_t pid = 100; pid <= 102; ++pid) {
        PoseTelemetrySample sample{};
        sample.pose_id = pid;
        sample.client_time_ns = 200'000'000ULL + pid * 1'000'000ULL;
        sample.predicted_display_time_ns = sample.client_time_ns + 11'000'000ULL;
        sample.head.valid = true;
        sample.head.position = {0.0f, 1.65f, 0.0f};
        sample.head.orientation = (pid == 101)
                                      ? rendered_q101
                                      : Quat::FromAxisAngle({0.0f, 1.0f, 0.0f},
                                                            static_cast<float>(pid - 100) * 5.0f *
                                                                kDegToRad);
        sample.right_hand.valid = true;
        sample.right_hand.position = {0.25f, 1.30f, -0.40f};
        sample.ipd_meters = 0.065f;
        sample.controls.trigger_right = 0.85f;
        sample.controls.buttons_mask = 0x00000003u;

        const auto pkt = session.BuildPoseTelemetryPacket(sample);
        EXPECT_TRUE(pkt.header.magic == kProtocolMagic);
        EXPECT_TRUE(pkt.header.version == kProtocolVersion);
        EXPECT_TRUE(pkt.header.type == PacketType::PoseTelemetry);
        EXPECT_TRUE(pkt.pose_id == pid);
        EXPECT_TRUE(pkt.head.valid == 1);
        EXPECT_NEAR(pkt.ipd_meters, 0.065f, 1e-6f);
        EXPECT_NEAR(pkt.trigger_right, 0.85f, 1e-6f);
    }
    EXPECT_TRUE(session.Stats().telemetry_packets_built == 3);

    // 3. Fragment an encoded AV1 stereo frame rendered at pose_id = 101 using PVR1 protocol,
    //    then deliver fragments out-of-order to QuestSession.
    std::vector<uint8_t> encoded_av1(5200);
    for (size_t i = 0; i < encoded_av1.size(); ++i) {
        encoded_av1[i] = static_cast<uint8_t>((i * 37 + 13) & 0xFF);
    }

    uint32_t host_seq = 10;
    auto fragments = FragmentVideoFrame(/*frame_id=*/42,
                                        /*pose_id=*/101,
                                        /*render_timestamp_ns=*/305'000'000ULL,
                                        /*codec=*/static_cast<uint8_t>(VideoCodec::AV1),
                                        /*is_idr=*/true,
                                        encoded_av1.data(),
                                        encoded_av1.size(),
                                        host_seq);
    EXPECT_TRUE(fragments.size() >= 4);

    // Deliver in reverse order to verify out-of-order reassembly.
    std::optional<DecodedFrameInfo> decoded;
    for (size_t i = fragments.size(); i > 0; --i) {
        const auto& frag = fragments[i - 1];
        auto res = session.HandleIncomingPacket(frag.data(), frag.size(), 310'000'000ULL);
        if (i > 1) {
            EXPECT_TRUE(!res.has_value());
        } else {
            decoded = res;
        }
    }

    EXPECT_TRUE(decoded.has_value());
    EXPECT_TRUE(decoded->frame_id == 42);
    EXPECT_TRUE(decoded->pose_id == 101);
    EXPECT_TRUE(decoded->codec == VideoCodec::AV1);
    EXPECT_TRUE(decoded->is_idr);
    EXPECT_TRUE(session.Stats().video_fragments_received == fragments.size());
    EXPECT_TRUE(session.Stats().video_frames_reassembled == 1);
    EXPECT_TRUE(session.Stats().video_frames_decoded == 1);

    // 4. Head has turned +15 deg yaw since pose_id 101 (10 deg -> 25 deg yaw).
    //    Verify QuestSession::ComputeLatestAtwWarp matches pose_id 101 and produces exact 15 deg ATW.
    const Quat latest_head = Quat::FromAxisAngle({0.0f, 1.0f, 0.0f}, 25.0f * kDegToRad);
    const auto warp = session.ComputeLatestAtwWarp(latest_head);
    EXPECT_TRUE(warp.has_value());
    EXPECT_TRUE(warp->pose_found);
    EXPECT_TRUE(warp->rendered_pose_id == 101);
    EXPECT_NEAR(warp->angular_delta_deg, 15.0f, 1e-3f);
    EXPECT_NEAR(warp->reprojection_matrix.At(0, 0), std::cos(15.0f * kDegToRad), 1e-5f);
    EXPECT_NEAR(warp->reprojection_matrix.At(2, 0), std::sin(15.0f * kDegToRad), 1e-5f);

    // 5. Haptic pulse dispatch check.
    bool haptic_received = false;
    session.SetHapticCallback([&](const HapticPulsePacket& h) {
        haptic_received = (h.hand == 1 && h.duration_us == 25000u);
    });
    HapticPulsePacket haptic{};
    haptic.header.magic = kProtocolMagic;
    haptic.header.version = kProtocolVersion;
    haptic.header.type = PacketType::HapticPulse;
    haptic.hand = 1;
    haptic.amplitude = 0.7f;
    haptic.frequency_hz = 160.0f;
    haptic.duration_us = 25000u;
    std::vector<uint8_t> haptic_bytes(sizeof(haptic));
    std::memcpy(haptic_bytes.data(), &haptic, sizeof(haptic));
    session.HandleIncomingPacket(haptic_bytes.data(), haptic_bytes.size(), 312'000'000ULL);
    EXPECT_TRUE(haptic_received);
    EXPECT_TRUE(session.Stats().haptic_pulses_received == 1);

    std::cout << "[PASS] TestEndToEndQuestSessionPipeline\n";
}

} // namespace

int main() {
    TestAtwRingBufferAnd15DegYaw();
    TestAv1DecoderFallbackAndSubmit();
    TestEndToEndQuestSessionPipeline();

    if (g_failures == 0) {
        std::cout << "ALL QUEST CLIENT TESTS PASSED (0 failures)\n";
        return 0;
    }
    std::cerr << "QUEST CLIENT TESTS FAILED (" << g_failures << " failures)\n";
    return 1;
}
