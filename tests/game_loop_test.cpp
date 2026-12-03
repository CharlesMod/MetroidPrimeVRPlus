#include "../engine/hmd_backends/direct_display_backend.hpp"
#include "../engine/hmd_backends/quest_stream_backend.hpp"
#include "../engine/prime_bridge/prime_game_loop.hpp"
#include "../engine/stream_protocol/udp_transport.hpp"

#include <cassert>
#include <cmath>
#include <cstring>
#include <iostream>
#include <vector>

namespace {

void TestFixed60HzSimAt120HzValveIndex() {
    using namespace primevr;
    using namespace primevr::bridge;
    using namespace primevr::hmd;

    DirectDisplayHmdBackend index_backend(MakeValveIndexProfile(120.0f));
    assert(index_backend.Initialize());

    assets::MaterialRegistry registry;
    PrimeGameLoop loop(index_backend, registry);

    std::vector<DrawPass> observed_passes;
    uint64_t now_ns = 1'000'000'000ULL;
    constexpr double kFrameDt = 1.0 / 120.0;
    constexpr uint64_t kFrameNs = 8'333'333ULL;

    GameLoopCallbacks cb{};
    cb.on_sim_tick = [](float fixed_dt, const HmdFrameState&, const ArmCannonOutput&) {
        assert(std::fabs(fixed_dt - (1.0f / 60.0f)) < 1e-5f);
    };
    cb.on_render_pass = [&](DrawPass pass, const RenderFrameContext& ctx, PrimeTxtrHook& txtr) {
        if (ctx.frame_index == 1) {
            observed_passes.push_back(pass);
        }
        // Exercise texture lookup during World pass
        if (pass == DrawPass::World) {
            const auto res = txtr.Resolve(0x12345678u);
            assert(res.tier == TextureOverrideTier::OriginalGc);
        }
    };

    // Run 120 frames at 120 Hz (1.0 second of gameplay)
    for (int i = 0; i < 120; ++i) {
        if (i == 60) {
            loop.SetMorphBallActive(true, {10.0f, 20.0f, 1.0f});
        }
        assert(loop.StepFrame(kFrameDt, now_ns, cb));
        now_ns += kFrameNs;
    }

    assert(loop.Stats().rendered_frames == 120);
    assert(loop.Stats().submitted_frames == 120);
    // 1.0 second at fixed 60 Hz sim = 59..60 ticks (float accumulation boundary)
    assert(loop.Stats().sim_ticks >= 59 && loop.Stats().sim_ticks <= 60);
    assert(observed_passes.size() == 3);
    assert(observed_passes[0] == DrawPass::World);
    assert(observed_passes[1] == DrawPass::Visor);
    assert(observed_passes[2] == DrawPass::Menu);
    assert(loop.TextureHook().Stats().hits > 100);

    std::cout << "[PASS] 120 Hz Valve Index game loop (120 frames / "
              << loop.Stats().sim_ticks << " fixed-60Hz sim ticks, World->Visor->Menu, MorphBall)\n";
}

void TestQuest3WirelessLoopbackGameLoop() {
    using namespace primevr;
    using namespace primevr::bridge;
    using namespace primevr::hmd;
    using namespace primevr::stream;

    QuestStreamHmdBackend quest_server(0, /*pacing_window_us=*/0);
    assert(quest_server.Initialize());

    UdpSocket mock_quest_sock;
    assert(mock_quest_sock.Open(0, false));
    sockaddr_in server_addr{};
    assert(UdpSocket::MakeAddress("127.0.0.1", quest_server.BoundPort(), server_addr));

    assets::MaterialRegistry registry;
    PrimeGameLoop loop(quest_server, registry);

    std::vector<uint8_t> fake_av1(4096, 0x5A);
    FrameReassembler quest_reassembler(4);
    uint64_t received_pose_id = 0;
    size_t received_frames = 0;

    GameLoopCallbacks cb{};
    cb.on_prepare_submission = [&](const RenderFrameContext&, StereoFrameSubmission& sub) {
        sub.encoded_payload = fake_av1.data();
        sub.encoded_bytes = fake_av1.size();
        sub.codec = 2;
    };

    for (uint64_t f = 1; f <= 10; ++f) {
        PoseTelemetryPacket tele{};
        tele.header.magic = kProtocolMagic;
        tele.header.version = kProtocolVersion;
        tele.header.type = PacketType::PoseTelemetry;
        tele.header.sequence = static_cast<uint32_t>(f);
        tele.pose_id = 5000 + f;
        tele.client_time_ns = f * 11'111'111ULL;
        tele.predicted_display_time_ns = tele.client_time_ns + 11'111'111ULL;
        tele.head.pos[1] = 1.65f;
        tele.head.quat[3] = 1.0f;
        tele.head.valid = 1;
        tele.left_eye_fov[0] = -0.94f;
        tele.left_eye_fov[1] = 0.78f;
        tele.left_eye_fov[2] = 0.84f;
        tele.left_eye_fov[3] = -0.88f;
        tele.right_eye_fov[0] = -0.78f;
        tele.right_eye_fov[1] = 0.94f;
        tele.right_eye_fov[2] = 0.84f;
        tele.right_eye_fov[3] = -0.88f;
        tele.ipd_meters = 0.063f;

        assert(mock_quest_sock.SendTo(&tele, sizeof(tele), server_addr));
        assert(loop.StepFrame(1.0 / 90.0, tele.client_time_ns, cb));

        uint8_t rx_buf[2048];
        sockaddr_in src{};
        for (int tries = 0; tries < 64; ++tries) {
            int n = mock_quest_sock.RecvFrom(rx_buf, sizeof(rx_buf), src);
            if (n <= 0) {
                break;
            }
            if (auto done = quest_reassembler.PushFragment(rx_buf, static_cast<size_t>(n))) {
                received_frames++;
                received_pose_id = done->pose_id;
                assert(done->payload == fake_av1);
            }
        }
    }

    assert(received_frames == 10);
    assert(received_pose_id == 5010);
    std::cout << "[PASS] 90 Hz Quest 3 wireless UDP game loop end-to-end (10/10 frames, pose_id="
              << received_pose_id << ")\n";
}

} // namespace

int main() {
    TestFixed60HzSimAt120HzValveIndex();
    TestQuest3WirelessLoopbackGameLoop();
    std::cout << "[PASS] All PrimeGameLoop end-to-end tests passed!\n";
    return 0;
}
