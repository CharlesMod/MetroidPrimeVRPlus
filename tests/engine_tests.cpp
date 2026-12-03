#include "../engine/hd_assets/material_registry.hpp"
#include "../engine/stream_protocol/protocol.hpp"
#include "../engine/vr_core/pose_predictor.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <vector>

namespace {

bool Near(float a, float b, float eps = 1e-4f) { return std::fabs(a - b) <= eps; }

void TestCoordinateConversion() {
    using namespace primevr;
    const Vec3 vr_forward{0.0f, 0.0f, -1.0f};
    const Vec3 vr_up{0.0f, 1.0f, 0.0f};
    const Vec3 vr_right{1.0f, 0.0f, 0.0f};

    const Vec3 prime_fwd = VrToPrimeVec(vr_forward);
    const Vec3 prime_up = VrToPrimeVec(vr_up);
    const Vec3 prime_right = VrToPrimeVec(vr_right);

    assert(Near(prime_fwd.x, 0.0f) && Near(prime_fwd.y, 1.0f) && Near(prime_fwd.z, 0.0f));
    assert(Near(prime_up.x, 0.0f) && Near(prime_up.y, 0.0f) && Near(prime_up.z, 1.0f));
    assert(Near(prime_right.x, 1.0f) && Near(prime_right.y, 0.0f) && Near(prime_right.z, 0.0f));

    const Vec3 roundtrip = PrimeToVrVec(VrToPrimeVec({1.5f, -2.25f, 3.75f}));
    assert(Near(roundtrip.x, 1.5f) && Near(roundtrip.y, -2.25f) && Near(roundtrip.z, 3.75f));
}

void TestPosePredictionAndCannonSmoothing() {
    using namespace primevr;
    Pose6DoF p{};
    p.position = {1.0f, 1.6f, 0.0f};
    p.orientation = Quat::Identity();
    p.linear_velocity = {2.0f, 0.0f, -1.0f};
    p.angular_velocity = {0.0f, kPi, 0.0f}; // 180 deg/sec yaw
    p.timestamp_ns = 1'000'000'000ULL;
    p.pose_id = 42;
    p.valid = true;

    // Predict 20 ms forward
    const Pose6DoF pred = PredictPose(p, p.timestamp_ns + 20'000'000ULL);
    assert(Near(pred.position.x, 1.04f));
    assert(Near(pred.position.z, -0.02f));
    assert(pred.pose_id == 42);

    // Ensure clamping at 50 ms max horizon
    const Pose6DoF clamped = PredictPose(p, p.timestamp_ns + 500'000'000ULL, 0.050f);
    assert(Near(clamped.position.x, 1.10f));

    // Cannon smoother: smooth small motion, snap on tracking jump > 2m
    CannonSmoother smoother(0.24f, 2.0f);
    Pose6DoF c1 = p;
    smoother.Update(c1);
    Pose6DoF c2 = c1;
    c2.position.x += 0.10f;
    const Pose6DoF sm = smoother.Update(c2);
    assert(Near(sm.position.x, 1.076f));

    Pose6DoF glitch = c2;
    glitch.position.x += 5.0f;
    const Pose6DoF snapped = smoother.Update(glitch);
    assert(Near(snapped.position.x, glitch.position.x));
}

void TestStereoFrustumAndCulling() {
    using namespace primevr;
    const EyeFov left{-0.95f, 0.78f, 0.85f, -0.88f};
    const EyeFov right{-0.78f, 0.95f, 0.85f, -0.88f};

    const Mat4 proj = BuildReverseZAsymmetricProjection(left, 0.1f, 1000.0f);
    assert(proj.At(0, 0) > 0.0f);
    assert(proj.At(1, 1) < 0.0f); // Vulkan Y-flip
    assert(Near(proj.At(2, 3), -1.0f));

    const CullingTangents cull = ComputeCombinedCullingTangents(left, right, 1.05f);
    assert(cull.tan_half_width > std::tan(0.95f));
    assert(cull.tan_half_height > std::tan(0.88f));
}

void TestStreamPacketizerOutOfOrder() {
    using namespace primevr::stream;
    std::vector<uint8_t> encoded_frame(12000);
    for (size_t i = 0; i < encoded_frame.size(); ++i) {
        encoded_frame[i] = static_cast<uint8_t>((i * 31 + 7) & 0xFF);
    }

    uint32_t seq = 100;
    auto packets = FragmentVideoFrame(
        /*frame_id=*/77,
        /*pose_id=*/9991,
        /*render_timestamp_ns=*/123456789ULL,
        /*codec=*/2, // AV1
        /*is_idr=*/true,
        encoded_frame.data(),
        encoded_frame.size(),
        seq);

    assert(packets.size() >= 9);
    // Reverse arrival order to simulate UDP reordering
    std::reverse(packets.begin(), packets.end());

    FrameReassembler reassembler;
    std::optional<ReassembledFrame> result;
    for (const auto& pkt : packets) {
        auto done = reassembler.PushFragment(pkt.data(), pkt.size());
        if (done.has_value()) {
            result = std::move(done);
        }
    }

    assert(result.has_value());
    assert(result->frame_id == 77);
    assert(result->pose_id == 9991);
    assert(result->codec == 2);
    assert(result->is_idr);
    assert(result->payload == encoded_frame);
}

void TestHybridHdAndPbrRegistry() {
    using namespace primevr::assets;
    namespace fs = std::filesystem;

    const fs::path tmp_pack = fs::temp_directory_path() / "primevr_test_hd_pack";
    fs::remove_all(tmp_pack);
    fs::create_directories(tmp_pack / "dolphin");
    fs::create_directories(tmp_pack / "native_pbr");

    auto touch = [](const fs::path& p) {
        std::ofstream f(p);
        f << "stub";
    };

    // Dolphin-compatible pack with PBR normal + emissive extensions
    touch(tmp_pack / "dolphin" / "tex1_128x128_9a4f2c10e8b3d1a2_14.dds");
    touch(tmp_pack / "dolphin" / "tex1_128x128_9a4f2c10e8b3d1a2_14_normal.dds");
    touch(tmp_pack / "dolphin" / "tex1_128x128_9a4f2c10e8b3d1a2_14_emissive.png");

    // Native Retro TXTR asset ID PBR material bundle
    touch(tmp_pack / "native_pbr" / "0xDEADBEEF_albedo.ktx2");
    touch(tmp_pack / "native_pbr" / "0xDEADBEEF_normal.ktx2");
    touch(tmp_pack / "native_pbr" / "0xDEADBEEF_orm.ktx2");

    MaterialRegistry reg;
    const size_t count = reg.ScanDirectory(tmp_pack);
    assert(count == 6);
    assert(reg.DolphinMaterialCount() == 1);
    assert(reg.NativeMaterialCount() == 1);

    const auto* dolphin_mat = reg.FindByDolphinKey("tex1_128x128_9a4f2c10e8b3d1a2_14");
    assert(dolphin_mat != nullptr);
    assert(dolphin_mat->is_dolphin_pack);
    assert(dolphin_mat->HasPbrChannels());
    assert(!dolphin_mat->albedo_path.empty());
    assert(!dolphin_mat->normal_path.empty());
    assert(!dolphin_mat->emissive_path.empty());

    const auto* native_mat = reg.FindByAssetId(0xDEADBEEFu);
    assert(native_mat != nullptr);
    assert(!native_mat->is_dolphin_pack);
    assert(native_mat->HasPbrChannels());
    assert(!native_mat->orm_path.empty());

    fs::remove_all(tmp_pack);
}

} // namespace

int main() {
    TestCoordinateConversion();
    TestPosePredictionAndCannonSmoothing();
    TestStereoFrustumAndCulling();
    TestStreamPacketizerOutOfOrder();
    TestHybridHdAndPbrRegistry();
    std::cout << "[PASS] All PrimeVR Milestone 1 engine tests passed!\n";
    return 0;
}
