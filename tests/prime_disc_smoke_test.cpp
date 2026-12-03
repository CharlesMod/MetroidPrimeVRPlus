#include "../engine/hd_assets/material_registry.hpp"
#include "../engine/prime_bridge/ciso_reader.hpp"
#include "../engine/prime_bridge/pak_reader.hpp"
#include "../engine/prime_bridge/prime_game_loop.hpp"
#include "../engine/vr_core/hmd_backend.hpp"

#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

namespace {

using namespace primevr;
using namespace primevr::bridge;
using namespace primevr::prime;

bool IsFiniteVec3(const Vec3& v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

bool IsFiniteQuat(const Quat& q) noexcept {
    return std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) && std::isfinite(q.w);
}

bool IsFiniteMat4(const Mat4& m) noexcept {
    for (float v : m.m) {
        if (!std::isfinite(v)) {
            return false;
        }
    }
    return true;
}

bool IsFiniteFloat4(const std::array<float, 4>& a) noexcept {
    return std::isfinite(a[0]) && std::isfinite(a[1]) && std::isfinite(a[2]) && std::isfinite(a[3]);
}

Quat MakeEulerYXZ(float yaw_rad, float pitch_rad, float roll_rad) noexcept {
    const Quat qy = Quat::FromAxisAngle({0.0f, 1.0f, 0.0f}, yaw_rad);
    const Quat qx = Quat::FromAxisAngle({1.0f, 0.0f, 0.0f}, pitch_rad);
    const Quat qz = Quat::FromAxisAngle({0.0f, 0.0f, 1.0f}, roll_rad);
    return (qy * qx * qz).Normalized();
}

bool EndsWithIgnoreCase(std::string_view str, std::string_view suffix) noexcept {
    if (str.size() < suffix.size()) {
        return false;
    }
    const size_t offset = str.size() - suffix.size();
    for (size_t i = 0; i < suffix.size(); ++i) {
        const unsigned char a = static_cast<unsigned char>(str[offset + i]);
        const unsigned char b = static_cast<unsigned char>(suffix[i]);
        if (std::tolower(a) != std::tolower(b)) {
            return false;
        }
    }
    return true;
}

// Virtual 6DoF HMD backend driving animated head yaw/pitch, room-scale sway,
// and independent 6DoF arm cannon aim for accelerated headless soak testing.
class Virtual6DoFHmdBackend final : public IHmdBackend {
public:
    explicit Virtual6DoFHmdBackend(HmdOpticalProfile profile)
        : profile_(std::move(profile)) {}

    const char* BackendName() const noexcept override { return "Virtual6DoFSoakHMD"; }
    const HmdOpticalProfile& Profile() const noexcept override { return profile_; }

    bool Initialize() override {
        initialized_ = true;
        frame_counter_ = 0;
        submitted_frames_ = 0;
        return true;
    }

    void Shutdown() noexcept override { initialized_ = false; }
    bool IsConnected() const noexcept override { return initialized_; }

    bool PollFrameState(uint64_t target_display_time_ns, HmdFrameState& out) override {
        if (!initialized_) {
            return false;
        }
        ++frame_counter_;
        const float t = static_cast<float>(frame_counter_) / profile_.default_refresh_hz;

        // Animated head yaw/pitch/roll + room-scale sway
        const float head_yaw = std::sin(t * 1.30f) * 1.15f;
        const float head_pitch = std::sin(t * 0.87f) * 0.45f;
        const float head_roll = std::sin(t * 0.53f) * 0.10f;

        out.frame_index = frame_counter_;
        out.predicted_display_time_ns = target_display_time_ns;
        out.head.position = {
            std::sin(t * 0.71f) * 0.45f,
            1.65f + std::sin(t * 2.10f) * 0.08f,
            std::cos(t * 0.59f) * 0.35f,
        };
        out.head.orientation = MakeEulerYXZ(head_yaw, head_pitch, head_roll);
        out.head.linear_velocity = {
            std::cos(t * 0.71f) * 0.45f * 0.71f,
            std::cos(t * 2.10f) * 0.08f * 2.10f,
            -std::sin(t * 0.59f) * 0.35f * 0.59f,
        };
        out.head.angular_velocity = {
            std::cos(t * 0.87f) * 0.45f * 0.87f,
            std::cos(t * 1.30f) * 1.15f * 1.30f,
            std::cos(t * 0.53f) * 0.10f * 0.53f,
        };
        out.head.timestamp_ns = target_display_time_ns;
        out.head.pose_id = frame_counter_;
        out.head.valid = true;

        // Animated 6DoF right-hand arm cannon aim (independent of head look)
        const float aim_yaw = head_yaw + std::sin(t * 2.40f) * 0.65f;
        const float aim_pitch = head_pitch + std::cos(t * 1.85f) * 0.40f;
        out.right_hand.type = profile_.default_controller;
        out.right_hand.pose.position = {
            out.head.position.x + 0.24f + std::sin(t * 1.7f) * 0.06f,
            out.head.position.y - 0.28f + std::cos(t * 1.9f) * 0.05f,
            out.head.position.z - 0.35f + std::sin(t * 1.1f) * 0.04f,
        };
        out.right_hand.pose.orientation = MakeEulerYXZ(aim_yaw, aim_pitch, 0.0f);
        out.right_hand.pose.timestamp_ns = target_display_time_ns;
        out.right_hand.pose.pose_id = frame_counter_;
        out.right_hand.pose.valid = true;
        out.right_hand.trigger = 0.5f + 0.5f * std::sin(t * 3.0f);

        // Animated left-hand tracking
        out.left_hand.type = profile_.default_controller;
        out.left_hand.pose.position = {
            out.head.position.x - 0.26f,
            out.head.position.y - 0.32f,
            out.head.position.z - 0.30f,
        };
        out.left_hand.pose.orientation = MakeEulerYXZ(head_yaw, 0.0f, 0.0f);
        out.left_hand.pose.timestamp_ns = target_display_time_ns;
        out.left_hand.pose.pose_id = frame_counter_;
        out.left_hand.pose.valid = true;

        out.left_eye_fov = profile_.default_left_fov;
        out.right_eye_fov = profile_.default_right_fov;
        out.ipd_meters = profile_.default_ipd_meters;
        out.tracking_valid = true;
        return true;
    }

    bool SubmitStereoFrame(const StereoFrameSubmission&) override {
        if (!initialized_) {
            return false;
        }
        ++submitted_frames_;
        return true;
    }

    void TriggerHaptic(uint8_t, float, float, uint32_t) override {}

    uint64_t SubmittedFrames() const noexcept { return submitted_frames_; }

private:
    HmdOpticalProfile profile_;
    bool initialized_ = false;
    uint64_t frame_counter_ = 0;
    uint64_t submitted_frames_ = 0;
};

struct DiscScanSummary {
    bool disc_present = false;
    size_t pak_count = 0;
    size_t total_resources = 0;
    size_t total_txtr = 0;
    size_t total_cmdl = 0;
    size_t total_mrea = 0;
    size_t total_mlvl = 0;
    size_t total_strg = 0;
    size_t decoded_txtr_headers = 0;
    std::vector<uint32_t> txtr_asset_ids;
};

DiscScanSummary RunRealDiscAndPakVerification() {
    DiscScanSummary summary{};

    std::filesystem::path rom_path =
        "roms/metroid_prime/Metroid Prime (USA) (Rev 2).ciso";
    if (!std::filesystem::exists(rom_path)) {
        const std::filesystem::path alt = "../" / rom_path;
        if (std::filesystem::exists(alt)) {
            rom_path = alt;
        }
    }

    if (!std::filesystem::exists(rom_path)) {
        std::cout << "[SKIP] Real Metroid Prime CISO image not found at '"
                  << rom_path.string() << "' (CI mode) — skipping disc assertions.\n";
        return summary;
    }

    CisoDiscReader disc;
    const bool opened = disc.Open(rom_path);
    if (!opened) {
        std::cerr << "[FAIL] Could not open CISO: " << disc.LastError() << "\n";
        assert(opened);
    }

    summary.disc_present = true;
    assert(disc.IsCiso());
    assert(disc.BlockSize() > 0);
    assert(disc.Header().game_id == "GM8E01");
    assert(disc.Header().revision == 2);
    assert(disc.Header().gc_magic == CisoDiscReader::kGameCubeMagic);
    assert(disc.Header().title.find("Metroid Prime") != std::string::npos);

    std::cout << "[PASS] CISO Disc Header: GameID=" << disc.Header().game_id
              << " Rev=" << static_cast<int>(disc.Header().revision)
              << " Title=\"" << disc.Header().title << "\""
              << " BlockSize=" << disc.BlockSize()
              << " PresentBlocks=" << disc.PresentBlockCount()
              << " FSTFiles=" << disc.Files().size() << "\n";

    // Assert core Metroid1.pak - Metroid5.pak exist
    const char* kRequiredPaks[] = {
        "Metroid1.pak",
        "Metroid2.pak",
        "Metroid3.pak",
        "Metroid4.pak",
        "Metroid5.pak",
    };
    for (const char* pak_name : kRequiredPaks) {
        const FstFileEntry* entry = disc.FindFile(pak_name);
        assert(entry != nullptr);
        assert(entry->size > 0);
    }
    std::cout << "[PASS] Found Metroid1.pak - Metroid5.pak in GameCube FST.\n";

    // Parse all .pak archives on the disc
    bool printed_sample_txtr = false;
    for (const auto& f : disc.Files()) {
        if (!EndsWithIgnoreCase(f.path, ".pak")) {
            continue;
        }

        PakArchiveReader pak;
        const bool ok = pak.Parse(disc, f);
        if (!ok) {
            std::cerr << "[FAIL] Failed to parse " << f.path << ": " << pak.LastError() << "\n";
            assert(ok);
        }
        assert(pak.Version() == PakArchiveReader::kPrime1PakVersion);

        summary.pak_count++;
        summary.total_resources += pak.Resources().size();
        summary.total_txtr += pak.CountByFourCC("TXTR");
        summary.total_cmdl += pak.CountByFourCC("CMDL");
        summary.total_mrea += pak.CountByFourCC("MREA");
        summary.total_mlvl += pak.CountByFourCC("MLVL");
        summary.total_strg += pak.CountByFourCC("STRG");

        const auto txtrs = pak.FindByFourCC("TXTR");
        for (const PakResourceEntry* e : txtrs) {
            summary.txtr_asset_ids.push_back(e->asset_id);

            // Sample-verify uncompressed TXTR headers directly from the disc
            if (e->compressed == 0 && summary.decoded_txtr_headers < 64) {
                TxtrHeader hdr{};
                if (pak.ReadTxtrHeader(disc, *e, hdr)) {
                    assert(hdr.width > 0 && hdr.width <= 1024);
                    assert(hdr.height > 0 && hdr.height <= 1024);
                    assert(hdr.format <= 10);
                    summary.decoded_txtr_headers++;
                    if (!printed_sample_txtr) {
                        std::cout << "[INFO] Sample TXTR from " << f.path
                                  << ": asset=0x" << std::hex << std::setw(8) << std::setfill('0')
                                  << e->asset_id << std::dec << " " << hdr.width << "x"
                                  << hdr.height << " fmt=" << TxtrFormatName(hdr.format)
                                  << " mips=" << hdr.mipmap_count << "\n";
                        printed_sample_txtr = true;
                    }
                }
            }
        }
    }

    assert(summary.pak_count >= 5);
    assert(summary.total_txtr > 1000);
    assert(summary.total_cmdl > 500);
    assert(summary.total_mrea > 100);

    std::cout << "[PASS] Parsed " << summary.pak_count << " .pak archives ("
              << summary.total_resources << " total resources): "
              << "TXTR=" << summary.total_txtr
              << ", CMDL=" << summary.total_cmdl
              << ", MREA=" << summary.total_mrea
              << ", MLVL=" << summary.total_mlvl
              << ", STRG=" << summary.total_strg
              << " (verified " << summary.decoded_txtr_headers << " raw TXTR headers)\n";

    return summary;
}

void Run10kFrameSoakTest(const DiscScanSummary& disc_summary) {
    // Load real Dolphin HD textures if present
    assets::MaterialRegistry registry;
    std::vector<std::string> sample_dolphin_keys;

    std::filesystem::path tex_dir = "user_textures/metroid_prime";
    if (!std::filesystem::exists(tex_dir)) {
        const std::filesystem::path alt = "../" / tex_dir;
        if (std::filesystem::exists(alt)) {
            tex_dir = alt;
        }
    }

    size_t indexed_files = 0;
    if (std::filesystem::exists(tex_dir)) {
        indexed_files = registry.ScanDirectory(tex_dir);
        std::cout << "[PASS] MaterialRegistry scanned " << tex_dir.string()
                  << ": " << indexed_files << " files ("
                  << registry.DolphinMaterialCount() << " Dolphin materials, "
                  << registry.NativeMaterialCount() << " native TXTR materials)\n";

        // Collect a sample of real Dolphin texture keys from disk for live hook resolution
        std::error_code ec;
        for (const auto& entry : std::filesystem::recursive_directory_iterator(tex_dir, ec)) {
            if (!entry.is_regular_file()) {
                continue;
            }
            const std::string stem = entry.path().stem().string();
            if (stem.rfind("tex1_", 0) == 0) {
                sample_dolphin_keys.push_back(stem);
                if (sample_dolphin_keys.size() >= 256) {
                    break;
                }
            }
        }
    } else {
        std::cout << "[INFO] Texture directory not present — running soak test with empty registry.\n";
    }

    // Prepare TXTR asset IDs (real IDs from disc if available, else synthetic IDs)
    std::vector<uint32_t> txtr_ids = disc_summary.txtr_asset_ids;
    if (txtr_ids.empty()) {
        txtr_ids.reserve(256);
        for (uint32_t i = 0; i < 256; ++i) {
            txtr_ids.push_back(0xA0000000u + i);
        }
    }

    Virtual6DoFHmdBackend hmd(MakeValveIndexProfile(120.0f));
    assert(hmd.Initialize());

    PrimeGameLoop loop(hmd, registry);

    constexpr uint64_t kTotalFrames = 10'000;
    constexpr double kFrameDt = 1.0 / 120.0;
    constexpr uint64_t kFrameNs = 8'333'333ULL;

    uint64_t nan_count = 0;
    uint64_t txtr_lookups = 0;
    uint64_t hd_override_hits = 0;
    uint64_t morph_ball_frames = 0;

    GameLoopCallbacks cb{};
    cb.on_sim_tick = [&](float fixed_dt, const HmdFrameState& state, const ArmCannonOutput& cannon) {
        if (!std::isfinite(fixed_dt) ||
            !IsFiniteVec3(state.head.position) ||
            !IsFiniteQuat(state.head.orientation) ||
            !IsFiniteVec3(cannon.model_transform.position) ||
            !IsFiniteQuat(cannon.model_transform.orientation) ||
            !IsFiniteVec3(cannon.aim_direction)) {
            ++nan_count;
        }
    };

    cb.on_render_pass = [&](DrawPass pass, const RenderFrameContext& ctx, PrimeTxtrHook& txtr) {
        if (pass != DrawPass::World) {
            return;
        }

        // Validate every matrix and vector in the render context for NaNs / Infs
        for (int eye = 0; eye < 2; ++eye) {
            if (!IsFiniteMat4(ctx.camera_ubo.view[eye]) ||
                !IsFiniteMat4(ctx.camera_ubo.proj[eye]) ||
                !IsFiniteMat4(ctx.camera_ubo.view_proj[eye]) ||
                !IsFiniteFloat4(ctx.camera_ubo.eye_world_pos[eye]) ||
                !IsFiniteVec3(ctx.stereo_eyes.eyes[eye].world_transform.position) ||
                !IsFiniteQuat(ctx.stereo_eyes.eyes[eye].world_transform.orientation)) {
                ++nan_count;
            }
        }
        if (!IsFiniteFloat4(ctx.camera_ubo.frame_params) ||
            !IsFiniteVec3(ctx.arm_cannon.model_transform.position) ||
            !IsFiniteQuat(ctx.arm_cannon.model_transform.orientation) ||
            !IsFiniteVec3(ctx.arm_cannon.aim_direction)) {
            ++nan_count;
        }
        if (ctx.is_morph_ball) {
            ++morph_ball_frames;
            if (!IsFiniteVec3(ctx.morph_ball_camera.camera_transform.position) ||
                !IsFiniteQuat(ctx.morph_ball_camera.camera_transform.orientation)) {
                ++nan_count;
            }
        }

        // Exercise real TXTR asset IDs from disc against MaterialRegistry / PrimeTxtrHook
        const uint32_t asset_id = txtr_ids[ctx.frame_index % txtr_ids.size()];
        if (!sample_dolphin_keys.empty()) {
            const std::string& dkey = sample_dolphin_keys[ctx.frame_index % sample_dolphin_keys.size()];
            const auto& resolved = txtr.Resolve(asset_id, dkey);
            ++txtr_lookups;
            if (resolved.IsOverridden()) {
                ++hd_override_hits;
            }
        } else {
            (void)txtr.Resolve(asset_id);
            ++txtr_lookups;
        }
    };

    uint64_t now_ns = 1'000'000'000ULL;
    const auto wall_start = std::chrono::steady_clock::now();

    for (uint64_t f = 0; f < kTotalFrames; ++f) {
        const float t = static_cast<float>(f) * static_cast<float>(kFrameDt);

        // Smoothly move Samus's base camera through Tallon IV
        PrimeTransform base_cam{};
        base_cam.position = {
            std::sin(t * 0.25f) * 8.0f,
            std::cos(t * 0.25f) * 8.0f,
            1.65f,
        };
        base_cam.orientation = Quat::FromAxisAngle({0.0f, 0.0f, 1.0f}, t * 0.15f);
        loop.SetBaseCameraTransform(base_cam);

        // Toggle Morph Ball every 500 frames
        const bool want_morph = ((f / 500) % 2) == 1;
        const Vec3 ball_pos{
            base_cam.position.x + std::sin(t) * 1.5f,
            base_cam.position.y + std::cos(t) * 1.5f,
            0.55f,
        };
        loop.SetMorphBallActive(want_morph, ball_pos);

        const bool stepped = loop.StepFrame(kFrameDt, now_ns, cb);
        assert(stepped);
        now_ns += kFrameNs;
    }

    const auto wall_end = std::chrono::steady_clock::now();
    const double elapsed_sec =
        std::chrono::duration<double>(wall_end - wall_start).count();
    const double fps = static_cast<double>(kTotalFrames) / std::max(elapsed_sec, 1e-9);

    assert(nan_count == 0);
    assert(loop.Stats().dropped_polls == 0);
    assert(loop.Stats().rendered_frames == kTotalFrames);
    assert(loop.Stats().submitted_frames == kTotalFrames);
    assert(hmd.SubmittedFrames() == kTotalFrames);
    assert(loop.Stats().sim_ticks >= 4990 && loop.Stats().sim_ticks <= 5010);
    assert(morph_ball_frames == kTotalFrames / 2);
    assert(txtr_lookups == kTotalFrames);
    if (!sample_dolphin_keys.empty()) {
        assert(hd_override_hits == kTotalFrames);
    }

    const auto cache_stats = loop.TextureHook().Stats();

    std::cout << std::fixed << std::setprecision(2)
              << "[PASS] 10,000-frame Virtual 6DoF HMD soak test: "
              << "NaNs=" << nan_count
              << ", dropped=" << loop.Stats().dropped_polls
              << ", sim_ticks=" << loop.Stats().sim_ticks
              << ", morph_frames=" << morph_ball_frames
              << ", txtr_lookups=" << txtr_lookups
              << " (HD_overrides=" << hd_override_hits
              << ", LRU_hits=" << cache_stats.hits
              << ", LRU_misses=" << cache_stats.misses << ")\n"
              << "[PERF] Throughput: " << fps << " frames/sec"
              << " | wall=" << (elapsed_sec * 1000.0) << " ms"
              << " | avg_frame=" << std::setprecision(5) << loop.Stats().avg_frame_ms << " ms\n";
}

} // namespace

int main() {
    const DiscScanSummary disc_summary = RunRealDiscAndPakVerification();
    Run10kFrameSoakTest(disc_summary);
    std::cout << "[PASS] All Metroid Prime disc, PAK, and 10k-frame VR soak tests passed!\n";
    return 0;
}
