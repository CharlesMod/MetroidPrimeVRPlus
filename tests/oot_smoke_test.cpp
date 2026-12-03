#include "../engine/hd_assets/material_registry.hpp"
#include "../engine/hd_assets/oot_pack_scanner.hpp"
#include "../engine/launcher/oot_vr_plugin.hpp"
#include "../engine/launcher/z64_rom_reader.hpp"

#include <array>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <string>

namespace {

using namespace primevr;
using namespace primevr::assets;
using namespace primevr::launcher;

constexpr uint64_t kOotRomSizeBytes = 33554432ULL; // 32 MiB

bool IsFiniteVec3(const Vec3& v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

class MockHmdBackend final : public IHmdBackend {
public:
    MockHmdBackend() : profile_(MakeQuest3Profile()) {}

    const char* BackendName() const noexcept override { return "MockQuest3SoakBackend"; }
    const HmdOpticalProfile& Profile() const noexcept override { return profile_; }

    bool Initialize() override {
        connected_ = true;
        return true;
    }
    void Shutdown() noexcept override { connected_ = false; }
    bool IsConnected() const noexcept override { return connected_; }

    bool PollFrameState(uint64_t target_display_time_ns, HmdFrameState& out) override {
        out.predicted_display_time_ns = target_display_time_ns;
        out.tracking_valid = true;
        return true;
    }

    bool SubmitStereoFrame(const StereoFrameSubmission& submission) override {
        (void)submission;
        return true;
    }

    void TriggerHaptic(uint8_t hand, float amplitude, float frequency_hz,
                       uint32_t duration_us) override {
        haptic_count_++;
        last_hand_ = hand;
        last_amplitude_ = amplitude;
        last_frequency_hz_ = frequency_hz;
        last_duration_us_ = duration_us;
    }

    uint64_t HapticCount() const noexcept { return haptic_count_; }

private:
    HmdOpticalProfile profile_;
    bool connected_ = false;
    uint64_t haptic_count_ = 0;
    uint8_t last_hand_ = 0;
    float last_amplitude_ = 0.0f;
    float last_frequency_hz_ = 0.0f;
    uint32_t last_duration_us_ = 0;
};

void WriteBe32(uint8_t* dst, uint32_t v) {
    dst[0] = static_cast<uint8_t>((v >> 24) & 0xFFU);
    dst[1] = static_cast<uint8_t>((v >> 16) & 0xFFU);
    dst[2] = static_cast<uint8_t>((v >> 8) & 0xFFU);
    dst[3] = static_cast<uint8_t>(v & 0xFFU);
}

void TestSyntheticByteOrderDetection() {
    // Build a synthetic big-endian .z64 header
    std::array<uint8_t, Z64RomReader::kHeaderSize> z64{};
    WriteBe32(z64.data() + 0x00, Z64RomReader::kMagicZ64);
    WriteBe32(z64.data() + 0x10, 0x693BA2AEU);
    WriteBe32(z64.data() + 0x14, 0xB7F14E9FU);
    const char title[21] = "THE LEGEND OF ZELDA ";
    std::memcpy(z64.data() + 0x20, title, 20);
    std::memcpy(z64.data() + 0x3B, "CZLE", 4);
    z64[0x3F] = 2;

    // Derive byte-swapped .v64 and little-endian .n64 variants
    std::array<uint8_t, Z64RomReader::kHeaderSize> v64{};
    for (size_t i = 0; i < z64.size(); i += 2) {
        v64[i] = z64[i + 1];
        v64[i + 1] = z64[i];
    }

    std::array<uint8_t, Z64RomReader::kHeaderSize> n64{};
    for (size_t i = 0; i < z64.size(); i += 4) {
        n64[i] = z64[i + 3];
        n64[i + 1] = z64[i + 2];
        n64[i + 2] = z64[i + 1];
        n64[i + 3] = z64[i];
    }

    const auto hz = Z64RomReader::ParseHeaderBuffer(z64.data(), z64.size(), kOotRomSizeBytes);
    const auto hv = Z64RomReader::ParseHeaderBuffer(v64.data(), v64.size(), kOotRomSizeBytes);
    const auto hn = Z64RomReader::ParseHeaderBuffer(n64.data(), n64.size(), kOotRomSizeBytes);

    assert(hz.valid && hz.format == N64RomFormat::BigEndianZ64);
    assert(hv.valid && hv.format == N64RomFormat::ByteSwappedV64);
    assert(hn.valid && hn.format == N64RomFormat::LittleEndianN64);

    for (const auto* h : {&hz, &hv, &hn}) {
        assert(h->crc1 == 0x693BA2AEU);
        assert(h->crc2 == 0xB7F14E9FU);
        assert(h->internal_title == "THE LEGEND OF ZELDA");
        assert(h->game_code == "CZLE");
        assert(h->revision == 2);
        assert(h->IsOcarinaOfTime());
    }

    // Invalid magic must fail cleanly
    std::array<uint8_t, Z64RomReader::kHeaderSize> bad{};
    bad[0] = 0xDE;
    bad[1] = 0xAD;
    bad[2] = 0xBE;
    bad[3] = 0xEF;
    const auto hbad = Z64RomReader::ParseHeaderBuffer(bad.data(), bad.size(), 64);
    assert(!hbad.valid && hbad.format == N64RomFormat::Unknown);

    std::cout << "[PASS] Z64RomReader synthetic .z64 / .v64 / .n64 byte-order normalization\n";
}

void TestRealOotRom() {
    const std::filesystem::path rom_path =
        "roms/oot/Legend of Zelda, The - Ocarina of Time (USA) (Rev 2).z64";

    std::error_code ec;
    if (!std::filesystem::is_regular_file(rom_path, ec)) {
        std::cout << "[SKIP] Real N64 ROM not present at '" << rom_path.string()
                  << "' (CI-safe skip)\n";
        return;
    }

    std::string err;
    const N64RomHeader hdr = Z64RomReader::ReadFile(rom_path, &err);
    assert(hdr.valid);
    assert(hdr.format == N64RomFormat::BigEndianZ64);
    assert(hdr.internal_title == "THE LEGEND OF ZELDA");
    assert(hdr.game_code == "CZLE");
    assert(hdr.revision == 2);
    assert(hdr.file_size_bytes == kOotRomSizeBytes);
    assert(hdr.IsOcarinaOfTime());

    std::cout << "[PASS] Real OoT ROM verified: " << hdr.FormatName()
              << " | Title=\"" << hdr.internal_title << "\""
              << " | Code=" << hdr.game_code
              << " | Rev=" << static_cast<unsigned>(hdr.revision) << " (v1."
              << static_cast<unsigned>(hdr.revision) << ")"
              << " | Size=" << hdr.file_size_bytes << " bytes (32 MiB)"
              << " | CRC1=0x" << std::uppercase << std::hex << std::setw(8) << std::setfill('0')
              << hdr.crc1
              << " | CRC2=0x" << std::setw(8) << std::setfill('0') << hdr.crc2
              << std::dec << std::nouppercase << "\n";
}

void TestRealOotHdTexturePack() {
    const std::filesystem::path pack_dir = "user_textures/oot/OoT-Reloaded";

    std::error_code ec;
    if (!std::filesystem::is_directory(pack_dir, ec)) {
        std::cout << "[SKIP] OoT-Reloaded HD texture pack not present at '" << pack_dir.string()
                  << "' (CI-safe skip)\n";
        return;
    }

    const auto t0 = std::chrono::steady_clock::now();
    OotPackScanner scanner;
    const size_t indexed = scanner.ScanDirectory(pack_dir);
    const auto t1 = std::chrono::steady_clock::now();
    const double scan_ms =
        std::chrono::duration<double, std::milli>(t1 - t0).count();

    assert(indexed == scanner.TotalTextures());
    assert(indexed > 10000);
    assert(scanner.HasManifest());

    // Verify O(1) lookup by normalized relative resource path (with and without extension)
    const OotTextureEntry* by_path =
        scanner.FindByResourcePath("objects/object_link_boy/gLinkAdultBowBodyTex");
    assert(by_path != nullptr);
    assert(by_path->category == "objects");
    assert(by_path->stem == "gLinkAdultBowBodyTex");

    const OotTextureEntry* by_path_with_ext =
        scanner.FindByResourcePath("objects\\object_link_boy\\gLinkAdultBowBodyTex.png");
    assert(by_path_with_ext != nullptr);
    assert(by_path_with_ext->full_path == by_path->full_path);

    // Verify O(1) lookup by texture stem
    const OotTextureEntry* by_stem = scanner.FindByStem("gLinkAdultBowBodyTex");
    assert(by_stem != nullptr);
    assert(by_stem->resource_path == by_path->resource_path);

    std::cout << "[PASS] OoT-Reloaded HD Pack indexed: " << indexed << " textures in "
              << std::fixed << std::setprecision(1) << scan_ms << " ms"
              << " (root=\"" << scanner.EffectiveRoot().string() << "\")\n";
    std::cout << "       Category breakdown:";
    for (const auto& [cat, count] : scanner.CategoryCounts()) {
        std::cout << " " << cat << "=" << count;
    }
    std::cout << "\n";
}

void TestCombatSoak10000Ticks() {
    OcarinaOfTimeVrPlugin plugin;
    MockHmdBackend backend;
    assert(backend.Initialize());

    MaterialRegistry materials;
    LaunchOptions opts{};
    opts.game_id = "oot";
    opts.hmd = HmdModel::MetaQuest3;
    opts.refresh_hz = 90.0f;
    assert(plugin.Initialize(opts, materials));

    constexpr uint64_t kTotalTicks = 10'000;
    constexpr float kFixedDt = 1.0f / 60.0f;

    uint64_t total_swings = 0;
    uint64_t light_swings = 0;
    uint64_t heavy_slashes = 0;
    uint64_t shield_blocks = 0;
    uint64_t active_parries = 0;
    uint64_t bow_draws = 0;
    uint64_t ocarina_at_mouth = 0;

    const auto start = std::chrono::steady_clock::now();

    for (uint64_t tick = 0; tick < kTotalTicks; ++tick) {
        const float t = static_cast<float>(tick) * kFixedDt;
        const uint64_t phase = tick % 6; // Deterministic cycling across all VR combat mechanics

        HmdFrameState hmd{};
        hmd.frame_index = tick;
        hmd.predicted_display_time_ns = tick * 16'666'667ULL;
        hmd.tracking_valid = true;

        // Head gently looking around Hyrule Field
        hmd.head.valid = true;
        hmd.head.position = {0.0f, 1.65f + 0.02f * std::sin(t * 1.5f), 0.0f};
        hmd.head.orientation = Quat::FromAxisAngle({0.0f, 1.0f, 0.0f}, 0.25f * std::sin(t * 0.7f));

        // Right hand: Master Sword / Ocarina / Bow string hand
        hmd.right_hand.pose.valid = true;
        hmd.right_hand.pose.position = {0.30f, 1.15f, -0.35f};
        hmd.right_hand.pose.orientation =
            Quat::FromAxisAngle({0.0f, 1.0f, 0.0f}, 0.4f * std::sin(t * 3.0f));

        // Left hand: Hylian Shield / Fairy Bow grip hand
        hmd.left_hand.pose.valid = true;
        hmd.left_hand.pose.position = {-0.28f, 1.20f, -0.45f};
        hmd.left_hand.pose.orientation = Quat::Identity();

        Vec3 incoming_attack{0.0f, 0.0f, 1.0f}; // Coming from -Z toward +Z (Link)
        bool bow_trigger_held = false;

        switch (phase) {
        case 0: // Idle / neutral guard
            hmd.right_hand.pose.linear_velocity = {0.15f, 0.05f, 0.0f};
            hmd.right_hand.pose.angular_velocity = {0.0f, 0.2f, 0.0f};
            hmd.left_hand.pose.orientation = Quat::FromAxisAngle({0.0f, 1.0f, 0.0f}, 1.4f); // Shield turned aside
            break;

        case 1: // Master Sword light swing (~2.8 m/s tip speed)
            hmd.right_hand.pose.linear_velocity = {1.6f, 0.2f, 0.0f};
            hmd.right_hand.pose.angular_velocity = {0.0f, -1.5f, 0.0f};
            break;

        case 2: // Master Sword heavy slash (~6.0 m/s tip speed -> triggers haptics)
            hmd.right_hand.pose.linear_velocity = {2.8f, -0.5f, 0.0f};
            hmd.right_hand.pose.angular_velocity = {0.0f, -4.5f, 0.0f};
            break;

        case 3: // Hylian Shield stationary block (aligned against attack, no shove)
            hmd.left_hand.pose.orientation =
                Quat::FromAxisAngle({0.0f, 1.0f, 0.0f}, 0.15f * std::sin(t));
            hmd.left_hand.pose.linear_velocity = {0.0f, 0.0f, -0.2f};
            break;

        case 4: // Hylian Shield active parry (aligned + forward shove >= 1.5 m/s)
            hmd.left_hand.pose.orientation =
                Quat::FromAxisAngle({0.0f, 1.0f, 0.0f}, 0.10f * std::cos(t));
            hmd.left_hand.pose.linear_velocity = {0.0f, 0.0f, -2.2f};
            break;

        case 5: // Fairy Bow two-handed draw + Ocarina-to-mouth gesture alternating
            if ((tick / 6) % 2 == 0) {
                bow_trigger_held = true;
                const float draw_dist = 0.20f + 0.35f * (0.5f + 0.5f * std::sin(t * 2.0f));
                hmd.left_hand.pose.position = {0.0f, 1.42f, -0.65f};
                hmd.right_hand.pose.position = {0.0f, 1.42f, -0.65f + draw_dist};
            } else {
                const Vec3 mouth_pos =
                    hmd.head.position + hmd.head.orientation.Rotate({0.0f, -0.08f, -0.05f});
                hmd.right_hand.pose.position = mouth_pos + Vec3{0.02f, -0.02f, -0.04f};
            }
            break;
        }

        plugin.TickSimulation(kFixedDt, hmd, backend);
        plugin.RenderStereoFrame(tick, 0.5f, hmd);

        const SwordSwingResult& sword = plugin.LastSwordState();
        assert(std::isfinite(sword.blade_tip_speed_mps));
        assert(std::isfinite(sword.damage_multiplier));
        assert(IsFiniteVec3(sword.hilt_pos));
        assert(IsFiniteVec3(sword.tip_pos));
        assert(IsFiniteVec3(sword.swing_velocity));

        if (sword.is_swinging) {
            total_swings++;
            if (sword.is_heavy_slash) {
                heavy_slashes++;
            } else {
                light_swings++;
            }
        }

        const ShieldBlockResult shield =
            OcarinaOfTimeVrPlugin::EvaluateShieldBlock(hmd.left_hand.pose, incoming_attack);
        assert(std::isfinite(shield.alignment_dot));
        if (shield.blocking) {
            shield_blocks++;
            if (shield.active_parry) {
                active_parries++;
            }
        }

        const BowAimResult bow = OcarinaOfTimeVrPlugin::EvaluateBowAim(
            hmd.left_hand.pose, hmd.right_hand.pose, bow_trigger_held);
        assert(std::isfinite(bow.draw_ratio));
        assert(bow.draw_ratio >= 0.0f && bow.draw_ratio <= 1.0f);
        assert(IsFiniteVec3(bow.aim_origin));
        assert(IsFiniteVec3(bow.aim_direction));
        if (bow.drawing) {
            const float dir_len = bow.aim_direction.Length();
            assert(std::isfinite(dir_len) && std::fabs(dir_len - 1.0f) < 1e-4f);
            bow_draws++;
        }

        if (OcarinaOfTimeVrPlugin::IsOcarinaAtMouth(hmd.head, hmd.right_hand.pose)) {
            ocarina_at_mouth++;
        }
    }

    const auto end = std::chrono::steady_clock::now();
    const double elapsed_sec = std::chrono::duration<double>(end - start).count();
    const double elapsed_ms = elapsed_sec * 1000.0;
    const double ticks_per_sec = static_cast<double>(kTotalTicks) / std::max(elapsed_sec, 1e-9);

    assert(plugin.TotalTicks() == kTotalTicks);
    assert(total_swings > 0);
    assert(light_swings > 0);
    assert(heavy_slashes > 0);
    assert(backend.HapticCount() == heavy_slashes);
    assert(shield_blocks > 0);
    assert(active_parries > 0);
    assert(bow_draws > 0);
    assert(ocarina_at_mouth > 0);

    plugin.Shutdown();
    backend.Shutdown();

    std::cout << "[PASS] 10,000-Tick 6DoF VR Combat Soak Test (0 NaNs)\n"
              << "       Swings=" << total_swings << " (light=" << light_swings
              << ", heavy=" << heavy_slashes << ", haptics=" << backend.HapticCount() << ")\n"
              << "       ShieldBlocks=" << shield_blocks << " (active_parries=" << active_parries
              << ") | BowDraws=" << bow_draws << " | OcarinaAtMouth=" << ocarina_at_mouth << "\n"
              << "       Elapsed=" << std::fixed << std::setprecision(2) << elapsed_ms
              << " ms | Throughput=" << std::setprecision(0) << ticks_per_sec
              << " ticks/sec\n";
}

} // namespace

int main() {
    TestSyntheticByteOrderDetection();
    TestRealOotRom();
    TestRealOotHdTexturePack();
    TestCombatSoak10000Ticks();
    std::cout << "[PASS] All Ocarina of Time VR ROM, HD Pack & 6DoF Combat Smoke Tests passed!\n";
    return 0;
}
