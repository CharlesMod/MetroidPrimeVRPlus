#include "../engine/hmd_backends/direct_display_backend.hpp"
#include "../engine/hmd_backends/openvr_backend.hpp"
#include "../engine/hmd_backends/quest_stream_backend.hpp"
#include "../engine/launcher/oot_vr_plugin.hpp"
#include "../engine/prime_bridge/prime_game_loop.hpp"

#include <iostream>
#include <memory>
#include <string>

int main(int argc, char** argv) {
    using namespace primevr;
    using namespace primevr::hmd;
    using namespace primevr::launcher;

    LaunchOptions opts{};
    int demo_frames = 5;

    for (int i = 1; i < argc; ++i) {
        const std::string arg(argv[i]);
        if (arg == "--game" && i + 1 < argc) {
            opts.game_id = argv[++i];
        } else if (arg == "--hmd" && i + 1 < argc) {
            const std::string h(argv[++i]);
            if (h == "index") {
                opts.hmd = HmdModel::ValveIndex;
                opts.refresh_hz = 120.0f;
            } else if (h == "vive") {
                opts.hmd = HmdModel::HtcVive;
                opts.refresh_hz = 90.0f;
            } else {
                opts.hmd = HmdModel::MetaQuest3;
                opts.refresh_hz = 90.0f;
            }
        } else if (arg == "--hd-pack" && i + 1 < argc) {
            opts.hd_texture_pack_dir = argv[++i];
        } else if (arg == "--demo-frames" && i + 1 < argc) {
            demo_frames = std::stoi(argv[++i]);
        } else if (arg == "--help" || arg == "-h") {
            std::cout << "MetroidPrimeVRPlus Generic VR Launcher\n"
                      << "Usage: vr_launcher [--game prime|oot] [--hmd quest3|index|vive]\n"
                      << "                   [--hd-pack <dir>] [--demo-frames N]\n";
            return 0;
        }
    }

    JitFramePacer::ConfigureLowLatencyThread();

    assets::MaterialRegistry materials;
    if (!opts.hd_texture_pack_dir.empty()) {
        const size_t indexed = materials.ScanDirectory(opts.hd_texture_pack_dir);
        std::cout << "[Launcher] Indexed " << indexed << " HD/PBR textures from "
                  << opts.hd_texture_pack_dir << "\n";
    }

    std::unique_ptr<IHmdBackend> backend;
    if (opts.hmd == HmdModel::ValveIndex) {
        backend = std::make_unique<DirectDisplayHmdBackend>(MakeValveIndexProfile(opts.refresh_hz));
    } else if (opts.hmd == HmdModel::HtcVive) {
        backend = std::make_unique<DirectDisplayHmdBackend>(MakeHtcViveProfile());
    } else {
        backend = std::make_unique<QuestStreamHmdBackend>(opts.udp_port, 2000);
    }

    if (!backend->Initialize()) {
        std::cerr << "[Launcher] Failed to initialize HMD backend: " << backend->BackendName()
                  << "\n";
        return 1;
    }

    std::cout << "[Launcher] HMD: " << backend->Profile().display_name << " ("
              << backend->BackendName() << ")\n"
              << "[Launcher] Target Game: " << opts.game_id << " | Sub-frame slices: "
              << static_cast<int>(opts.stream_slices) << " | JIT Pacing: ON | Late-Latch: ON\n";

    if (opts.game_id == "oot") {
        OcarinaOfTimeVrPlugin oot;
        oot.Initialize(opts, materials);
        std::cout << "[Launcher] Loaded Plugin: " << oot.Info().display_name << "\n";
        for (int f = 0; f < demo_frames; ++f) {
            HmdFrameState frame{};
            if (backend->PollFrameState(stream::NowNanos() + 11'111'111ULL, frame)) {
                oot.TickSimulation(1.0f / 60.0f, frame, *backend);
                oot.RenderStereoFrame(static_cast<uint64_t>(f + 1), 0.5f, frame);
            }
        }
        oot.Shutdown();
    } else {
        bridge::PrimeGameLoop loop(*backend, materials);
        bridge::GameLoopCallbacks cb{};
        for (int f = 0; f < demo_frames; ++f) {
            loop.StepFrame(1.0 / opts.refresh_hz, stream::NowNanos(), cb);
        }
        std::cout << "[Launcher] Metroid Prime VR rendered " << loop.Stats().rendered_frames
                  << " frames (" << loop.Stats().sim_ticks << " fixed-60Hz ticks, "
                  << loop.LateLatchRing().TotalLatches() << " GPU late-latches)\n";
    }

    backend->Shutdown();
    return 0;
}
