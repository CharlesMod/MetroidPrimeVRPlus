#pragma once

#include "../hd_assets/material_registry.hpp"
#include "../vr_core/hmd_backend.hpp"
#include "../vr_core/jit_pacer.hpp"

#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace primevr::launcher {

struct GamePluginInfo {
    std::string id;              // e.g. "metroid_prime", "oot"
    std::string display_name;    // e.g. "Metroid Prime (GameCube)", "Ocarina of Time (N64)"
    float native_sim_hz = 60.0f; // 60 Hz for Metroid Prime, 20/60 Hz for OoT (SoH)
    float units_per_meter = 1.5f;
    bool supports_hd_pbr = true;
    bool supports_6dof_melee = false;
};

struct LaunchOptions {
    std::string game_id = "metroid_prime";
    HmdModel hmd = HmdModel::MetaQuest3;
    float refresh_hz = 90.0f;
    std::string hd_texture_pack_dir;
    uint8_t stream_slices = 4; // Sub-frame slices for wireless Quest 3 streaming
    bool enable_jit_pacing = true;
    bool enable_late_latch = true;
    uint16_t udp_port = 9944;
};

// Generic interface for any decompiled game hosted by our zero-OpenXR VR engine.
class IVrGamePlugin {
public:
    virtual ~IVrGamePlugin() = default;

    virtual GamePluginInfo Info() const = 0;
    virtual bool Initialize(const LaunchOptions& opts,
                            const assets::MaterialRegistry& materials) = 0;
    virtual void TickSimulation(float fixed_dt_sec, const HmdFrameState& hmd,
                                IHmdBackend& backend) = 0;
    virtual void RenderStereoFrame(uint64_t frame_index, float sim_alpha,
                                   const HmdFrameState& hmd) = 0;
    virtual void Shutdown() noexcept = 0;
};

class GamePluginRegistry {
public:
    void Register(std::unique_ptr<IVrGamePlugin> plugin) {
        if (!plugin) {
            return;
        }
        const std::string id = plugin->Info().id;
        plugins_[id] = std::move(plugin);
    }

    IVrGamePlugin* Find(const std::string& id) const noexcept {
        const auto it = plugins_.find(id);
        return it != plugins_.end() ? it->second.get() : nullptr;
    }

    std::vector<GamePluginInfo> ListGames() const {
        std::vector<GamePluginInfo> out;
        out.reserve(plugins_.size());
        for (const auto& kv : plugins_) {
            out.push_back(kv.second->Info());
        }
        return out;
    }

private:
    std::unordered_map<std::string, std::unique_ptr<IVrGamePlugin>> plugins_;
};

} // namespace primevr::launcher
