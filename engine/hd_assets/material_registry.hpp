#pragma once

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <unordered_map>

namespace primevr::assets {

enum class MapChannel {
    Albedo,
    Normal,
    Orm,      // R=AO, G=Roughness, B=Metallic
    Emissive,
    Height,
};

struct PbrMaterialOverride {
    std::string key;
    std::filesystem::path albedo_path;
    std::filesystem::path normal_path;
    std::filesystem::path orm_path;
    std::filesystem::path emissive_path;
    std::filesystem::path height_path;
    bool is_dolphin_pack = false;

    bool HasPbrChannels() const noexcept {
        return !normal_path.empty() || !orm_path.empty() || !emissive_path.empty();
    }
};

// Hybrid HD Texture & PBR Material Registry.
// Supports both:
//  1. Dolphin HD texture packs:  tex1_<W>x<H>_<hash>_<fmt>[_normal|_orm|_emissive].(dds|png|ktx2)
//  2. Native Retro TXTR IDs:     0x<8-hex-id>[_albedo|_normal|_orm|_emissive].(ktx2|dds|png)
class MaterialRegistry {
public:
    // Recursively scans a texture pack directory and registers overrides.
    // Returns number of texture files indexed.
    size_t ScanDirectory(const std::filesystem::path& root);

    // Lookup by native Metroid Prime TXTR 32-bit asset ID (preferred, zero-hash-collision).
    const PbrMaterialOverride* FindByAssetId(uint32_t txtr_id) const noexcept;

    // Lookup by Dolphin texture key (e.g. "tex1_128x128_9a4f2c10e8b3d1a2_14").
    const PbrMaterialOverride* FindByDolphinKey(const std::string& dolphin_key) const noexcept;

    size_t NativeMaterialCount() const noexcept { return by_asset_id_.size(); }
    size_t DolphinMaterialCount() const noexcept { return by_dolphin_key_.size(); }

    void Clear() noexcept {
        by_asset_id_.clear();
        by_dolphin_key_.clear();
    }

private:
    std::unordered_map<uint32_t, PbrMaterialOverride> by_asset_id_;
    std::unordered_map<std::string, PbrMaterialOverride> by_dolphin_key_;
};

} // namespace primevr::assets
