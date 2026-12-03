#pragma once

#include "hd_assets/material_registry.hpp"

#include <cstddef>
#include <cstdint>
#include <list>
#include <optional>
#include <string>
#include <unordered_map>

namespace primevr::bridge {

// Resolution tier priority: NativeTxtrPbr > DolphinHdPack > OriginalGc.
enum class TextureOverrideTier : uint8_t {
    OriginalGc = 0,
    DolphinHdPack = 1,
    NativeTxtrPbr = 2,
};

struct ResolvedTextureMaterial {
    uint32_t txtr_asset_id = 0;
    std::string dolphin_key;
    TextureOverrideTier tier = TextureOverrideTier::OriginalGc;
    std::optional<assets::PbrMaterialOverride> override_material;

    bool IsOverridden() const noexcept { return tier != TextureOverrideTier::OriginalGc; }
    bool HasPbrMaps() const noexcept {
        return override_material.has_value() && override_material->HasPbrChannels();
    }
};

struct TxtrCacheStats {
    size_t hits = 0;
    size_t misses = 0;
    size_t evictions = 0;
    size_t current_entries = 0;
    size_t capacity = 0;
};

// Formats a canonical Dolphin texture key: "tex1_<W>x<H>_<16-hex-hash>_<fmt>".
std::string BuildDolphinTextureKey(uint32_t width,
                                   uint32_t height,
                                   uint64_t texture_hash,
                                   uint32_t gx_format);

// Bridges GameCube GX / Retro TXTR texture loads to PrimeVR's MaterialRegistry
// with an O(1) LRU cache and deterministic fallback priority:
//   1. Native TXTR PBR override (by 32-bit Retro asset ID)
//   2. Dolphin HD pack override (by tex1_<W>x<H>_<hash>_<fmt> key)
//   3. Original GameCube texture fallback
class PrimeTxtrHook {
public:
    explicit PrimeTxtrHook(const assets::MaterialRegistry& registry,
                           size_t lru_capacity = 1024) noexcept;

    // Resolves a GameCube texture load against the registry (cached via LRU).
    const ResolvedTextureMaterial& Resolve(uint32_t txtr_asset_id,
                                           const std::string& dolphin_key = "");

    // Invalidates the LRU cache (call after hot-reloading or toggling texture packs).
    void InvalidateCache() noexcept;

    // Resizes cache capacity, evicting least-recently-used entries if needed.
    void SetCacheCapacity(size_t new_capacity);

    TxtrCacheStats Stats() const noexcept;

private:
    struct CacheKey {
        uint32_t txtr_asset_id = 0;
        std::string dolphin_key_lower;

        bool operator==(const CacheKey& o) const noexcept {
            return txtr_asset_id == o.txtr_asset_id && dolphin_key_lower == o.dolphin_key_lower;
        }
    };

    struct CacheKeyHash {
        size_t operator()(const CacheKey& k) const noexcept;
    };

    struct CacheEntry {
        CacheKey key;
        ResolvedTextureMaterial value;
    };

    ResolvedTextureMaterial LookupUncached(uint32_t txtr_asset_id,
                                           const std::string& dolphin_key_lower) const;

    const assets::MaterialRegistry& registry_;
    size_t capacity_;
    std::list<CacheEntry> lru_list_;
    std::unordered_map<CacheKey, std::list<CacheEntry>::iterator, CacheKeyHash> lru_map_;
    size_t hits_ = 0;
    size_t misses_ = 0;
    size_t evictions_ = 0;
    ResolvedTextureMaterial uncached_scratch_{};
};

} // namespace primevr::bridge
