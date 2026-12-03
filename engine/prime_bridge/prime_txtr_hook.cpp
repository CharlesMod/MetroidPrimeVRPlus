#include "prime_txtr_hook.hpp"

#include <algorithm>
#include <cctype>
#include <cstdio>

namespace primevr::bridge {
namespace {

std::string ToLowerCopy(const std::string& s) {
    std::string out = s;
    std::transform(out.begin(), out.end(), out.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return out;
}

} // namespace

std::string BuildDolphinTextureKey(uint32_t width,
                                   uint32_t height,
                                   uint64_t texture_hash,
                                   uint32_t gx_format) {
    char buf[96];
    std::snprintf(buf, sizeof(buf), "tex1_%ux%u_%016llx_%u",
                  width, height,
                  static_cast<unsigned long long>(texture_hash),
                  gx_format);
    return std::string(buf);
}

size_t PrimeTxtrHook::CacheKeyHash::operator()(const CacheKey& k) const noexcept {
    const size_t h1 = std::hash<uint32_t>{}(k.txtr_asset_id);
    const size_t h2 = std::hash<std::string>{}(k.dolphin_key_lower);
    return h1 ^ (h2 + 0x9e3779b97f4a7c15ULL + (h1 << 6) + (h1 >> 2));
}

PrimeTxtrHook::PrimeTxtrHook(const assets::MaterialRegistry& registry,
                             size_t lru_capacity) noexcept
    : registry_(registry), capacity_(lru_capacity) {}

ResolvedTextureMaterial PrimeTxtrHook::LookupUncached(
    uint32_t txtr_asset_id,
    const std::string& dolphin_key_lower) const {
    ResolvedTextureMaterial result{};
    result.txtr_asset_id = txtr_asset_id;
    result.dolphin_key = dolphin_key_lower;

    // Priority 1: Native Retro TXTR 32-bit asset ID (zero hash collisions, full PBR support).
    if (txtr_asset_id != 0) {
        if (const auto* native = registry_.FindByAssetId(txtr_asset_id); native != nullptr) {
            result.tier = TextureOverrideTier::NativeTxtrPbr;
            result.override_material = *native;
            return result;
        }
    }

    // Priority 2: Dolphin HD texture pack override (tex1_<W>x<H>_<hash>_<fmt>).
    if (!dolphin_key_lower.empty()) {
        if (const auto* dolphin = registry_.FindByDolphinKey(dolphin_key_lower);
            dolphin != nullptr) {
            result.tier = TextureOverrideTier::DolphinHdPack;
            result.override_material = *dolphin;
            return result;
        }
    }

    // Priority 3: Fallback to original GameCube GX texture.
    result.tier = TextureOverrideTier::OriginalGc;
    return result;
}

const ResolvedTextureMaterial& PrimeTxtrHook::Resolve(uint32_t txtr_asset_id,
                                                      const std::string& dolphin_key) {
    const std::string key_lower = ToLowerCopy(dolphin_key);

    if (capacity_ == 0) {
        ++misses_;
        uncached_scratch_ = LookupUncached(txtr_asset_id, key_lower);
        return uncached_scratch_;
    }

    CacheKey key{txtr_asset_id, key_lower};
    const auto it = lru_map_.find(key);
    if (it != lru_map_.end()) {
        ++hits_;
        lru_list_.splice(lru_list_.begin(), lru_list_, it->second);
        return it->second->value;
    }

    ++misses_;
    ResolvedTextureMaterial resolved = LookupUncached(txtr_asset_id, key_lower);

    if (lru_list_.size() >= capacity_) {
        const CacheEntry& victim = lru_list_.back();
        lru_map_.erase(victim.key);
        lru_list_.pop_back();
        ++evictions_;
    }

    lru_list_.push_front(CacheEntry{key, std::move(resolved)});
    lru_map_[lru_list_.front().key] = lru_list_.begin();
    return lru_list_.front().value;
}

void PrimeTxtrHook::InvalidateCache() noexcept {
    lru_map_.clear();
    lru_list_.clear();
}

void PrimeTxtrHook::SetCacheCapacity(size_t new_capacity) {
    capacity_ = new_capacity;
    while (lru_list_.size() > capacity_) {
        const CacheEntry& victim = lru_list_.back();
        lru_map_.erase(victim.key);
        lru_list_.pop_back();
        ++evictions_;
    }
}

TxtrCacheStats PrimeTxtrHook::Stats() const noexcept {
    return TxtrCacheStats{
        hits_,
        misses_,
        evictions_,
        lru_list_.size(),
        capacity_,
    };
}

} // namespace primevr::bridge
