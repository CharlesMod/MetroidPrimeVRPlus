#include "material_registry.hpp"

#include <algorithm>
#include <cctype>
#include <charconv>

namespace primevr::assets {
namespace {

std::string ToLower(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
}

bool IsSupportedImageExt(const std::string& ext_lower) {
    return ext_lower == ".ktx2" || ext_lower == ".dds" || ext_lower == ".png";
}

// Strips PBR channel suffix if present and returns the detected channel.
MapChannel StripChannelSuffix(std::string& stem) {
    struct Suffix {
        const char* tag;
        MapChannel channel;
    };
    constexpr Suffix kSuffixes[] = {
        {"_albedo", MapChannel::Albedo},
        {"_diffuse", MapChannel::Albedo},
        {"_normal", MapChannel::Normal},
        {"_nrm", MapChannel::Normal},
        {"_orm", MapChannel::Orm},
        {"_roughness", MapChannel::Orm},
        {"_emissive", MapChannel::Emissive},
        {"_emit", MapChannel::Emissive},
        {"_height", MapChannel::Height},
    };
    const std::string lower = ToLower(stem);
    for (const auto& s : kSuffixes) {
        const std::string tag(s.tag);
        if (lower.size() > tag.size() &&
            lower.compare(lower.size() - tag.size(), tag.size(), tag) == 0) {
            stem.resize(stem.size() - tag.size());
            return s.channel;
        }
    }
    return MapChannel::Albedo;
}

void AssignChannel(PbrMaterialOverride& mat, MapChannel ch, const std::filesystem::path& path) {
    switch (ch) {
    case MapChannel::Albedo:
        mat.albedo_path = path;
        break;
    case MapChannel::Normal:
        mat.normal_path = path;
        break;
    case MapChannel::Orm:
        mat.orm_path = path;
        break;
    case MapChannel::Emissive:
        mat.emissive_path = path;
        break;
    case MapChannel::Height:
        mat.height_path = path;
        break;
    }
}

std::optional<uint32_t> ParseHexAssetId(const std::string& base) {
    std::string s = ToLower(base);
    if (s.rfind("0x", 0) == 0) {
        s.erase(0, 2);
    }
    if (s.size() != 8) {
        return std::nullopt;
    }
    uint32_t value = 0;
    const auto res = std::from_chars(s.data(), s.data() + s.size(), value, 16);
    if (res.ec != std::errc{} || res.ptr != s.data() + s.size()) {
        return std::nullopt;
    }
    return value;
}

} // namespace

size_t MaterialRegistry::ScanDirectory(const std::filesystem::path& root) {
    std::error_code ec;
    if (!std::filesystem::is_directory(root, ec)) {
        return 0;
    }

    size_t indexed = 0;
    for (const auto& entry : std::filesystem::recursive_directory_iterator(root, ec)) {
        if (!entry.is_regular_file(ec)) {
            continue;
        }
        const auto ext = ToLower(entry.path().extension().string());
        if (!IsSupportedImageExt(ext)) {
            continue;
        }

        std::string stem = entry.path().stem().string();
        const MapChannel channel = StripChannelSuffix(stem);
        const std::string lower_stem = ToLower(stem);

        if (lower_stem.rfind("tex1_", 0) == 0) {
            auto& mat = by_dolphin_key_[lower_stem];
            mat.key = lower_stem;
            mat.is_dolphin_pack = true;
            AssignChannel(mat, channel, entry.path());
            indexed++;
            continue;
        }

        if (const auto asset_id = ParseHexAssetId(stem); asset_id.has_value()) {
            auto& mat = by_asset_id_[*asset_id];
            mat.key = lower_stem;
            mat.is_dolphin_pack = false;
            AssignChannel(mat, channel, entry.path());
            indexed++;
        }
    }

    return indexed;
}

const PbrMaterialOverride* MaterialRegistry::FindByAssetId(uint32_t txtr_id) const noexcept {
    const auto it = by_asset_id_.find(txtr_id);
    return it != by_asset_id_.end() ? &it->second : nullptr;
}

const PbrMaterialOverride* MaterialRegistry::FindByDolphinKey(
    const std::string& dolphin_key) const noexcept {
    const auto it = by_dolphin_key_.find(ToLower(dolphin_key));
    return it != by_dolphin_key_.end() ? &it->second : nullptr;
}

} // namespace primevr::assets
