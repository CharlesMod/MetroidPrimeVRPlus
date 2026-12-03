#pragma once

#include <cstddef>
#include <filesystem>
#include <map>
#include <string>
#include <unordered_map>
#include <vector>

namespace primevr::assets {

struct OotTextureEntry {
    std::string resource_path; // Normalized relative path without extension (e.g. "objects/object_link_boy/gLinkAdultBowBodyTex")
    std::string stem;          // Filename stem without extension (e.g. "gLinkAdultBowBodyTex")
    std::string category;      // Top-level directory category (e.g. "objects", "scenes", "textures", "overlays", "code")
    std::string extension;     // Lowercase extension (".png", ".dds", ".ktx2")
    std::filesystem::path full_path;
};

// Recursively indexes OoT-Reloaded / Ship of Harkinian HD texture packs (.png/.dds/.ktx2)
// with normalized relative resource paths, top-level category statistics, and O(1) lookup
// by resource path or texture stem.
class OotPackScanner {
public:
    // Scans a texture pack root directory (automatically descending into a nested SoH pack
    // subdirectory such as "OoT Reloaded (SoH)" if present). Returns number of textures indexed.
    size_t ScanDirectory(const std::filesystem::path& root);

    // O(1) lookup by normalized relative resource path (case-insensitive; backslashes,
    // leading slashes, and optional .png/.dds/.ktx2 extensions are normalized automatically).
    const OotTextureEntry* FindByResourcePath(const std::string& resource_path) const noexcept;

    // O(1) lookup by texture stem (case-insensitive; returns primary match if multiple share a stem).
    const OotTextureEntry* FindByStem(const std::string& stem) const noexcept;

    // Returns all indexed entries matching a texture stem (case-insensitive).
    std::vector<const OotTextureEntry*> FindAllByStem(const std::string& stem) const;

    size_t TotalTextures() const noexcept { return entries_.size(); }
    const std::vector<OotTextureEntry>& Entries() const noexcept { return entries_; }
    const std::map<std::string, size_t>& CategoryCounts() const noexcept { return category_counts_; }
    const std::filesystem::path& EffectiveRoot() const noexcept { return effective_root_; }
    bool HasManifest() const noexcept { return has_manifest_; }

    void Clear() noexcept;

private:
    static std::string ToLower(std::string s);
    static bool IsSupportedTextureExt(const std::string& ext_lower) noexcept;
    static std::string NormalizeResourceKey(std::string key);
    static std::filesystem::path ResolvePackRoot(const std::filesystem::path& root);

    std::filesystem::path effective_root_;
    bool has_manifest_ = false;
    std::vector<OotTextureEntry> entries_;
    std::unordered_map<std::string, size_t> by_resource_path_;
    std::unordered_map<std::string, std::vector<size_t>> by_stem_;
    std::map<std::string, size_t> category_counts_;
};

} // namespace primevr::assets
