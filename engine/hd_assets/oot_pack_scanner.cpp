#include "oot_pack_scanner.hpp"

#include <algorithm>
#include <cctype>

namespace primevr::assets {
namespace {

bool LooksLikeSohPackRoot(const std::filesystem::path& dir) {
    std::error_code ec;
    if (std::filesystem::is_regular_file(dir / "manifest.json", ec)) {
        return true;
    }
    int matched_dirs = 0;
    for (const char* sub : {"objects", "scenes", "textures", "overlays", "code"}) {
        if (std::filesystem::is_directory(dir / sub, ec)) {
            matched_dirs++;
        }
    }
    return matched_dirs >= 2;
}

} // namespace

std::string OotPackScanner::ToLower(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
}

bool OotPackScanner::IsSupportedTextureExt(const std::string& ext_lower) noexcept {
    return ext_lower == ".png" || ext_lower == ".dds" || ext_lower == ".ktx2";
}

std::string OotPackScanner::NormalizeResourceKey(std::string key) {
    std::replace(key.begin(), key.end(), '\\', '/');
    while (!key.empty() && key.front() == '/') {
        key.erase(key.begin());
    }
    std::string lower = ToLower(std::move(key));
    for (const char* ext : {".png", ".dds", ".ktx2"}) {
        const std::string ext_str(ext);
        if (lower.size() > ext_str.size() &&
            lower.compare(lower.size() - ext_str.size(), ext_str.size(), ext_str) == 0) {
            lower.resize(lower.size() - ext_str.size());
            break;
        }
    }
    return lower;
}

std::filesystem::path OotPackScanner::ResolvePackRoot(const std::filesystem::path& root) {
    if (LooksLikeSohPackRoot(root)) {
        return root;
    }
    std::error_code ec;
    for (const auto& entry : std::filesystem::directory_iterator(root, ec)) {
        if (entry.is_directory(ec) && LooksLikeSohPackRoot(entry.path())) {
            return entry.path();
        }
    }
    return root;
}

void OotPackScanner::Clear() noexcept {
    effective_root_.clear();
    has_manifest_ = false;
    entries_.clear();
    by_resource_path_.clear();
    by_stem_.clear();
    category_counts_.clear();
}

size_t OotPackScanner::ScanDirectory(const std::filesystem::path& root) {
    Clear();

    std::error_code ec;
    if (!std::filesystem::is_directory(root, ec)) {
        return 0;
    }

    effective_root_ = ResolvePackRoot(root);
    has_manifest_ = std::filesystem::is_regular_file(effective_root_ / "manifest.json", ec);

    for (const auto& dir_entry : std::filesystem::recursive_directory_iterator(effective_root_, ec)) {
        if (ec) {
            break;
        }
        if (!dir_entry.is_regular_file(ec)) {
            continue;
        }

        const std::filesystem::path& full_path = dir_entry.path();
        const std::string ext_lower = ToLower(full_path.extension().string());
        if (!IsSupportedTextureExt(ext_lower)) {
            continue;
        }

        const std::filesystem::path rel_path = std::filesystem::relative(full_path, effective_root_, ec);
        if (ec) {
            continue;
        }

        std::string rel_generic = rel_path.generic_string();
        // Strip extension from resource path
        if (rel_generic.size() > ext_lower.size()) {
            rel_generic.resize(rel_generic.size() - ext_lower.size());
        }

        const std::string stem = full_path.stem().string();
        std::string category = "root";
        const size_t slash = rel_generic.find('/');
        if (slash != std::string::npos && slash > 0) {
            category = rel_generic.substr(0, slash);
        }

        const size_t idx = entries_.size();
        OotTextureEntry tex{};
        tex.resource_path = rel_generic;
        tex.stem = stem;
        tex.category = category;
        tex.extension = ext_lower;
        tex.full_path = full_path;
        entries_.push_back(std::move(tex));

        by_resource_path_[NormalizeResourceKey(rel_generic)] = idx;
        by_stem_[ToLower(stem)].push_back(idx);
        category_counts_[category]++;
    }

    return entries_.size();
}

const OotTextureEntry* OotPackScanner::FindByResourcePath(
    const std::string& resource_path) const noexcept {
    const auto it = by_resource_path_.find(NormalizeResourceKey(resource_path));
    if (it == by_resource_path_.end()) {
        return nullptr;
    }
    return &entries_[it->second];
}

const OotTextureEntry* OotPackScanner::FindByStem(const std::string& stem) const noexcept {
    const auto it = by_stem_.find(ToLower(stem));
    if (it == by_stem_.end() || it->second.empty()) {
        return nullptr;
    }
    return &entries_[it->second.front()];
}

std::vector<const OotTextureEntry*> OotPackScanner::FindAllByStem(const std::string& stem) const {
    std::vector<const OotTextureEntry*> out;
    const auto it = by_stem_.find(ToLower(stem));
    if (it == by_stem_.end()) {
        return out;
    }
    out.reserve(it->second.size());
    for (const size_t idx : it->second) {
        out.push_back(&entries_[idx]);
    }
    return out;
}

} // namespace primevr::assets
