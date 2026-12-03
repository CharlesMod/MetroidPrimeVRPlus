#pragma once

#include "ciso_reader.hpp"

#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace primevr::prime {

struct PakNamedResource {
    std::array<char, 4> fourcc{};
    uint32_t asset_id = 0;
    std::string name;

    std::string FourCCString() const {
        return std::string(fourcc.data(), fourcc.size());
    }
};

struct PakResourceEntry {
    uint32_t compressed = 0;    // 0 = uncompressed, 1 = compressed
    std::array<char, 4> fourcc{};
    uint32_t asset_id = 0;
    uint32_t size = 0;
    uint32_t offset = 0;        // Byte offset relative to start of .pak file

    std::string FourCCString() const {
        return std::string(fourcc.data(), fourcc.size());
    }
};

struct TxtrHeader {
    uint32_t format = 0;        // Retro TXTR format (0=I4 .. 10=CMPR)
    uint16_t width = 0;
    uint16_t height = 0;
    uint32_t mipmap_count = 0;
};

// Returns human-readable name for a Retro Studios TXTR format enum value.
const char* TxtrFormatName(uint32_t format) noexcept;

// Retro Studios Metroid Prime 1 (.pak) archive reader.
// Streams headers directly from a CisoDiscReader without loading the full .pak into RAM.
class PakArchiveReader {
public:
    static constexpr uint32_t kPrime1PakVersion = 0x00030005u;

    PakArchiveReader() = default;

    // Parses the .pak header, named resource table, and full resource table from disc.
    bool Parse(const CisoDiscReader& disc, const FstFileEntry& pak_file);
    bool Parse(const CisoDiscReader& disc, uint64_t pak_disc_offset, uint64_t pak_size);

    void Clear() noexcept;

    uint32_t Version() const noexcept { return version_; }
    uint64_t PakDiscOffset() const noexcept { return pak_disc_offset_; }
    uint64_t PakSize() const noexcept { return pak_size_; }

    const std::vector<PakNamedResource>& NamedResources() const noexcept {
        return named_resources_;
    }
    const std::vector<PakResourceEntry>& Resources() const noexcept {
        return resources_;
    }

    // Returns total number of resources matching a 4-char FourCC (e.g. "TXTR", "CMDL", "MREA").
    size_t CountByFourCC(std::string_view fourcc) const noexcept;

    // Returns all resource entries matching a 4-char FourCC.
    std::vector<const PakResourceEntry*> FindByFourCC(std::string_view fourcc) const;

    // Looks up a resource by its 32-bit Retro asset ID.
    const PakResourceEntry* FindByAssetId(uint32_t asset_id) const noexcept;

    // Returns summary map of FourCC -> count across all resources in this .pak.
    const std::unordered_map<std::string, size_t>& FourCCCounts() const noexcept {
        return fourcc_counts_;
    }

    // Reads raw bytes of a resource straight from the disc.
    bool ReadResourceRaw(const CisoDiscReader& disc,
                         const PakResourceEntry& entry,
                         std::vector<uint8_t>& out) const;

    // Reads the 12-byte big-endian TXTR header (format, width, height, mipmap_count)
    // for an uncompressed TXTR resource straight from the disc.
    // Returns false if the entry is not TXTR, is compressed, or is out of bounds.
    bool ReadTxtrHeader(const CisoDiscReader& disc,
                        const PakResourceEntry& entry,
                        TxtrHeader& out) const;

    const std::string& LastError() const noexcept { return last_error_; }

private:
    uint32_t version_ = 0;
    uint64_t pak_disc_offset_ = 0;
    uint64_t pak_size_ = 0;

    std::vector<PakNamedResource> named_resources_;
    std::vector<PakResourceEntry> resources_;
    std::unordered_map<std::string, size_t> fourcc_counts_;
    std::unordered_map<std::string, std::vector<size_t>> by_fourcc_;
    std::unordered_map<uint32_t, size_t> by_asset_id_;
    mutable std::string last_error_;
};

} // namespace primevr::prime
