#include "pak_reader.hpp"

#include <cstring>

namespace primevr::prime {
namespace {

uint16_t ReadBE16(const uint8_t* p) noexcept {
    return static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8) |
                                 static_cast<uint16_t>(p[1]));
}

uint32_t ReadBE32(const uint8_t* p) noexcept {
    return (static_cast<uint32_t>(p[0]) << 24) |
           (static_cast<uint32_t>(p[1]) << 16) |
           (static_cast<uint32_t>(p[2]) << 8) |
           static_cast<uint32_t>(p[3]);
}

} // namespace

const char* TxtrFormatName(uint32_t format) noexcept {
    switch (format) {
        case 0: return "I4";
        case 1: return "I8";
        case 2: return "IA4";
        case 3: return "IA8";
        case 4: return "C4";
        case 5: return "C8";
        case 6: return "C14X2";
        case 7: return "RGB565";
        case 8: return "RGB5A3";
        case 9: return "RGBA8";
        case 10: return "CMPR";
        default: return "Unknown";
    }
}

void PakArchiveReader::Clear() noexcept {
    version_ = 0;
    pak_disc_offset_ = 0;
    pak_size_ = 0;
    named_resources_.clear();
    resources_.clear();
    fourcc_counts_.clear();
    by_fourcc_.clear();
    by_asset_id_.clear();
    last_error_.clear();
}

bool PakArchiveReader::Parse(const CisoDiscReader& disc, const FstFileEntry& pak_file) {
    return Parse(disc, pak_file.disc_offset, pak_file.size);
}

bool PakArchiveReader::Parse(const CisoDiscReader& disc,
                             uint64_t pak_disc_offset,
                             uint64_t pak_size) {
    Clear();

    if (!disc.IsOpen()) {
        last_error_ = "Disc reader is not open";
        return false;
    }
    if (pak_size < 16) {
        last_error_ = "PAK file too small";
        return false;
    }

    pak_disc_offset_ = pak_disc_offset;
    pak_size_ = pak_size;

    uint8_t header_buf[12] = {};
    if (!disc.ReadLogical(pak_disc_offset_, header_buf, sizeof(header_buf))) {
        last_error_ = "Failed to read PAK header: " + disc.LastError();
        return false;
    }

    version_ = ReadBE32(header_buf + 0);
    // bytes 4..7 are unused padding (expected 0)
    const uint32_t named_count = ReadBE32(header_buf + 8);

    if (version_ != kPrime1PakVersion) {
        last_error_ = "Unsupported PAK version (expected 0x00030005)";
        return false;
    }

    uint64_t cursor = 12;

    // Parse named resource table
    named_resources_.reserve(named_count);
    for (uint32_t i = 0; i < named_count; ++i) {
        if (cursor + 12 > pak_size_) {
            last_error_ = "Truncated PAK named resource table";
            Clear();
            return false;
        }
        uint8_t entry_hdr[12] = {};
        if (!disc.ReadLogical(pak_disc_offset_ + cursor, entry_hdr, sizeof(entry_hdr))) {
            last_error_ = "Failed to read PAK named resource entry";
            Clear();
            return false;
        }
        cursor += 12;

        PakNamedResource named{};
        std::memcpy(named.fourcc.data(), entry_hdr + 0, 4);
        named.asset_id = ReadBE32(entry_hdr + 4);
        const uint32_t name_len = ReadBE32(entry_hdr + 8);

        if (cursor + name_len > pak_size_) {
            last_error_ = "PAK named resource name exceeds archive size";
            Clear();
            return false;
        }

        named.name.resize(name_len);
        if (name_len > 0) {
            if (!disc.ReadLogical(pak_disc_offset_ + cursor, named.name.data(), name_len)) {
                last_error_ = "Failed to read PAK named resource name";
                Clear();
                return false;
            }
            cursor += name_len;
        }

        named_resources_.push_back(std::move(named));
    }

    // Parse full resource table count
    if (cursor + 4 > pak_size_) {
        last_error_ = "Truncated PAK resource table count";
        Clear();
        return false;
    }
    uint8_t count_buf[4] = {};
    if (!disc.ReadLogical(pak_disc_offset_ + cursor, count_buf, sizeof(count_buf))) {
        last_error_ = "Failed to read PAK resource count";
        Clear();
        return false;
    }
    cursor += 4;
    const uint32_t resource_count = ReadBE32(count_buf);

    const uint64_t table_bytes = static_cast<uint64_t>(resource_count) * 20ULL;
    if (cursor + table_bytes > pak_size_) {
        last_error_ = "PAK resource table exceeds archive size";
        Clear();
        return false;
    }

    // Read the entire resource table in one logical read for speed.
    std::vector<uint8_t> table_buf(static_cast<size_t>(table_bytes));
    if (table_bytes > 0) {
        if (!disc.ReadLogical(pak_disc_offset_ + cursor, table_buf.data(), table_buf.size())) {
            last_error_ = "Failed to read PAK resource table";
            Clear();
            return false;
        }
    }

    resources_.reserve(resource_count);
    by_asset_id_.reserve(resource_count);

    for (uint32_t i = 0; i < resource_count; ++i) {
        const uint8_t* p = table_buf.data() + static_cast<size_t>(i) * 20;
        PakResourceEntry entry{};
        entry.compressed = ReadBE32(p + 0);
        std::memcpy(entry.fourcc.data(), p + 4, 4);
        entry.asset_id = ReadBE32(p + 8);
        entry.size = ReadBE32(p + 12);
        entry.offset = ReadBE32(p + 16);

        const std::string fcc = entry.FourCCString();
        const size_t idx = resources_.size();
        resources_.push_back(entry);

        fourcc_counts_[fcc]++;
        by_fourcc_[fcc].push_back(idx);
        by_asset_id_.emplace(entry.asset_id, idx);
    }

    return true;
}

size_t PakArchiveReader::CountByFourCC(std::string_view fourcc) const noexcept {
    const auto it = fourcc_counts_.find(std::string(fourcc));
    return (it != fourcc_counts_.end()) ? it->second : 0;
}

std::vector<const PakResourceEntry*> PakArchiveReader::FindByFourCC(
    std::string_view fourcc) const {
    std::vector<const PakResourceEntry*> result;
    const auto it = by_fourcc_.find(std::string(fourcc));
    if (it == by_fourcc_.end()) {
        return result;
    }
    result.reserve(it->second.size());
    for (size_t idx : it->second) {
        result.push_back(&resources_[idx]);
    }
    return result;
}

const PakResourceEntry* PakArchiveReader::FindByAssetId(uint32_t asset_id) const noexcept {
    const auto it = by_asset_id_.find(asset_id);
    if (it == by_asset_id_.end()) {
        return nullptr;
    }
    return &resources_[it->second];
}

bool PakArchiveReader::ReadResourceRaw(const CisoDiscReader& disc,
                                       const PakResourceEntry& entry,
                                       std::vector<uint8_t>& out) const {
    if (!disc.IsOpen()) {
        last_error_ = "Disc reader is not open";
        return false;
    }
    if (static_cast<uint64_t>(entry.offset) + static_cast<uint64_t>(entry.size) > pak_size_) {
        last_error_ = "PAK resource offset+size out of archive bounds";
        return false;
    }
    out.resize(entry.size);
    if (entry.size == 0) {
        return true;
    }
    if (!disc.ReadLogical(pak_disc_offset_ + entry.offset, out.data(), entry.size)) {
        last_error_ = "Failed to read PAK resource bytes: " + disc.LastError();
        return false;
    }
    return true;
}

bool PakArchiveReader::ReadTxtrHeader(const CisoDiscReader& disc,
                                      const PakResourceEntry& entry,
                                      TxtrHeader& out) const {
    if (std::memcmp(entry.fourcc.data(), "TXTR", 4) != 0) {
        last_error_ = "Resource entry is not a TXTR";
        return false;
    }
    if (entry.compressed != 0) {
        last_error_ = "TXTR resource is compressed";
        return false;
    }
    if (entry.size < 12 ||
        static_cast<uint64_t>(entry.offset) + 12ULL > pak_size_) {
        last_error_ = "TXTR resource too small or out of bounds";
        return false;
    }

    uint8_t hdr[12] = {};
    if (!disc.ReadLogical(pak_disc_offset_ + entry.offset, hdr, sizeof(hdr))) {
        last_error_ = "Failed to read TXTR header: " + disc.LastError();
        return false;
    }

    out.format = ReadBE32(hdr + 0);
    out.width = ReadBE16(hdr + 4);
    out.height = ReadBE16(hdr + 6);
    out.mipmap_count = ReadBE32(hdr + 8);
    return true;
}

} // namespace primevr::prime
