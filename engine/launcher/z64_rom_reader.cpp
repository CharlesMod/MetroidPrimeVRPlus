#include "z64_rom_reader.hpp"

#include <algorithm>
#include <cctype>
#include <cstring>
#include <fstream>

namespace primevr::launcher {
namespace {

inline uint32_t ReadBe32(const uint8_t* p) noexcept {
    return (static_cast<uint32_t>(p[0]) << 24) |
           (static_cast<uint32_t>(p[1]) << 16) |
           (static_cast<uint32_t>(p[2]) << 8) |
           static_cast<uint32_t>(p[3]);
}

std::string ExtractTrimmedAscii(const uint8_t* p, size_t max_len) {
    std::string out;
    out.reserve(max_len);
    for (size_t i = 0; i < max_len; ++i) {
        const uint8_t ch = p[i];
        if (ch == 0) {
            break;
        }
        out.push_back(static_cast<char>(ch));
    }
    while (!out.empty() &&
           (out.back() == ' ' || out.back() == '\t' || out.back() == '\r' || out.back() == '\n')) {
        out.pop_back();
    }
    return out;
}

} // namespace

bool N64RomHeader::IsOcarinaOfTime() const noexcept {
    if (!valid || game_code.size() != 4) {
        return false;
    }
    // Standard N64 OoT codes: CZLE (USA), CZLJ (JPN), CZLP (PAL); NZL* for GC/MQ variants.
    return (game_code[0] == 'C' || game_code[0] == 'N') &&
           game_code[1] == 'Z' && game_code[2] == 'L';
}

const char* N64RomHeader::FormatName() const noexcept {
    return Z64RomReader::FormatToString(format);
}

const char* Z64RomReader::FormatToString(N64RomFormat fmt) noexcept {
    switch (fmt) {
    case N64RomFormat::BigEndianZ64:
        return "Big-Endian (.z64)";
    case N64RomFormat::ByteSwappedV64:
        return "Byte-Swapped (.v64)";
    case N64RomFormat::LittleEndianN64:
        return "Little-Endian (.n64)";
    case N64RomFormat::Unknown:
    default:
        return "Unknown";
    }
}

N64RomFormat Z64RomReader::DetectFormat(const uint8_t* raw_header, size_t size) noexcept {
    if (raw_header == nullptr || size < 4) {
        return N64RomFormat::Unknown;
    }
    const uint32_t magic = ReadBe32(raw_header);
    if (magic == kMagicZ64) {
        return N64RomFormat::BigEndianZ64;
    }
    if (magic == kMagicV64) {
        return N64RomFormat::ByteSwappedV64;
    }
    if (magic == kMagicN64) {
        return N64RomFormat::LittleEndianN64;
    }
    return N64RomFormat::Unknown;
}

bool Z64RomReader::NormalizeHeaderBytes(const uint8_t* raw_header,
                                        size_t size,
                                        std::array<uint8_t, kHeaderSize>& out_be,
                                        N64RomFormat& out_format) noexcept {
    out_format = DetectFormat(raw_header, size);
    if (out_format == N64RomFormat::Unknown || size < kHeaderSize) {
        return false;
    }

    switch (out_format) {
    case N64RomFormat::BigEndianZ64:
        std::memcpy(out_be.data(), raw_header, kHeaderSize);
        return true;

    case N64RomFormat::ByteSwappedV64:
        for (size_t i = 0; i < kHeaderSize; i += 2) {
            out_be[i] = raw_header[i + 1];
            out_be[i + 1] = raw_header[i];
        }
        return true;

    case N64RomFormat::LittleEndianN64:
        for (size_t i = 0; i < kHeaderSize; i += 4) {
            out_be[i] = raw_header[i + 3];
            out_be[i + 1] = raw_header[i + 2];
            out_be[i + 2] = raw_header[i + 1];
            out_be[i + 3] = raw_header[i];
        }
        return true;

    case N64RomFormat::Unknown:
    default:
        return false;
    }
}

N64RomHeader Z64RomReader::ParseHeaderBuffer(const uint8_t* data,
                                             size_t size,
                                             uint64_t total_file_size) {
    N64RomHeader header{};
    header.file_size_bytes = total_file_size;

    if (data == nullptr || size < kHeaderSize) {
        return header;
    }

    header.raw_magic = ReadBe32(data);
    std::array<uint8_t, kHeaderSize> be{};
    N64RomFormat fmt = N64RomFormat::Unknown;
    if (!NormalizeHeaderBytes(data, size, be, fmt)) {
        return header;
    }

    header.format = fmt;
    header.pi_bsd_magic = ReadBe32(be.data() + 0x00);
    header.clock_rate = ReadBe32(be.data() + 0x04);
    header.entry_point = ReadBe32(be.data() + 0x08);
    header.release_offset = ReadBe32(be.data() + 0x0C);
    header.crc1 = ReadBe32(be.data() + 0x10);
    header.crc2 = ReadBe32(be.data() + 0x14);
    header.internal_title = ExtractTrimmedAscii(be.data() + 0x20, 20);
    header.game_code = ExtractTrimmedAscii(be.data() + 0x3B, 4);
    header.revision = be[0x3F];
    header.valid = (header.pi_bsd_magic == kMagicZ64);
    return header;
}

N64RomHeader Z64RomReader::ReadFile(const std::filesystem::path& rom_path,
                                    std::string* error_out) {
    N64RomHeader header{};
    std::error_code ec;
    if (!std::filesystem::is_regular_file(rom_path, ec)) {
        if (error_out) {
            *error_out = "ROM file not found: " + rom_path.string();
        }
        return header;
    }

    const uint64_t file_size = std::filesystem::file_size(rom_path, ec);
    if (ec || file_size < kHeaderSize) {
        if (error_out) {
            *error_out = "ROM file is too small (< 64 bytes) or unreadable: " + rom_path.string();
        }
        return header;
    }

    std::ifstream ifs(rom_path, std::ios::binary);
    if (!ifs) {
        if (error_out) {
            *error_out = "Failed to open ROM file: " + rom_path.string();
        }
        return header;
    }

    std::array<uint8_t, kHeaderSize> raw{};
    ifs.read(reinterpret_cast<char*>(raw.data()), static_cast<std::streamsize>(raw.size()));
    if (ifs.gcount() != static_cast<std::streamsize>(raw.size())) {
        if (error_out) {
            *error_out = "Failed to read 64-byte N64 header from: " + rom_path.string();
        }
        return header;
    }

    header = ParseHeaderBuffer(raw.data(), raw.size(), file_size);
    if (!header.valid && error_out) {
        *error_out = "Unrecognized N64 PI BSD magic in: " + rom_path.string();
    }
    return header;
}

} // namespace primevr::launcher
