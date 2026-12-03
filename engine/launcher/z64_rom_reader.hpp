#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string>

namespace primevr::launcher {

enum class N64RomFormat : uint8_t {
    Unknown = 0,
    BigEndianZ64,    // 0x80371240 (.z64 native N64 big-endian)
    ByteSwappedV64,  // 0x37804012 (.v64 16-bit byte-swapped)
    LittleEndianN64, // 0x40123780 (.n64 32-bit word-swapped)
};

struct N64RomHeader {
    N64RomFormat format = N64RomFormat::Unknown;
    uint32_t pi_bsd_magic = 0;   // Normalized big-endian PI BSD magic (0x80371240)
    uint32_t raw_magic = 0;      // Raw first 4 bytes as big-endian u32
    uint32_t clock_rate = 0;     // Offset 0x04
    uint32_t entry_point = 0;    // Offset 0x08
    uint32_t release_offset = 0; // Offset 0x0C
    uint32_t crc1 = 0;           // Offset 0x10
    uint32_t crc2 = 0;           // Offset 0x14
    std::string internal_title;  // Offset 0x20 (20 bytes, trailing spaces/NUL trimmed)
    std::string game_code;       // Offset 0x3B (4 ASCII chars, e.g. "CZLE")
    uint8_t revision = 0;        // Offset 0x3F (e.g. 2 for v1.2)
    uint64_t file_size_bytes = 0;
    bool valid = false;

    bool IsOcarinaOfTime() const noexcept;
    const char* FormatName() const noexcept;
};

// Cross-platform N64 ROM header validator supporting .z64, .v64, and .n64 layouts.
class Z64RomReader {
public:
    static constexpr size_t kHeaderSize = 64;
    static constexpr uint32_t kMagicZ64 = 0x80371240U;
    static constexpr uint32_t kMagicV64 = 0x37804012U;
    static constexpr uint32_t kMagicN64 = 0x40123780U;

    static const char* FormatToString(N64RomFormat fmt) noexcept;

    // Detects N64 byte-order format from the first 4 bytes of a ROM header.
    static N64RomFormat DetectFormat(const uint8_t* raw_header, size_t size) noexcept;

    // Normalizes a 64-byte raw N64 ROM header into canonical big-endian (.z64) byte order.
    static bool NormalizeHeaderBytes(const uint8_t* raw_header,
                                     size_t size,
                                     std::array<uint8_t, kHeaderSize>& out_be,
                                     N64RomFormat& out_format) noexcept;

    // Parses an in-memory ROM header buffer (at least 64 bytes).
    static N64RomHeader ParseHeaderBuffer(const uint8_t* data,
                                          size_t size,
                                          uint64_t total_file_size = 0);

    // Opens a ROM file on disk, validates its 64-byte header, and returns parsed metadata.
    static N64RomHeader ReadFile(const std::filesystem::path& rom_path,
                                 std::string* error_out = nullptr);
};

} // namespace primevr::launcher
