#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace primevr::prime {

struct DiscHeader {
    std::string game_id;        // 6-byte GameCube Game ID (e.g. "GM8E01")
    uint8_t disc_number = 0;    // Offset 0x0006
    uint8_t revision = 0;       // Offset 0x0007
    uint32_t gc_magic = 0;      // Offset 0x001C (expected 0xC2339F3D for GameCube)
    std::string title;          // Null-terminated title at offset 0x0020
    uint32_t dol_offset = 0;    // Offset 0x0420 (big-endian)
    uint32_t fst_offset = 0;    // Offset 0x0424 (big-endian)
    uint32_t fst_size = 0;      // Offset 0x0428 (big-endian)
    uint32_t fst_max_size = 0;  // Offset 0x042C (big-endian)
};

struct FstFileEntry {
    std::string path;           // Relative path inside disc FST (e.g. "Metroid1.pak")
    uint32_t disc_offset = 0;   // Logical byte offset on disc
    uint32_t size = 0;          // File size in bytes
};

// Cross-platform GameCube CISO / raw ISO+GCM disc reader with FST parser.
class CisoDiscReader {
public:
    static constexpr size_t kCisoHeaderSize = 0x8000;
    static constexpr size_t kCisoMapSize = 32760;
    static constexpr uint32_t kGameCubeMagic = 0xC2339F3Du;

    CisoDiscReader() = default;
    ~CisoDiscReader() = default;

    CisoDiscReader(const CisoDiscReader&) = delete;
    CisoDiscReader& operator=(const CisoDiscReader&) = delete;
    CisoDiscReader(CisoDiscReader&&) noexcept = default;
    CisoDiscReader& operator=(CisoDiscReader&&) noexcept = default;

    // Opens a .ciso or raw .iso/.gcm image, parses the disc header and FST.
    bool Open(const std::filesystem::path& path);
    void Close() noexcept;

    bool IsOpen() const noexcept { return is_open_; }
    bool IsCiso() const noexcept { return is_ciso_; }
    uint32_t BlockSize() const noexcept { return block_size_; }
    uint64_t LogicalDiscSize() const noexcept { return logical_size_; }
    uint64_t PhysicalFileSize() const noexcept { return physical_size_; }
    uint32_t PresentBlockCount() const noexcept { return present_block_count_; }

    const DiscHeader& Header() const noexcept { return header_; }
    const std::vector<FstFileEntry>& Files() const noexcept { return files_; }

    // Reads `size` bytes starting at `logical_offset` into `dst`.
    // Sparse (unmapped) CISO blocks are zero-filled.
    bool ReadLogical(uint64_t logical_offset, void* dst, size_t size) const;

    // Finds a file in the parsed FST by relative path (case-insensitive fallback,
    // leading '/' ignored).
    const FstFileEntry* FindFile(std::string_view path) const noexcept;

    // Convenience helper to read an entire FST file into memory.
    bool ReadFile(const FstFileEntry& entry, std::vector<uint8_t>& out) const;

    const std::string& LastError() const noexcept { return last_error_; }

private:
    bool ParseDiscHeader();
    bool ParseFst();

    mutable std::ifstream file_;
    bool is_open_ = false;
    bool is_ciso_ = false;
    uint32_t block_size_ = 0;
    uint64_t logical_size_ = 0;
    uint64_t physical_size_ = 0;
    uint32_t present_block_count_ = 0;

    // Maps logical block index -> physical block index, or -1 for sparse zero block.
    std::vector<int32_t> block_to_phys_;

    DiscHeader header_{};
    std::vector<FstFileEntry> files_;
    mutable std::string last_error_;
};

} // namespace primevr::prime
