#include "ciso_reader.hpp"

#include <algorithm>
#include <cctype>
#include <cstring>

namespace primevr::prime {
namespace {

uint32_t ReadLE32(const uint8_t* p) noexcept {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

uint32_t ReadBE32(const uint8_t* p) noexcept {
    return (static_cast<uint32_t>(p[0]) << 24) |
           (static_cast<uint32_t>(p[1]) << 16) |
           (static_cast<uint32_t>(p[2]) << 8) |
           static_cast<uint32_t>(p[3]);
}

uint32_t ReadBE24(const uint8_t* p) noexcept {
    return (static_cast<uint32_t>(p[0]) << 16) |
           (static_cast<uint32_t>(p[1]) << 8) |
           static_cast<uint32_t>(p[2]);
}

std::string_view StripLeadingSlashes(std::string_view s) noexcept {
    while (!s.empty() && (s.front() == '/' || s.front() == '\\')) {
        s.remove_prefix(1);
    }
    return s;
}

bool EqualsIgnoreCase(std::string_view a, std::string_view b) noexcept {
    if (a.size() != b.size()) {
        return false;
    }
    for (size_t i = 0; i < a.size(); ++i) {
        const unsigned char ca = static_cast<unsigned char>(a[i]);
        const unsigned char cb = static_cast<unsigned char>(b[i]);
        if (std::tolower(ca) != std::tolower(cb)) {
            return false;
        }
    }
    return true;
}

} // namespace

void CisoDiscReader::Close() noexcept {
    if (file_.is_open()) {
        file_.close();
    }
    is_open_ = false;
    is_ciso_ = false;
    block_size_ = 0;
    logical_size_ = 0;
    physical_size_ = 0;
    present_block_count_ = 0;
    block_to_phys_.clear();
    header_ = {};
    files_.clear();
    last_error_.clear();
}

bool CisoDiscReader::Open(const std::filesystem::path& path) {
    Close();

    std::error_code ec;
    const auto fsize = std::filesystem::file_size(path, ec);
    if (ec || fsize < 0x0440) {
        last_error_ = "Failed to stat disc image or file too small: " + path.string();
        return false;
    }
    physical_size_ = static_cast<uint64_t>(fsize);

    file_.open(path, std::ios::binary);
    if (!file_.is_open()) {
        last_error_ = "Failed to open disc image: " + path.string();
        return false;
    }

    // Check magic bytes to distinguish CISO vs raw ISO/GCM.
    uint8_t magic[4] = {};
    file_.seekg(0, std::ios::beg);
    file_.read(reinterpret_cast<char*>(magic), sizeof(magic));
    if (!file_) {
        last_error_ = "Failed to read disc magic bytes";
        Close();
        return false;
    }

    if (std::memcmp(magic, "CISO", 4) == 0) {
        if (physical_size_ < kCisoHeaderSize) {
            last_error_ = "Truncated CISO header";
            Close();
            return false;
        }

        std::vector<uint8_t> ciso_hdr(kCisoHeaderSize);
        file_.seekg(0, std::ios::beg);
        file_.read(reinterpret_cast<char*>(ciso_hdr.data()),
                   static_cast<std::streamsize>(ciso_hdr.size()));
        if (!file_) {
            last_error_ = "Failed to read full CISO header";
            Close();
            return false;
        }

        block_size_ = ReadLE32(ciso_hdr.data() + 4);
        if (block_size_ == 0 || (block_size_ & (block_size_ - 1)) != 0) {
            // Standard GameCube CISO uses power-of-two block sizes (typically 2 MiB);
            // still allow any non-zero block size >= 0x800 if ever encountered.
            if (block_size_ < 0x800) {
                last_error_ = "Invalid CISO block size";
                Close();
                return false;
            }
        }

        block_to_phys_.assign(kCisoMapSize, -1);
        uint32_t phys_index = 0;
        uint32_t last_present_block = 0;
        for (size_t i = 0; i < kCisoMapSize; ++i) {
            if (ciso_hdr[8 + i] == 1) {
                block_to_phys_[i] = static_cast<int32_t>(phys_index++);
                last_present_block = static_cast<uint32_t>(i);
            }
        }
        present_block_count_ = phys_index;
        is_ciso_ = true;
        logical_size_ = (phys_index > 0)
                            ? (static_cast<uint64_t>(last_present_block) + 1ULL) *
                                  static_cast<uint64_t>(block_size_)
                            : 0ULL;
    } else {
        is_ciso_ = false;
        block_size_ = 0;
        present_block_count_ = 0;
        logical_size_ = physical_size_;
    }

    is_open_ = true;

    if (!ParseDiscHeader()) {
        const std::string err = last_error_;
        Close();
        last_error_ = err;
        return false;
    }

    if (!ParseFst()) {
        const std::string err = last_error_;
        Close();
        last_error_ = err;
        return false;
    }

    return true;
}

bool CisoDiscReader::ReadLogical(uint64_t logical_offset, void* dst, size_t size) const {
    if (!is_open_) {
        last_error_ = "Disc reader is not open";
        return false;
    }
    if (size == 0) {
        return true;
    }
    if (dst == nullptr) {
        last_error_ = "Null destination buffer";
        return false;
    }

    auto* out = static_cast<uint8_t*>(dst);

    if (!is_ciso_) {
        if (logical_offset > physical_size_ || size > physical_size_ - logical_offset) {
            last_error_ = "Logical read out of raw ISO bounds";
            return false;
        }
        file_.clear();
        file_.seekg(static_cast<std::streamoff>(logical_offset), std::ios::beg);
        file_.read(reinterpret_cast<char*>(out), static_cast<std::streamsize>(size));
        if (!file_) {
            last_error_ = "Raw ISO read failed";
            return false;
        }
        return true;
    }

    size_t remaining = size;
    uint64_t cursor = logical_offset;
    size_t out_offset = 0;

    while (remaining > 0) {
        const uint64_t block_idx = cursor / block_size_;
        const uint64_t offset_in_block = cursor % block_size_;
        const size_t chunk = static_cast<size_t>(
            std::min<uint64_t>(remaining, static_cast<uint64_t>(block_size_) - offset_in_block));

        if (block_idx >= kCisoMapSize) {
            last_error_ = "Logical read exceeds CISO block map range";
            return false;
        }

        const int32_t phys_idx = block_to_phys_[static_cast<size_t>(block_idx)];
        if (phys_idx < 0) {
            // Sparse zero block
            std::memset(out + out_offset, 0, chunk);
        } else {
            const uint64_t phys_offset =
                static_cast<uint64_t>(kCisoHeaderSize) +
                static_cast<uint64_t>(phys_idx) * static_cast<uint64_t>(block_size_) +
                offset_in_block;

            if (phys_offset >= physical_size_) {
                // Past physical EOF (trimmed trailing zero bytes in final block)
                std::memset(out + out_offset, 0, chunk);
            } else {
                const size_t readable = static_cast<size_t>(
                    std::min<uint64_t>(chunk, physical_size_ - phys_offset));
                file_.clear();
                file_.seekg(static_cast<std::streamoff>(phys_offset), std::ios::beg);
                file_.read(reinterpret_cast<char*>(out + out_offset),
                           static_cast<std::streamsize>(readable));
                if (!file_) {
                    last_error_ = "CISO physical block read failed";
                    return false;
                }
                if (readable < chunk) {
                    std::memset(out + out_offset + readable, 0, chunk - readable);
                }
            }
        }

        cursor += chunk;
        out_offset += chunk;
        remaining -= chunk;
    }

    return true;
}

bool CisoDiscReader::ParseDiscHeader() {
    std::array<uint8_t, 0x0440> hdr{};
    if (!ReadLogical(0, hdr.data(), hdr.size())) {
        last_error_ = "Failed to read GameCube disc header";
        return false;
    }

    header_.game_id.assign(reinterpret_cast<const char*>(hdr.data()), 6);
    header_.disc_number = hdr[0x0006];
    header_.revision = hdr[0x0007];
    header_.gc_magic = ReadBE32(hdr.data() + 0x001C);

    // Null-terminated title starting at 0x0020 (up to 0x03FF)
    const char* title_ptr = reinterpret_cast<const char*>(hdr.data() + 0x0020);
    size_t title_len = 0;
    while (title_len < (0x0400 - 0x0020) && title_ptr[title_len] != '\0') {
        ++title_len;
    }
    header_.title.assign(title_ptr, title_len);

    header_.dol_offset = ReadBE32(hdr.data() + 0x0420);
    header_.fst_offset = ReadBE32(hdr.data() + 0x0424);
    header_.fst_size = ReadBE32(hdr.data() + 0x0428);
    header_.fst_max_size = ReadBE32(hdr.data() + 0x042C);

    if (header_.fst_offset == 0 || header_.fst_size < 12) {
        last_error_ = "Invalid FST offset or size in GameCube disc header";
        return false;
    }

    return true;
}

bool CisoDiscReader::ParseFst() {
    std::vector<uint8_t> fst(header_.fst_size);
    if (!ReadLogical(header_.fst_offset, fst.data(), fst.size())) {
        last_error_ = "Failed to read FST table from disc";
        return false;
    }

    // Root entry at index 0
    const uint8_t root_flags = fst[0];
    const uint32_t entry_count = ReadBE32(fst.data() + 8);
    if (root_flags != 1 || entry_count == 0) {
        last_error_ = "Malformed FST root entry";
        return false;
    }

    const uint64_t string_table_offset = static_cast<uint64_t>(entry_count) * 12ULL;
    if (string_table_offset > fst.size()) {
        last_error_ = "FST entry count exceeds FST byte size";
        return false;
    }

    struct DirFrame {
        std::string name;
        uint32_t next_index = 0;
    };
    std::vector<DirFrame> dir_stack;
    files_.clear();
    files_.reserve(entry_count);

    for (uint32_t i = 1; i < entry_count; ++i) {
        while (!dir_stack.empty() && i >= dir_stack.back().next_index) {
            dir_stack.pop_back();
        }

        const uint8_t* entry = fst.data() + static_cast<size_t>(i) * 12;
        const uint8_t flags = entry[0];
        const uint32_t name_off = ReadBE24(entry + 1);
        const uint32_t field1 = ReadBE32(entry + 4);
        const uint32_t field2 = ReadBE32(entry + 8);

        const uint64_t abs_name_off = string_table_offset + name_off;
        if (abs_name_off >= fst.size()) {
            last_error_ = "FST name offset out of bounds";
            return false;
        }

        const char* name_cstr = reinterpret_cast<const char*>(fst.data() + abs_name_off);
        const size_t max_len = fst.size() - static_cast<size_t>(abs_name_off);
        const void* nul = std::memchr(name_cstr, '\0', max_len);
        const size_t name_len =
            nul ? static_cast<size_t>(static_cast<const char*>(nul) - name_cstr) : max_len;
        std::string name(name_cstr, name_len);

        if (flags == 1) {
            // Directory entry: field2 is exclusive end index
            dir_stack.push_back(DirFrame{std::move(name), field2});
        } else if (flags == 0) {
            std::string full_path;
            for (const auto& d : dir_stack) {
                full_path += d.name;
                full_path.push_back('/');
            }
            full_path += name;

            FstFileEntry fe{};
            fe.path = std::move(full_path);
            fe.disc_offset = field1;
            fe.size = field2;
            files_.push_back(std::move(fe));
        }
    }

    return true;
}

const FstFileEntry* CisoDiscReader::FindFile(std::string_view path) const noexcept {
    const std::string_view target = StripLeadingSlashes(path);
    for (const auto& f : files_) {
        if (f.path == target) {
            return &f;
        }
    }
    for (const auto& f : files_) {
        if (EqualsIgnoreCase(f.path, target)) {
            return &f;
        }
    }
    return nullptr;
}

bool CisoDiscReader::ReadFile(const FstFileEntry& entry, std::vector<uint8_t>& out) const {
    out.resize(entry.size);
    if (entry.size == 0) {
        return true;
    }
    return ReadLogical(entry.disc_offset, out.data(), entry.size);
}

} // namespace primevr::prime
