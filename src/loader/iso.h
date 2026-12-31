// Read-only disc image reader for PS2 programs: ISO9660 (CD/hybrid images) and
// UDF 1.02 / 2.01 (PS2 DVD images). Also understands raw 2352-byte sector dumps
// (Mode 1 / Mode 2 Form 1) in addition to plain 2048-byte .iso images.
#pragma once
#include "../common.h"
#include <fstream>
#include <functional>
#include <string>
#include <utility>
#include <vector>

class IsoImage {
public:
    IsoImage() = default;
    ~IsoImage();
    IsoImage(const IsoImage&) = delete;
    IsoImage& operator=(const IsoImage&) = delete;

    bool open(const std::string& path);
    void close();
    bool is_open() const { return file_.is_open(); }
    u64 size() const { return size_; }

    // Read a single file (path relative to the disc root, e.g. "SYSTEM.CNF").
    bool load_file(const std::string& path, std::vector<u8>& out);

    // Read up to `size` bytes starting at byte `offset` of a file without loading the
    // whole file into memory (PS2 streaming archives can be several gigabytes).
    // `out` receives the bytes actually available (at most `size`).
    bool load_file_range(const std::string& path, u64 offset, u64 size, std::vector<u8>& out);

    // Size of a regular file without loading its contents.
    bool file_size(const std::string& path, u64& out);

    // Parse SYSTEM.CNF and return the BOOT2 path (e.g. "SLUS_123.45"), or empty.
    std::string boot_elf_path();

    const std::string& error() const { return error_; }

    // Optional log sink (one complete line per call, including the trailing '\n').
    // The frontends wire this into the machine log so disc detection and file
    // reads end up in manta.log next to the guest kernel messages.
    using LogSink = std::function<void(const std::string&)>;
    void set_log(LogSink sink) { log_ = std::move(sink); }

    // Human-readable filesystem / layout information, for logs and the UI.
    const char* format_name() const;
    u32 sector_size() const { return raw_sector_size_; }
    bool has_raw_sectors() const { return raw_sector_size_ != 2048; }

private:
    enum class Primary { kNone, kIso, kUdf };

    struct IsoEntry {
        std::string name;
        u32 lba = 0;
        u32 size = 0;
        bool dir = false;
    };

    struct UdfPartition {
        u16 number = 0;
        u32 start = 0;
        u32 length = 0;
    };

    struct UdfNode {
        u32 block = 0;        // ICB logical block inside the partition
        u32 icb_len = 0;      // ICB extent length in bytes
        u16 part_ref = 0;     // partition reference number (index in LVD map table)
        u8 file_type = 0;     // UDF ICB file type (4 = directory, 5 = regular file)
        u64 size = 0;         // InformationLength
    };

    struct UdfDirEntry {
        std::string name;
        UdfNode node;
        bool dir = false;
    };

    struct UdfExtent {
        u32 block = 0;
        u16 part_ref = 0;
        u32 len = 0;
        u8 type = 0;          // 0 = recorded, 1 = allocated/not recorded, 2 = sparse
    };

    void log_line(const char* fmt, ...);

    // Low-level sector access.
    bool read_phys(u64 off, void* buf, size_t len);
    bool read_logical(u64 off, void* buf, size_t len);
    u64 logical_size() const;
    static std::string normalize(const std::string& path);

    // Filesystem probing.
    bool try_layout(u32 raw_sector_size, u32 data_offset, std::string& err);

    // ISO9660.
    bool init_iso(std::string& err);
    bool iso_read_dir(u32 lba, u32 size, std::vector<IsoEntry>& out);
    bool iso_find(const std::string& path, IsoEntry& out);
    bool iso_load(const std::string& path, std::vector<u8>& out, std::string& err);
    bool iso_load_range(const std::string& path, u64 offset, u64 size, std::vector<u8>& out,
                        std::string& err);

    // UDF.
    bool init_udf(std::string& err);
    bool udf_read_contiguous(u16 part_ref, u32 block, u64 len, void* dst);
    bool udf_decode_ads(u32 ad_type, u16 icb_part, const u8* ads, size_t ads_len,
                        std::vector<UdfExtent>& out, int depth);
    bool udf_load_vds(u64 loc, u64 byte_len, std::vector<u8>& lvd, std::string& err);
    bool udf_configure(u64 loc, u64 byte_len, std::string& err);
    bool udf_read_icb(const UdfNode& icb, UdfNode& out, std::vector<u8>* content);
    bool udf_list_dir(const UdfNode& dir, std::vector<UdfDirEntry>& out);
    bool udf_find(const std::string& path, UdfNode& out);
    bool udf_load(const std::string& path, std::vector<u8>& out, std::string& err);
    bool udf_load_range(const UdfNode& node, u64 offset, u64 size, std::vector<u8>& out);
    bool udf_load_range_path(const std::string& path, u64 offset, u64 size, std::vector<u8>& out,
                             std::string& err);

    std::ifstream file_;
    u64 size_ = 0;
    u32 raw_sector_size_ = 2048;  // bytes per physical sector in the image file
    u32 data_offset_ = 0;         // offset of the 2048-byte user data in a raw sector
    bool iso_ok_ = false;
    bool udf_ok_ = false;
    Primary primary_ = Primary::kNone;

    // ISO9660 state.
    u32 root_lba_ = 0, root_size_ = 0;

    // UDF state.
    std::vector<UdfPartition> udf_parts_;
    std::vector<u16> udf_ref_to_part_;  // LVD partition map index -> partition number
    UdfNode udf_root_;

    std::string error_;
    LogSink log_;
};
