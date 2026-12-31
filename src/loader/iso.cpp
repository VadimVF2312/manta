#include "iso.h"
#include <algorithm>
#include <cctype>
#include <cstdarg>
#include <cstring>

namespace {

constexpr size_t kSectorSize = 2048;
constexpr u64 kMaxFileBytes = 64ull * 1024 * 1024;   // plenty for a PS2 ELF
constexpr u64 kMaxDirBytes = 16ull * 1024 * 1024;
constexpr u32 kMaxIcbBytes = 256u * 1024;
constexpr int kMaxAedDepth = 8;

// UDF descriptor tag identifiers (ECMA-167).
constexpr u16 kTagPvd = 0x0001;
constexpr u16 kTagAvdp = 0x0002;
constexpr u16 kTagPd = 0x0005;
constexpr u16 kTagLvd = 0x0006;
constexpr u16 kTagTd = 0x0008;
constexpr u16 kTagFsd = 0x0100;
constexpr u16 kTagFid = 0x0101;
constexpr u16 kTagAed = 0x0102;
constexpr u16 kTagFe = 0x0105;
constexpr u16 kTagEfe = 0x010A;

constexpr u8 kUdfFileDir = 4;
constexpr u8 kUdfFileRegular = 5;

inline u16 le16(const u8* p) { return (u16)(p[0] | ((u16)p[1] << 8)); }
inline u32 le32(const u8* p) {
    return (u32)p[0] | ((u32)p[1] << 8) | ((u32)p[2] << 16) | ((u32)p[3] << 24);
}
inline u64 le64(const u8* p) {
    return (u64)le32(p) | ((u64)le32(p + 4) << 32);
}

char up(char c) { return (char)std::toupper((unsigned char)c); }

bool ieq(const std::string& a, const std::string& b) {
    if (a.size() != b.size()) return false;
    for (size_t i = 0; i < a.size(); i++)
        if (up(a[i]) != up(b[i])) return false;
    return true;
}

std::string strip_version(std::string s) {
    size_t semi = s.find(';');
    if (semi != std::string::npos) s.resize(semi);
    while (!s.empty() && (s.back() == ' ' || s.back() == '.')) s.pop_back();
    return s;
}

std::string trim(const std::string& s) {
    size_t a = 0, b = s.size();
    while (a < b && (s[a] == ' ' || s[a] == '\t' || s[a] == '\r' || s[a] == '\n')) a++;
    while (b > a && (s[b - 1] == ' ' || s[b - 1] == '\t' || s[b - 1] == '\r' || s[b - 1] == '\n')) b--;
    return s.substr(a, b - a);
}

bool is_not_found(const std::string& s) {
    return s.find("not found") != std::string::npos;
}

// CRC-ITU-T (CRC-16/CCITT, polynomial 0x1021, initial value 0) as used by UDF
// descriptor tags (ECMA-167 3/7.2.4).
u16 udf_crc16(const u8* data, size_t len) {
    u16 crc = 0;
    for (size_t i = 0; i < len; i++) {
        crc ^= (u16)((u16)data[i] << 8);
        for (int b = 0; b < 8; b++)
            crc = (crc & 0x8000u) ? (u16)((u16)(crc << 1) ^ 0x1021u) : (u16)(crc << 1);
    }
    return crc;
}

// Validate a UDF descriptor tag: tag identifier, version (UDF 1.02 = 2,
// UDF 2.00+ = 3), tag location (when the caller knows where the descriptor
// should live), tag checksum and descriptor CRC over descCRCLength bytes.
bool udf_tag_valid(const u8* d, size_t avail, u16 expect, u32 expect_loc = 0xFFFFFFFFu) {
    if (avail < 16 || le16(d) != expect) return false;
    u16 ver = le16(d + 2);
    if (ver != 2 && ver != 3) return false;
    if (expect_loc != 0xFFFFFFFFu && le32(d + 12) != expect_loc) return false;
    u8 sum = 0;
    for (int i = 0; i < 16; i++)
        if (i != 4) sum = (u8)(sum + d[i]);
    if (sum != d[4]) return false;
    u16 crc_len = le16(d + 10);
    if ((size_t)crc_len > avail - 16) return false;
    return udf_crc16(d + 16, crc_len) == le16(d + 8);
}

// UDF file identifiers use OSTA CS0 compressed Unicode: the first byte is the
// compression ID (8 = one byte per character, 16 = big-endian UTF-16). We only
// keep printable ASCII; anything else becomes '?' (same as the Switch menu font).
std::string decode_udf_name(const u8* p, size_t len) {
    if (len < 1) return {};
    std::string out;
    u8 cmp = p[0];
    if (cmp == 8) {
        for (size_t i = 1; i < len; i++) {
            u8 c = p[i];
            if (c == 0) break;
            out.push_back(c >= 0x20 && c < 0x7F ? (char)c : '?');
        }
    } else if (cmp == 16) {
        for (size_t i = 1; i + 1 < len; i += 2) {
            u16 c = (u16)(((u16)p[i] << 8) | p[i + 1]);
            if (c == 0) break;
            if (c >= 0xD800 && c <= 0xDFFF) {
                // Surrogate pair: skip both code units, emit one placeholder.
                if (c <= 0xDBFF && i + 3 < len) i += 2;
                out.push_back('?');
            } else {
                out.push_back(c >= 0x20 && c < 0x7F ? (char)c : '?');
            }
        }
    }
    return out;
}

}  // namespace

void IsoImage::log_line(const char* fmt, ...) {
    if (!log_) return;
    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    std::vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    std::string line = "[iso] ";
    line += buf;
    line += '\n';
    log_(line);
}

IsoImage::~IsoImage() { close(); }

void IsoImage::close() {
    if (file_.is_open()) file_.close();
    size_ = 0;
    raw_sector_size_ = kSectorSize;
    data_offset_ = 0;
    iso_ok_ = false;
    udf_ok_ = false;
    primary_ = Primary::kNone;
    root_lba_ = root_size_ = 0;
    udf_parts_.clear();
    udf_ref_to_part_.clear();
    udf_root_ = UdfNode{};
}

const char* IsoImage::format_name() const {
    if (iso_ok_ && udf_ok_) return "ISO9660+UDF";
    if (udf_ok_) return "UDF";
    if (iso_ok_) return "ISO9660";
    return "none";
}

std::string IsoImage::normalize(const std::string& path) {
    std::string p = path;
    for (auto& c : p) {
        if (c == '\\') c = '/';
    }
    // Strip a leading "cdrom0:" style device prefix.
    size_t colon = p.find(':');
    if (colon != std::string::npos && colon < 16) p = p.substr(colon + 1);
    while (!p.empty() && p.front() == '/') p.erase(p.begin());
    while (!p.empty() && p.back() == '/') p.pop_back();
    return p;
}

u64 IsoImage::logical_size() const {
    if (raw_sector_size_ == kSectorSize) return size_;
    return (size_ / raw_sector_size_) * kSectorSize;
}

bool IsoImage::read_phys(u64 off, void* buf, size_t len) {
    if (!file_.is_open()) return false;
    if (off > size_ || (u64)len > size_ - off) return false;
    file_.clear();
    file_.seekg((std::streamoff)off, std::ios::beg);
    if (!file_) return false;
    file_.read((char*)buf, (std::streamsize)len);
    return (size_t)file_.gcount() == len;
}

bool IsoImage::read_logical(u64 off, void* buf, size_t len) {
    if (len == 0) return true;
    if (raw_sector_size_ == kSectorSize && data_offset_ == 0) return read_phys(off, buf, len);
    u64 total = logical_size();
    if (off > total || (u64)len > total - off) return false;
    u8* dst = (u8*)buf;
    while (len > 0) {
        u64 lba = off / kSectorSize;
        u32 in = (u32)(off % kSectorSize);
        size_t chunk = std::min<size_t>(len, kSectorSize - in);
        if (!read_phys(lba * raw_sector_size_ + data_offset_ + in, dst, chunk)) return false;
        off += chunk;
        dst += chunk;
        len -= chunk;
    }
    return true;
}

// ---------------------------------------------------------------------------------------------
// Opening / probing
// ---------------------------------------------------------------------------------------------

bool IsoImage::try_layout(u32 raw_sector_size, u32 data_offset, std::string& err) {
    raw_sector_size_ = raw_sector_size;
    data_offset_ = data_offset;
    iso_ok_ = false;
    udf_ok_ = false;
    primary_ = Primary::kNone;
    root_lba_ = root_size_ = 0;
    udf_parts_.clear();
    udf_ref_to_part_.clear();
    udf_root_ = UdfNode{};

    if (raw_sector_size == 0 || size_ / raw_sector_size < 17) return false;

    std::string iso_err, udf_err;
    iso_ok_ = init_iso(iso_err);
    udf_ok_ = init_udf(udf_err);
    if (!iso_ok_ && !udf_ok_) {
        err = iso_err.empty() ? "unrecognized image layout" : iso_err;
        if (!udf_err.empty()) err += "; " + udf_err;
        return false;
    }
    primary_ = iso_ok_ ? Primary::kIso : Primary::kUdf;
    return true;
}

bool IsoImage::open(const std::string& path) {
    close();
    error_.clear();
    file_.open(path, std::ios::binary);
    if (!file_.is_open()) {
        error_ = "cannot open " + path;
        return false;
    }
    file_.seekg(0, std::ios::end);
    std::streamoff end = file_.tellg();
    if (end < 0) {
        error_ = "cannot determine image size: " + path;
        close();
        return false;
    }
    size_ = (u64)end;
    log_line("opening image \"%s\" (%llu bytes)", path.c_str(), (unsigned long long)size_);
    if (size_ < 17ull * kSectorSize) {
        error_ = "image too small";
        log_line("cannot open image: %s", error_.c_str());
        close();
        return false;
    }

    auto report_layout = [&]() {
        const char* layout = "2048-byte sectors";
        if (raw_sector_size_ == 2352 && data_offset_ == 16)
            layout = "raw 2352-byte Mode 1 sectors, user data at +16";
        else if (raw_sector_size_ == 2352 && data_offset_ == 24)
            layout = "raw 2352-byte Mode 2 Form 1 sectors, user data at +24";
        log_line("detected %s (%s primary); %s; %llu logical blocks of %u bytes",
                 format_name(), primary_ == Primary::kIso ? "ISO9660" : "UDF", layout,
                 (unsigned long long)(logical_size() / kSectorSize), (unsigned)kSectorSize);
    };

    // 1. Plain 2048-byte sector ISO/UDF (the common .iso layout).
    std::string e1, e2, e3;
    if (try_layout(2048, 0, e1)) {
        report_layout();
        return true;
    }

    // 2. Raw 2352-byte sectors: Mode 1 (data at +16) or Mode 2 Form 1 (+24).
    // If the first physical sector carries a CD sync pattern, trust its mode
    // byte first and only then fall back to blind probing.
    static const u8 kSync[12] = {0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
                                 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00};
    u8 hdr[16];
    if (size_ >= 17ull * 2352 && read_phys(0, hdr, sizeof(hdr)) && memcmp(hdr, kSync, 12) == 0) {
        log_line("raw sector 0 has a CD sync pattern, sector mode %u", (unsigned)hdr[15]);
        if (hdr[15] == 1 && try_layout(2352, 16, e2)) {
            report_layout();
            return true;
        }
        if (hdr[15] == 2 && try_layout(2352, 24, e3)) {
            report_layout();
            return true;
        }
    }
    if (try_layout(2352, 16, e2)) {
        report_layout();
        return true;
    }
    if (try_layout(2352, 24, e3)) {
        report_layout();
        return true;
    }

    error_ = "not an ISO9660 or UDF image: " + e1;
    log_line("failed to detect a supported filesystem: 2048-byte probe: %s", e1.c_str());
    if (!e2.empty()) log_line("raw 2352-byte probe (+16): %s", e2.c_str());
    if (!e3.empty()) log_line("raw 2352-byte probe (+24): %s", e3.c_str());
    close();
    return false;
}

// ---------------------------------------------------------------------------------------------
// ISO9660
// ---------------------------------------------------------------------------------------------

bool IsoImage::init_iso(std::string& err) {
    u8 sec[kSectorSize];
    const u64 total = logical_size();
    // Volume descriptors begin at logical sector 16. A boot record (type 0) may
    // precede the Primary Volume Descriptor (type 1).
    for (u32 i = 0; i < 64; i++) {
        u64 lba = 16ull + i;
        if (lba * kSectorSize + kSectorSize > total) break;
        if (!read_logical(lba * kSectorSize, sec, kSectorSize)) break;
        if (memcmp(sec + 1, "CD001", 5) != 0) break;
        u8 type = sec[0];
        if (type == 0xFF) break;
        if (type != 1) continue;
        // PVD Logical Block Size is stored twice (both-endian 16-bit fields).
        if (le16(sec + 128) != kSectorSize) {
            err = "ISO9660: unsupported logical block size";
            return false;
        }
        const u8* root = sec + 156;
        if (root[0] < 34) break;
        u32 lba_root = le32(root + 2);
        u32 size_root = le32(root + 10);
        u64 off = (u64)lba_root * kSectorSize;
        if (size_root == 0 || off > total || (u64)size_root > total - off) {
            err = "ISO9660: bad root directory extent";
            return false;
        }
        root_lba_ = lba_root;
        root_size_ = size_root;
        std::string volid((const char*)sec + 40, 32);
        volid = trim(volid);
        log_line("ISO9660 primary volume descriptor at sector %llu: volume \"%s\", root extent LBA %u, %u bytes",
                 16ull + i, volid.c_str(), lba_root, size_root);
        return true;
    }
    err = "not ISO9660 (no CD001 primary volume descriptor)";
    return false;
}

bool IsoImage::iso_read_dir(u32 lba, u32 sz, std::vector<IsoEntry>& out) {
    if (sz == 0 || (u64)sz > kMaxDirBytes) return false;
    std::vector<u8> data(sz);
    if (!read_logical((u64)lba * kSectorSize, data.data(), sz)) return false;
    size_t pos = 0;
    while (pos < sz) {
        u8 len = data[pos];
        if (len == 0) {
            // Advance to the next logical sector (2048-byte boundary).
            pos = (pos + kSectorSize) & ~(size_t)(kSectorSize - 1);
            continue;
        }
        if (pos + len > sz) break;
        const u8* r = &data[pos];
        if (len >= 34) {
            IsoEntry e;
            e.lba = le32(r + 2);
            e.size = le32(r + 10);
            e.dir = (r[25] & 2) != 0;
            u8 nlen = r[32];
            if (33 + (size_t)nlen <= len) {
                std::string nm((const char*)r + 33, nlen);
                if (!(nlen == 1 && (u8)nm[0] == 0) && !(nlen == 1 && (u8)nm[0] == 1)) {
                    e.name = nm;
                    out.push_back(e);
                }
            }
        }
        pos += len;
    }
    return true;
}

bool IsoImage::iso_find(const std::string& path, IsoEntry& out) {
    std::string p = normalize(path);
    if (p.empty()) return false;
    u32 cur_lba = root_lba_, cur_size = root_size_;
    size_t start = 0;
    while (start <= p.size()) {
        size_t slash = p.find('/', start);
        std::string comp = strip_version(
            p.substr(start, slash == std::string::npos ? std::string::npos : slash - start));
        if (comp.empty() || comp == ".") {
            if (slash == std::string::npos) break;
            start = slash + 1;
            continue;
        }
        std::vector<IsoEntry> entries;
        if (!iso_read_dir(cur_lba, cur_size, entries)) return false;
        bool found = false;
        for (auto& e : entries) {
            if (ieq(strip_version(e.name), comp)) {
                if (slash == std::string::npos) {
                    out = e;
                    return true;
                }
                if (!e.dir) return false;
                cur_lba = e.lba;
                cur_size = e.size;
                found = true;
                break;
            }
        }
        if (!found) return false;
        if (slash == std::string::npos) break;
        start = slash + 1;
    }
    return false;
}

bool IsoImage::iso_load(const std::string& path, std::vector<u8>& out, std::string& err) {
    IsoEntry e;
    if (!iso_find(path, e) || e.dir) {
        err = "ISO9660: file not found: " + path;
        return false;
    }
    if (e.size > kMaxFileBytes) {
        err = "ISO9660: file too large: " + path;
        return false;
    }
    u64 off = (u64)e.lba * kSectorSize;
    const u64 total = logical_size();
    if (off > total || (u64)e.size > total - off) {
        err = "ISO9660: file extent out of range: " + path;
        return false;
    }
    out.resize(e.size);
    if (e.size && !read_logical(off, out.data(), e.size)) {
        out.clear();
        err = "ISO9660: read error: " + path;
        return false;
    }
    return true;
}

bool IsoImage::iso_load_range(const std::string& path, u64 offset, u64 size,
                              std::vector<u8>& out, std::string& err) {
    IsoEntry e;
    if (!iso_find(path, e)) {
        err = "ISO9660: file not found: " + path;
        return false;
    }
    if (e.dir) {
        err = "ISO9660: not a regular file: " + path;
        return false;
    }
    u64 n = offset < e.size ? std::min<u64>(size, (u64)e.size - offset) : 0;
    if (n > kMaxFileBytes) n = kMaxFileBytes;
    out.assign((size_t)n, 0);
    if (n == 0) return true;
    u64 off = (u64)e.lba * kSectorSize + offset;
    if (!read_logical(off, out.data(), (size_t)n)) {
        out.clear();
        err = "ISO9660: read error: " + path;
        return false;
    }
    return true;
}

// ---------------------------------------------------------------------------------------------
// UDF (1.02 / 2.01; physical partitions, read-only)
// ---------------------------------------------------------------------------------------------

bool IsoImage::udf_read_contiguous(u16 part_ref, u32 block, u64 len, void* dst) {
    if (len == 0) return true;
    if (part_ref >= udf_ref_to_part_.size()) return false;
    u16 pnum = udf_ref_to_part_[part_ref];
    const UdfPartition* part = nullptr;
    for (const auto& p : udf_parts_) {
        if (p.number == pnum) { part = &p; break; }
    }
    if (!part) return false;
    if (block >= part->length) return false;
    u64 blocks = len / kSectorSize + (len % kSectorSize != 0 ? 1 : 0);
    if (blocks > (u64)part->length - block) return false;
    u64 phys = (u64)part->start + block;
    u64 off = phys * kSectorSize;
    u64 total = logical_size();
    if (off > total || len > total - off) return false;
    return read_logical(off, dst, (size_t)len);
}

// Parse one Volume Descriptor Sequence extent, collecting Partition Descriptors
// and the first Logical Volume Descriptor.
bool IsoImage::udf_load_vds(u64 loc, u64 byte_len, std::vector<u8>& lvd, std::string& err) {
    const u64 total = logical_size() / kSectorSize;
    if (byte_len < kSectorSize || loc == 0 || loc >= total) {
        err = "UDF: bad volume descriptor sequence extent";
        return false;
    }
    u64 blocks = byte_len / kSectorSize;
    if (blocks == 0) blocks = 1;
    if (blocks > 1024) blocks = 1024;
    if (blocks > total - loc) blocks = total - loc;

    bool have_lvd = false;
    lvd.clear();
    for (u64 i = 0; i < blocks; i++) {
        u8 d[kSectorSize];
        if (!read_logical((loc + i) * kSectorSize, d, kSectorSize)) break;
        u16 tag = le16(d);
        u32 block_loc = (u32)(loc + i);
        if (tag == kTagTd) {
            if (!udf_tag_valid(d, kSectorSize, kTagTd, block_loc)) {
                err = "UDF: corrupt terminator descriptor";
                return false;
            }
            break;
        }
        if (tag == kTagPvd) {
            if (!udf_tag_valid(d, kSectorSize, kTagPvd, block_loc)) {
                err = "UDF: corrupt primary volume descriptor";
                return false;
            }
        } else if (tag == kTagPd) {
            if (!udf_tag_valid(d, kSectorSize, kTagPd, block_loc)) {
                err = "UDF: corrupt partition descriptor";
                return false;
            }
            UdfPartition p;
            p.number = le16(d + 22);
            p.start = le32(d + 188);
            p.length = le32(d + 192);
            if (p.length == 0) {
                err = "UDF: empty partition";
                return false;
            }
            udf_parts_.push_back(p);
        } else if (tag == kTagLvd) {
            if (!udf_tag_valid(d, kSectorSize, kTagLvd, block_loc)) {
                err = "UDF: corrupt logical volume descriptor";
                return false;
            }
            if (!have_lvd) {
                lvd.assign(d, d + kSectorSize);
                have_lvd = true;
            }
        }
    }
    if (!have_lvd) {
        err = "UDF: no logical volume descriptor";
        return false;
    }
    if (udf_parts_.empty()) {
        err = "UDF: no partition descriptor";
        return false;
    }
    return true;
}

bool IsoImage::udf_configure(u64 loc, u64 byte_len, std::string& err) {
    std::vector<u8> lvd;
    if (!udf_load_vds(loc, byte_len, lvd, err)) return false;
    if (le32(lvd.data() + 212) != kSectorSize) {
        err = "UDF: unsupported logical block size";
        return false;
    }

    // Partition maps in the Logical Volume Descriptor: only Type 1 (physical
    // partition) maps are used on PS2 DVD-ROMs; Type 2 (virtual/metadata) is
    // rejected so we fail cleanly instead of misreading the image.
    u32 map_len = le32(lvd.data() + 264);
    u32 num_maps = le32(lvd.data() + 268);
    if (map_len == 0 || num_maps == 0 || map_len > kSectorSize - 440) {
        err = "UDF: bad partition map table";
        return false;
    }
    udf_ref_to_part_.clear();
    size_t pos = 440;
    const size_t map_end = 440 + (size_t)map_len;
    for (u32 i = 0; i < num_maps; i++) {
        if (pos + 2 > map_end) {
            err = "UDF: truncated partition map";
            return false;
        }
        u8 type = lvd[pos], len = lvd[pos + 1];
        if (len < 2 || pos + len > map_end) {
            err = "UDF: invalid partition map entry";
            return false;
        }
        if (type != 1 || len < 6) {
            err = "UDF: unsupported partition map type";
            return false;
        }
        u16 pnum = le16(lvd.data() + pos + 4);
        bool known = false;
        for (const auto& p : udf_parts_) if (p.number == pnum) { known = true; break; }
        if (!known) {
            err = "UDF: partition map references a missing partition";
            return false;
        }
        udf_ref_to_part_.push_back(pnum);
        pos += len;
    }

    // LogicalVolumeContentsUse holds a long_ad pointing to the File Set Descriptor.
    u16 fsd_part_ref = le16(lvd.data() + 256);
    u32 fsd_block = le32(lvd.data() + 252);
    u8 fsd[kSectorSize];
    if (!udf_read_contiguous(fsd_part_ref, fsd_block, kSectorSize, fsd) ||
        !udf_tag_valid(fsd, kSectorSize, kTagFsd, fsd_block)) {
        err = "UDF: cannot read file set descriptor";
        return false;
    }

    // Root directory ICB (long_ad at offset 400 in the File Set Descriptor).
    UdfNode root_icb;
    root_icb.block = le32(fsd + 404);
    root_icb.part_ref = le16(fsd + 408);
    root_icb.icb_len = le32(fsd + 400) & 0x3FFFFFFFu;
    if (root_icb.icb_len == 0) root_icb.icb_len = (u32)kSectorSize;

    UdfNode root;
    if (!udf_read_icb(root_icb, root, nullptr) || root.file_type != kUdfFileDir) {
        err = "UDF: cannot read root directory";
        return false;
    }
    udf_root_ = root;

    char rev[48];
    u16 udf_rev = le16(lvd.data() + 240);
    if (memcmp(lvd.data() + 217, "*OSTA UDF Compliant", 19) == 0) {
        std::snprintf(rev, sizeof(rev), "UDF revision %x.%02x",
                      (unsigned)((udf_rev >> 8) & 0xFF), (unsigned)(udf_rev & 0xFF));
    } else {
        std::snprintf(rev, sizeof(rev), "UDF (non-OSTA domain)");
    }
    std::string label = decode_udf_name(fsd + 112, 128);
    if (!label.empty())
        log_line("%s, volume \"%s\", %u partition(s), %u partition map(s)",
                 rev, label.c_str(), (unsigned)udf_parts_.size(), (unsigned)num_maps);
    else
        log_line("%s, %u partition(s), %u partition map(s)",
                 rev, (unsigned)udf_parts_.size(), (unsigned)num_maps);
    for (const auto& p : udf_parts_)
        log_line("partition %u: start block %u, length %u blocks",
                 (unsigned)p.number, p.start, p.length);
    log_line("file set descriptor at partition block %u (partition ref %u); root ICB block %u, %llu bytes",
             fsd_block, (unsigned)fsd_part_ref, root.block, (unsigned long long)root.size);
    return true;
}

bool IsoImage::init_udf(std::string& err) {
    udf_parts_.clear();
    udf_ref_to_part_.clear();
    udf_root_ = UdfNode{};

    const u64 total = logical_size() / kSectorSize;
    if (total < 257) {
        err = "not UDF (image too small)";
        return false;
    }

    // Anchor Volume Descriptor Pointer: primary at 256, backups at N-256 and N-1.
    std::vector<u64> anchors;
    anchors.push_back(256);
    anchors.push_back(total - 256);
    anchors.push_back(total - 1);

    std::string last_err = "not UDF (no anchor volume descriptor pointer)";
    for (size_t ai = 0; ai < anchors.size(); ai++) {
        u64 ab = anchors[ai];
        if (ab >= total) continue;
        bool seen = false;
        for (size_t j = 0; j < ai; j++) if (anchors[j] == ab) { seen = true; break; }
        if (seen) continue;

        u8 avdp[kSectorSize];
        if (!read_logical(ab * kSectorSize, avdp, kSectorSize)) continue;
        if (le16(avdp) != kTagAvdp) continue;
        if (!udf_tag_valid(avdp, kSectorSize, kTagAvdp, (u32)ab)) {
            last_err = "UDF: corrupt anchor volume descriptor pointer";
            continue;
        }

        if (ai != 0)
            log_line("using backup anchor volume descriptor pointer at block %llu",
                     (unsigned long long)ab);

        // Try the main and reserve Volume Descriptor Sequence extents.
        const u64 seq_loc[2] = {le32(avdp + 20), le32(avdp + 28)};
        const u64 seq_len[2] = {le32(avdp + 16), le32(avdp + 24)};
        for (int vi = 0; vi < 2; vi++) {
            if (seq_len[vi] < kSectorSize || seq_loc[vi] == 0) continue;
            udf_parts_.clear();
            udf_ref_to_part_.clear();
            udf_root_ = UdfNode{};
            if (udf_configure(seq_loc[vi], seq_len[vi], last_err)) {
                if (vi == 1)
                    log_line("using reserve volume descriptor sequence at block %llu",
                             (unsigned long long)seq_loc[1]);
                return true;
            }
            if (vi == 0)
                log_line("main volume descriptor sequence at block %llu rejected: %s",
                         (unsigned long long)seq_loc[0], last_err.c_str());
        }
    }
    err = last_err;
    return false;
}

bool IsoImage::udf_decode_ads(u32 ad_type, u16 icb_part, const u8* ads, size_t ads_len,
                              std::vector<UdfExtent>& out, int depth) {
    if (depth > kMaxAedDepth) return false;
    size_t ad_size = 0;
    if (ad_type == 0) ad_size = 8;         // short_ad
    else if (ad_type == 1) ad_size = 16;   // long_ad
    else if (ad_type == 2) ad_size = 18;   // extended_ad
    else return false;

    size_t pos = 0;
    while (pos + ad_size <= ads_len) {
        const u8* ad = ads + pos;
        pos += ad_size;
        u32 field = le32(ad);
        u32 ext_type = field >> 30;
        u32 ext_len = field & 0x3FFFFFFFu;
        u32 block = 0;
        u16 part = icb_part;
        if (ad_type == 0) {
            block = le32(ad + 4);
        } else if (ad_type == 1) {
            block = le32(ad + 4);
            part = le16(ad + 8);
        } else {
            block = le32(ad + 12);
            part = le16(ad + 16);
        }

        if (ext_type == 3) {
            // Continuation of allocation descriptors: an Allocation Extent Descriptor.
            if (ext_len == 0 || ext_len > kMaxIcbBytes) return false;
            std::vector<u8> aed((size_t)ext_len);
            if (!udf_read_contiguous(part, block, ext_len, aed.data())) return false;
            if (aed.size() < 24 || !udf_tag_valid(aed.data(), aed.size(), kTagAed, block)) return false;
            u32 list_len = le32(aed.data() + 20);
            if ((size_t)list_len > aed.size() - 24) return false;
            if (!udf_decode_ads(ad_type, part, aed.data() + 24, list_len, out, depth + 1))
                return false;
            continue;
        }
        if (ext_len == 0) continue;
        if (ext_type > 2) return false;
        UdfExtent e;
        e.block = block;
        e.part_ref = part;
        e.len = ext_len;
        e.type = (u8)ext_type;
        out.push_back(e);
    }
    return true;
}

bool IsoImage::udf_read_icb(const UdfNode& icb, UdfNode& out, std::vector<u8>* content) {
    u32 icb_len = icb.icb_len ? icb.icb_len : (u32)kSectorSize;
    if (icb_len > kMaxIcbBytes) return false;
    // Read at least one full block so descriptor CRC validation always sees the
    // complete block even when the pointing long_ad carries a shorter extent length.
    size_t read_len = std::max<size_t>(icb_len, kSectorSize);
    std::vector<u8> buf(read_len, 0);
    if (!udf_read_contiguous(icb.part_ref, icb.block, read_len, buf.data())) return false;

    const u8* d = buf.data();
    u16 tag = le16(d);
    size_t base = 0;
    if (tag == kTagFe) base = 176;
    else if (tag == kTagEfe) base = 216;
    else return false;
    if (buf.size() < base) return false;
    if (!udf_tag_valid(d, buf.size(), tag, icb.block)) return false;

    u32 ea_len = le32(d + base - 8);
    u32 ad_len = le32(d + base - 4);
    if ((size_t)ea_len > buf.size() - base ||
        (size_t)ad_len > buf.size() - base - (size_t)ea_len) {
        return false;
    }

    // icbtag starts at offset 16: fileType is at +11, flags at +18.
    u8 file_type = d[27];
    u16 icb_flags = le16(d + 34);
    u64 info_len = le64(d + 56);   // InformationLength (FE and EFE share this offset)
    const u8* ads = d + base + ea_len;
    u32 ad_type = icb_flags & 7u;

    UdfNode result;
    result.block = icb.block;
    result.part_ref = icb.part_ref;
    result.icb_len = icb_len;
    result.file_type = file_type;
    result.size = info_len;

    u64 limit = (file_type == kUdfFileDir) ? kMaxDirBytes : kMaxFileBytes;
    if (ad_type == 3) {
        // Inline data: the file content lives in the allocation descriptors area.
        if (!content) {
            out = result;
            return true;
        }
        if (info_len > limit || info_len > ad_len) return false;
        content->assign(ads, ads + (size_t)info_len);
        out = result;
        return true;
    }
    if (ad_type > 2) return false;
    if (!content) {
        out = result;
        return true;
    }
    if (info_len > limit) return false;
    content->assign((size_t)info_len, 0);
    if (info_len == 0) {
        out = result;
        return true;
    }

    std::vector<UdfExtent> exts;
    if (!udf_decode_ads(ad_type, icb.part_ref, ads, ad_len, exts, 0)) return false;
    u64 written = 0;
    for (const auto& e : exts) {
        if (written >= info_len) break;
        u64 take = std::min<u64>(e.len, info_len - written);
        if (e.type == 0) {
            // Recorded and allocated: copy from the image. Types 1 and 2 stay zero.
            if (!udf_read_contiguous(e.part_ref, e.block, take, content->data() + (size_t)written))
                return false;
        }
        written += take;
    }
    if (written < info_len) return false;
    out = result;
    return true;
}

bool IsoImage::udf_list_dir(const UdfNode& dir, std::vector<UdfDirEntry>& out) {
    out.clear();
    if (dir.file_type != kUdfFileDir) return false;

    std::vector<u8> data;
    UdfNode info;
    if (!udf_read_icb(dir, info, &data)) return false;
    if (data.size() > kMaxDirBytes) return false;

    size_t pos = 0;
    while (pos + 16 <= data.size()) {
        const u8* r = data.data() + pos;
        u16 tag = le16(r);
        if (tag == 0) {
            // Padding at the end of a logical block: the rest of the block must be zero.
            size_t block_end = std::min(data.size(), ((pos / kSectorSize) + 1) * kSectorSize);
            if (block_end <= pos) return false;
            for (size_t i = pos; i < block_end; i++)
                if (data[i] != 0) return false;
            pos = block_end;
            continue;
        }
        if (tag != kTagFid) return false;
        if (pos + 38 > data.size()) return false;
        if (!udf_tag_valid(r, data.size() - pos, kTagFid)) return false;

        u8 ch = r[18];
        u8 lfi = r[19];
        u16 liu = le16(r + 36);
        size_t total = 38 + (size_t)liu + (size_t)lfi;
        size_t padded = (total + 3) & ~(size_t)3;
        if (total > data.size() - pos || padded > data.size() - pos) return false;
        // UDF writers (and Linux) cover the whole padded entry in the FID CRC.
        if ((size_t)le16(r + 10) != padded - 16) return false;
        // A File Identifier Descriptor may not straddle a logical block boundary.
        if (pos / kSectorSize != (pos + padded - 1) / kSectorSize) return false;

        // Skip deleted, parent and metadata entries.
        if (!(ch & 0x04) && !(ch & 0x08) && !(ch & 0x10) && lfi > 0) {
            std::string name = strip_version(decode_udf_name(r + 38 + liu, lfi));
            if (!name.empty() && name != "." && name != "..") {
                UdfDirEntry e;
                e.name = name;
                e.node.icb_len = le32(r + 20) & 0x3FFFFFFFu;
                if (e.node.icb_len == 0) e.node.icb_len = (u32)kSectorSize;
                e.node.block = le32(r + 24);
                e.node.part_ref = le16(r + 28);
                e.dir = (ch & 0x02) != 0;
                out.push_back(e);
            }
        }
        pos += padded;
    }
    return true;
}

bool IsoImage::udf_find(const std::string& path, UdfNode& out) {
    std::string p = normalize(path);
    if (p.empty()) return false;
    UdfNode cur = udf_root_;
    size_t start = 0;
    while (start <= p.size()) {
        size_t slash = p.find('/', start);
        std::string comp = strip_version(
            p.substr(start, slash == std::string::npos ? std::string::npos : slash - start));
        if (comp.empty() || comp == ".") {
            if (slash == std::string::npos) break;
            start = slash + 1;
            continue;
        }
        if (cur.file_type != kUdfFileDir) return false;

        std::vector<UdfDirEntry> entries;
        if (!udf_list_dir(cur, entries)) return false;
        bool found = false;
        for (auto& e : entries) {
            if (!ieq(e.name, comp)) continue;
            UdfNode node;
            if (!udf_read_icb(e.node, node, nullptr)) return false;
            if (slash == std::string::npos) {
                out = node;
                return true;
            }
            if (node.file_type != kUdfFileDir) return false;
            cur = node;
            found = true;
            break;
        }
        if (!found) return false;
        if (slash == std::string::npos) break;
        start = slash + 1;
    }
    return false;
}

bool IsoImage::udf_load(const std::string& path, std::vector<u8>& out, std::string& err) {
    UdfNode node;
    if (!udf_find(path, node)) {
        err = "UDF: file not found: " + path;
        return false;
    }
    if (node.file_type != kUdfFileRegular) {
        err = "UDF: not a regular file: " + path;
        return false;
    }
    UdfNode info;
    if (!udf_read_icb(node, info, &out)) {
        out.clear();
        err = "UDF: read error: " + path;
        return false;
    }
    return true;
}

// Read a byte range of a UDF regular file without buffering the whole file.
bool IsoImage::udf_load_range(const UdfNode& node, u64 offset, u64 size,
                              std::vector<u8>& out) {
    u32 icb_len = node.icb_len ? node.icb_len : (u32)kSectorSize;
    if (icb_len > kMaxIcbBytes) return false;
    size_t read_len = std::max<size_t>(icb_len, kSectorSize);
    std::vector<u8> buf(read_len, 0);
    if (!udf_read_contiguous(node.part_ref, node.block, read_len, buf.data())) return false;

    const u8* d = buf.data();
    u16 tag = le16(d);
    size_t base = 0;
    if (tag == kTagFe) base = 176;
    else if (tag == kTagEfe) base = 216;
    else return false;
    if (buf.size() < base) return false;
    if (!udf_tag_valid(d, buf.size(), tag, node.block)) return false;
    u32 ea_len = le32(d + base - 8);
    u32 ad_len = le32(d + base - 4);
    if ((size_t)ea_len > buf.size() - base ||
        (size_t)ad_len > buf.size() - base - (size_t)ea_len) {
        return false;
    }
    u8 file_type = d[27];
    if (file_type != kUdfFileRegular) return false;
    u16 icb_flags = le16(d + 34);
    u64 info_len = le64(d + 56);
    const u8* ads = d + base + ea_len;
    u32 ad_type = icb_flags & 7u;

    u64 n = offset < info_len ? std::min<u64>(size, info_len - offset) : 0;
    if (n > kMaxFileBytes) n = kMaxFileBytes;
    out.assign((size_t)n, 0);
    if (n == 0) return true;

    if (ad_type == 3) {
        if (info_len > ad_len || offset + n > ad_len) return false;
        memcpy(out.data(), ads + offset, (size_t)n);
        return true;
    }
    if (ad_type > 2) return false;

    std::vector<UdfExtent> exts;
    if (!udf_decode_ads(ad_type, node.part_ref, ads, ad_len, exts, 0)) return false;
    u64 logical = 0;
    u64 end = offset + n;
    for (const auto& e : exts) {
        if (logical >= end) break;
        u64 ext_end = logical + e.len;
        if (ext_end <= offset) {
            logical = ext_end;
            continue;
        }
        u64 global = std::max<u64>(logical, offset);
        u64 stop = std::min<u64>(ext_end, end);
        if (stop > global && e.type == 0) {
            u64 start_in_ext = global - logical;
            u64 want = stop - global;
            // Cover the byte range with sector-aligned extents and copy the slice.
            u64 aligned = start_in_ext & ~(u64)(kSectorSize - 1);
            u64 delta = start_in_ext - aligned;
            if (global < offset) return false;
            u64 dst_off = global - offset;
            if (dst_off > (u64)out.size() || want > (u64)out.size() - dst_off) return false;
            u64 read_n = delta + want;
            std::vector<u8> tmp((size_t)read_n);
            if (!udf_read_contiguous(e.part_ref, e.block + (u32)(aligned / kSectorSize),
                                     read_n, tmp.data())) {
                return false;
            }
            if (delta > tmp.size() || want > tmp.size() - (size_t)delta) return false;
            memcpy(out.data() + (size_t)dst_off, tmp.data() + (size_t)delta, (size_t)want);
        }
        logical = ext_end;
    }
    return logical >= end;
}

bool IsoImage::udf_load_range_path(const std::string& path, u64 offset, u64 size,
                                   std::vector<u8>& out, std::string& err) {
    UdfNode node;
    if (!udf_find(path, node)) {
        err = "UDF: file not found: " + path;
        return false;
    }
    if (node.file_type != kUdfFileRegular) {
        err = "UDF: not a regular file: " + path;
        return false;
    }
    if (!udf_load_range(node, offset, size, out)) {
        out.clear();
        err = "UDF: read error: " + path;
        return false;
    }
    return true;
}

// ---------------------------------------------------------------------------------------------
// Public file access
// ---------------------------------------------------------------------------------------------

bool IsoImage::load_file(const std::string& path, std::vector<u8>& out) {
    out.clear();
    if (!file_.is_open()) {
        error_ = "image is not open";
        log_line("cannot load \"%s\": %s", path.c_str(), error_.c_str());
        return false;
    }

    // Look in the primary filesystem first; on hybrid ISO9660+UDF images fall
    // back to the other one. Every miss is logged so a failed boot can be
    // diagnosed from manta.log without attaching a debugger.
    std::string e_iso, e_udf;
    bool tried_iso = false, tried_udf = false;
    bool ok = false;
    const char* source = nullptr;
    auto try_iso = [&]() {
        if (iso_ok_) {
            tried_iso = true;
            out.clear();
            if (iso_load(path, out, e_iso)) {
                ok = true;
                source = "ISO9660";
                return;
            }
            log_line("ISO9660 lookup failed for \"%s\": %s", path.c_str(), e_iso.c_str());
        }
    };
    auto try_udf = [&]() {
        if (udf_ok_) {
            tried_udf = true;
            out.clear();
            if (udf_load(path, out, e_udf)) {
                ok = true;
                source = "UDF";
                return;
            }
            log_line("UDF lookup failed for \"%s\": %s", path.c_str(), e_udf.c_str());
        }
    };

    if (primary_ == Primary::kIso) {
        try_iso();
        if (!ok) try_udf();
    } else {
        try_udf();
        if (!ok) try_iso();
    }
    if (ok) {
        log_line("loaded \"%s\" (%llu bytes) from %s", path.c_str(),
                 (unsigned long long)out.size(), source);
        return true;
    }

    // Prefer a concrete I/O/format error over a plain "not found" from the
    // other filesystem (hybrid images can contain both ISO9660 and UDF).
    const std::string* best = nullptr;
    if (tried_iso && !is_not_found(e_iso) && !e_iso.empty()) best = &e_iso;
    if (tried_udf && !is_not_found(e_udf) && !e_udf.empty() && !best) best = &e_udf;
    error_ = best ? *best : ("file not found on disc: " + path);
    log_line("failed to load \"%s\": %s", path.c_str(), error_.c_str());
    out.clear();
    return false;
}

bool IsoImage::file_size(const std::string& path, u64& out) {
    out = 0;
    if (!file_.is_open()) return false;
    if (iso_ok_) {
        IsoEntry e;
        if (iso_find(path, e) && !e.dir) {
            out = e.size;
            return true;
        }
    }
    if (udf_ok_) {
        UdfNode n;
        if (udf_find(path, n) && n.file_type == kUdfFileRegular) {
            out = n.size;
            return true;
        }
    }
    return false;
}

bool IsoImage::load_file_range(const std::string& path, u64 offset, u64 size,
                               std::vector<u8>& out) {
    out.clear();
    if (!file_.is_open()) {
        error_ = "image is not open";
        log_line("cannot load \"%s\": %s", path.c_str(), error_.c_str());
        return false;
    }
    if (size > kMaxFileBytes) size = kMaxFileBytes;

    std::string e_iso, e_udf;
    bool tried_iso = false, tried_udf = false;
    bool ok = false;
    const char* source = nullptr;
    auto try_iso = [&]() {
        if (!iso_ok_) return;
        tried_iso = true;
        out.clear();
        if (iso_load_range(path, offset, size, out, e_iso)) {
            ok = true;
            source = "ISO9660";
            return;
        }
        log_line("ISO9660 range lookup failed for \"%s\": %s", path.c_str(), e_iso.c_str());
    };
    auto try_udf = [&]() {
        if (!udf_ok_) return;
        tried_udf = true;
        out.clear();
        if (udf_load_range_path(path, offset, size, out, e_udf)) {
            ok = true;
            source = "UDF";
            return;
        }
        log_line("UDF range lookup failed for \"%s\": %s", path.c_str(), e_udf.c_str());
    };

    if (primary_ == Primary::kIso) {
        try_iso();
        if (!ok) try_udf();
    } else {
        try_udf();
        if (!ok) try_iso();
    }
    if (ok) {
        error_.clear();
        log_line("loaded \"%s\" [%llu..+%llu] (%llu bytes) from %s", path.c_str(),
                 (unsigned long long)offset, (unsigned long long)size,
                 (unsigned long long)out.size(), source);
        return true;
    }

    const std::string* best = nullptr;
    if (tried_iso && !is_not_found(e_iso) && !e_iso.empty()) best = &e_iso;
    if (tried_udf && !is_not_found(e_udf) && !e_udf.empty() && !best) best = &e_udf;
    error_ = best ? *best : ("file not found on disc: " + path);
    log_line("failed to load range \"%s\": %s", path.c_str(), error_.c_str());
    out.clear();
    return false;
}

std::string IsoImage::boot_elf_path() {
    error_.clear();
    std::vector<u8> cnf;
    if (!load_file("SYSTEM.CNF", cnf)) {
        log_line("SYSTEM.CNF is not available: %s", error_.c_str());
        return {};
    }
    std::string text((const char*)cnf.data(), cnf.size());
    size_t pos = 0;
    while (pos < text.size()) {
        size_t nl = text.find('\n', pos);
        std::string line = text.substr(pos, nl == std::string::npos ? std::string::npos : nl - pos);
        pos = (nl == std::string::npos) ? text.size() : nl + 1;
        line = trim(line);
        size_t eq = line.find('=');
        if (eq == std::string::npos) continue;
        std::string key = trim(line.substr(0, eq));
        std::string val = trim(line.substr(eq + 1));
        std::string ku;
        for (char c : key) ku.push_back(up(c));
        if (ku == "BOOT2" || ku == "BOOT") {
            std::string p = normalize(val);
            size_t semi = p.find(';');
            if (semi != std::string::npos) p.resize(semi);
            log_line("SYSTEM.CNF: %s = \"%s\" -> boot path \"%s\"",
                     ku.c_str(), val.c_str(), p.c_str());
            return p;
        }
    }
    error_ = "SYSTEM.CNF has no BOOT2 entry";
    log_line("%s", error_.c_str());
    return {};
}
