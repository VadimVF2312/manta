// Index of the "SceeWhPk" packs that PFS.IRX opens for the IOP (cutscene audio, sound banks,
// dialogue, music). Layout, checked against the packs on The Getaway: Black Monday disc:
//   "SceeWhPk[date]\0", u32 record_bytes, u32 file_count, char source_dir[]\0,
//   0xe0 bytes of first-letter table, 0x84 bytes of extension table, then the records:
//   u24 block (2048 bytes), u8 shared, u8 length, u16 skip, u32 size, char text[length]
// Names are front-coded: the first `shared` characters come from the previous record. A last
// character below 0x20 is an index into the extension table.
#pragma once

#include <cctype>
#include <cstring>
#include <string>
#include <vector>

#include "common.h"

struct PfsPackEntry {
    std::string name;  // lower case, with extension
    u64 offset = 0;
    u32 size = 0;
};

inline std::vector<PfsPackEntry> pfs_pack_index(const std::vector<u8>& head) {
    std::vector<PfsPackEntry> out;
    const size_t n = head.size();
    if (n < 0x20 || std::memcmp(head.data(), "SceeWhPk", 8) != 0) return out;
    auto u32at = [&](size_t o) {
        return (u32)head[o] | (u32)head[o + 1] << 8 | (u32)head[o + 2] << 16 | (u32)head[o + 3] << 24;
    };
    size_t p = 8;
    while (p < n && head[p]) p++;
    p++;
    if (p + 8 > n) return out;
    const u32 count = u32at(p + 4);
    p += 8;
    while (p < n && head[p]) p++;
    const size_t ext = p + 1 + 0xdc;
    p += 1 + 0x164;
    std::string text;
    for (u32 i = 0; i < count && p + 11 <= n; i++) {
        PfsPackEntry e;
        e.offset = (u64)(u32at(p) & 0xFFFFFFu) * 2048u;
        const size_t shared = head[p + 3], length = head[p + 4];
        e.size = u32at(p + 7);
        p += 11;
        if (shared > text.size() || p + length > n) break;
        text.resize(shared);
        text.append((const char*)head.data() + p, length);
        p += length;
        e.name = text;
        if (!e.name.empty() && (u8)e.name.back() < 0x20u) {
            const size_t x = ext + (size_t)(u8)e.name.back() * 4u;
            e.name.back() = '.';
            for (size_t k = x; k < x + 4 && k < n && head[k]; k++) e.name.push_back((char)head[k]);
        }
        for (char& c : e.name) c = (char)std::tolower((unsigned char)c);
        out.push_back(std::move(e));
    }
    return out;
}
