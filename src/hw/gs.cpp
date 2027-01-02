// Graphics Synthesizer (GS) model: register file, vertex assembly, software
// rasterizer (points, lines, sprites, triangles, strips, fans), textures,
// alpha/depth tests, blending, fog, and GIF/HWREG image transfers.
//
// VRAM uses the real page/block/column layout, so data may be written in one
// pixel format and read back in another.
#include "../system.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <string>
#include <vector>

namespace {

constexpr u32 kVramMask = kGsVramSize - 1;

inline float bits_to_float(u32 b) {
    float f;
    memcpy(&f, &b, 4);
    return f;
}

inline s32 clamp_i(float v, s32 lo, s32 hi) {
    if (!(v == v)) return lo;  // NaN
    if (v < (float)lo) return lo;
    if (v > (float)hi) return hi;
    return (s32)lrintf(v);
}

inline u32 clamp_u8(float v) {
    if (!(v == v)) return 0;
    if (v < 0.0f) return 0;
    if (v > 255.0f) return 255;
    return (u32)(v + 0.5f);
}

inline u32 vram_rd32(const System& s, u32 off) { off &= kVramMask & ~3u; return rd32(s.gs.vram + off); }
inline u16 vram_rd16(const System& s, u32 off) { off &= kVramMask & ~1u; return rd16(s.gs.vram + off); }
inline void vram_wr32(System& s, u32 off, u32 v) { off &= kVramMask & ~3u; wr32(s.gs.vram + off, v); }
inline void vram_wr16(System& s, u32 off, u16 v) { off &= kVramMask & ~1u; wr16(s.gs.vram + off, v); }

// ---------------------------------------------------------------------------------------------
// VRAM layout
// ---------------------------------------------------------------------------------------------
//
// VRAM is split into 8 KB pages of 32 blocks (256 bytes each); blocks consist of four 64-byte
// columns. Every pixel format has its own arrangement of blocks in a page and pixels in a
// block. Games rely on it: textures are routinely uploaded in one format and sampled in another.

constexpr u8 kBlock32[32] = {
     0,  1,  4,  5, 16, 17, 20, 21,  2,  3,  6,  7, 18, 19, 22, 23,
     8,  9, 12, 13, 24, 25, 28, 29, 10, 11, 14, 15, 26, 27, 30, 31,
};
constexpr u8 kBlockZ32[32] = {
    24, 25, 28, 29,  8,  9, 12, 13, 26, 27, 30, 31, 10, 11, 14, 15,
    16, 17, 20, 21,  0,  1,  4,  5, 18, 19, 22, 23,  2,  3,  6,  7,
};
constexpr u8 kBlock16[32] = {
     0,  2,  8, 10,  1,  3,  9, 11,  4,  6, 12, 14,  5,  7, 13, 15,
    16, 18, 24, 26, 17, 19, 25, 27, 20, 22, 28, 30, 21, 23, 29, 31,
};
constexpr u8 kBlock16S[32] = {
     0,  2, 16, 18,  1,  3, 17, 19,  8, 10, 24, 26,  9, 11, 25, 27,
     4,  6, 20, 22,  5,  7, 21, 23, 12, 14, 28, 30, 13, 15, 29, 31,
};
constexpr u8 kBlockZ16[32] = {
    24, 26, 16, 18, 25, 27, 17, 19, 28, 30, 20, 22, 29, 31, 21, 23,
     8, 10,  0,  2,  9, 11,  1,  3, 12, 14,  4,  6, 13, 15,  5,  7,
};
constexpr u8 kBlockZ16S[32] = {
    24, 26,  8, 10, 25, 27,  9, 11, 16, 18,  0,  2, 17, 19,  1,  3,
    28, 30, 12, 14, 29, 31, 13, 15, 20, 22,  4,  6, 21, 23,  5,  7,
};

// Pixel index inside a block.
u32 column32(u32 x, u32 y) {
    static const u8 t[2][8] = {{0, 1, 4, 5, 8, 9, 12, 13}, {2, 3, 6, 7, 10, 11, 14, 15}};
    return (y >> 1) * 16u + t[y & 1][x];
}
u32 column16(u32 x, u32 y) {
    static const u8 t[2][8] = {{0, 2, 8, 10, 16, 18, 24, 26}, {4, 6, 12, 14, 20, 22, 28, 30}};
    return (y >> 1) * 32u + t[y & 1][x & 7] + (x >> 3);
}
u32 column8(u32 x, u32 y) {
    static const u8 t[2][8] = {{0, 4, 16, 20, 32, 36, 48, 52}, {8, 12, 24, 28, 40, 44, 56, 60}};
    const u32 col = y >> 2, half = (y >> 1) & 1u;
    // The lower half of even columns and the upper half of odd ones swap their word pairs.
    const u32 swap = ((col & 1u) ^ half) ? 4u : 0u;
    return col * 64u + t[y & 1][(x & 7u) ^ swap] + half + ((x >> 3) & 1u) * 2u;
}
u32 column4(u32 x, u32 y) {
    static const u8 t[2][8] = {{0, 8, 32, 40, 64, 72, 96, 104}, {16, 24, 48, 56, 80, 88, 112, 120}};
    const u32 col = y >> 2, half = (y >> 1) & 1u;
    const u32 swap = ((col & 1u) ^ half) ? 4u : 0u;
    return col * 128u + t[y & 1][(x & 7u) ^ swap] + half + ((x >> 3) & 3u) * 2u;
}

struct Format {
    u32 store = 32;         // bits per addressed unit in VRAM
    u32 bits = 32;          // significant bits per pixel (also the transfer size)
    u32 shift = 0;          // position of those bits inside a 32-bit unit (T8H / T4HL / T4HH)
    u32 page_w = 64, page_h = 32;
    u32 log_w = 6, log_h = 5, log_store = 5;
    std::vector<u16> offset;  // unit index inside a page, [y * page_w + x]
};

struct Formats {
    Format f[64];
    Formats() {
        for (auto& e : f) set(e, 32, 32, 0, kBlock32);  // undefined codes behave like CT32
        set(f[0x01], 32, 24, 0, kBlock32);
        set(f[0x02], 16, 16, 0, kBlock16);
        set(f[0x0A], 16, 16, 0, kBlock16S);
        set(f[0x13], 8, 8, 0, kBlock32);
        set(f[0x14], 4, 4, 0, kBlock16);
        set(f[0x1B], 32, 8, 24, kBlock32);
        set(f[0x24], 32, 4, 24, kBlock32);
        set(f[0x2C], 32, 4, 28, kBlock32);
        set(f[0x30], 32, 32, 0, kBlockZ32);
        set(f[0x31], 32, 24, 0, kBlockZ32);
        set(f[0x32], 16, 16, 0, kBlockZ16);
        set(f[0x3A], 16, 16, 0, kBlockZ16S);
    }
    static void set(Format& e, u32 store, u32 bits, u32 shift, const u8* blocks) {
        e.store = store;
        e.bits = bits;
        e.shift = shift;
        const u32 bw = store == 32 ? 8u : (store == 4 ? 32u : 16u);  // block size in pixels
        const u32 bh = store >= 16 ? 8u : 16u;
        const u32 cols = (store == 32 || store == 8) ? 8u : 4u;      // blocks per page row
        e.page_w = bw * cols;
        e.page_h = bh * (32u / cols);
        auto log2 = [](u32 v) { u32 n = 0; while (v >>= 1) n++; return n; };
        e.log_w = log2(e.page_w);
        e.log_h = log2(e.page_h);
        e.log_store = log2(store);
        e.offset.resize((size_t)e.page_w * e.page_h);
        for (u32 y = 0; y < e.page_h; y++)
            for (u32 x = 0; x < e.page_w; x++) {
                const u32 bx = x % bw, by = y % bh;
                const u32 in_block = store == 32 ? column32(bx, by) : store == 16 ? column16(bx, by)
                                   : store == 8 ? column8(bx, by) : column4(bx, by);
                const u32 block = blocks[(y / bh) * cols + x / bw];
                e.offset[(size_t)y * e.page_w + x] = (u16)(block * (2048u / store) + in_block);
            }
    }
};

const Format& format_of(u32 psm) {
    static const Formats formats;
    return formats.f[psm & 63u];
}

struct Surface {
    const Format* fmt = nullptr;
    u32 base = 0;       // byte offset in VRAM
    u32 pages = 1;      // pages per row
    u32 psm = 0;
    u32 bpp = 32;       // 32 (including CT24), 16, 8 or 4
};

Surface surface_bp(u32 bp, u32 bw, u32 psm) {
    Surface su;
    su.fmt = &format_of(psm);
    su.base = (bp << 8) & kVramMask;
    su.pages = std::max(1u, bw * 64u / su.fmt->page_w);
    su.psm = psm;
    su.bpp = su.fmt->bits == 24 ? 32u : su.fmt->bits;
    return su;
}

Surface frame_surface(u64 frame_reg) {
    return surface_bp((u32)(frame_reg & 0x1FFull) << 5, (u32)((frame_reg >> 16) & 0x3Full),
                      (u32)((frame_reg >> 24) & 0x3Full));
}

// Unit index -> byte address; `unit` receives the index inside the page.
inline u32 surf_addr(const Surface& su, u32 x, u32 y, u32& unit) {
    const Format& f = *su.fmt;
    const u32 page = (y >> f.log_h) * su.pages + (x >> f.log_w);
    unit = f.offset[((size_t)(y & (f.page_h - 1)) << f.log_w) + (x & (f.page_w - 1))];
    return (su.base + page * 8192u + ((unit << f.log_store) >> 3)) & kVramMask;
}

inline u32 surf_get_raw(const System& s, const Surface& su, u32 x, u32 y) {
    u32 unit;
    const u32 a = surf_addr(su, x, y, unit);
    const Format& f = *su.fmt;
    switch (f.store) {
        case 32: {
            const u32 v = vram_rd32(s, a);
            return f.bits == 32 ? v : (v >> f.shift) & ((1u << f.bits) - 1u);
        }
        case 16: return vram_rd16(s, a);
        case 8: return s.gs.vram[a];
        default: return (s.gs.vram[a] >> ((unit & 1u) * 4u)) & 0xFu;
    }
}

inline void surf_set_raw(System& s, const Surface& su, u32 x, u32 y, u32 raw) {
    u32 unit;
    const u32 a = surf_addr(su, x, y, unit);
    const Format& f = *su.fmt;
    switch (f.store) {
        case 32:
            if (f.bits != 32) {
                const u32 mask = ((1u << f.bits) - 1u) << f.shift;
                raw = (vram_rd32(s, a) & ~mask) | ((raw << f.shift) & mask);
            }
            vram_wr32(s, a, raw);
            break;
        case 16: vram_wr16(s, a, (u16)raw); break;
        case 8: s.gs.vram[a] = (u8)raw; break;
        default: {
            const u32 sh = (unit & 1u) * 4u;
            s.gs.vram[a] = (u8)((s.gs.vram[a] & ~(0xFu << sh)) | ((raw & 0xFu) << sh));
            break;
        }
    }
}

// Convert a raw stored pixel to PS2-layout RGBA8 (R bits 0-7, G 8-15, B 16-23, A 24-31).
// PS2 alpha is 7-bit style: 0x80 = fully opaque.
u32 raw_to_rgba8(u32 raw, u32 psm, u32 bpp) {
    if (bpp == 16)
        return ((raw & 0x1Fu) << 3) | ((raw & 0x3E0u) << 6) | ((raw & 0x7C00u) << 9) | ((raw & 0x8000u) << 16);
    if (psm == 0x01 || psm == 0x31) return (raw & 0x00FFFFFFu) | 0x80000000u;
    return raw;
}

u32 rgba8_to_raw(u32 c, const Surface& su) {
    if (su.bpp == 16)
        return ((c >> 3) & 0x1Fu) | ((c >> 6) & 0x3E0u) | ((c >> 9) & 0x7C00u) | ((c >> 16) & 0x8000u);
    return c;  // surf_set_raw keeps only the bits the format stores
}

// Texture expansion of the missing alpha bits (TEXA register).
u32 texa_expand(const Gs& g, u32 raw, u32 psm, u32 bpp) {
    const u32 c = raw_to_rgba8(raw, psm, bpp);
    const bool ct16 = bpp == 16;
    if (!ct16 && psm != 0x01 && psm != 0x31) return c;
    const u32 rgb = c & 0x00FFFFFFu;
    if (ct16 && (raw & 0x8000u)) return rgb | ((u32)((g.texa >> 32) & 0xFFu) << 24);
    if ((g.texa & 0x8000u) && rgb == 0) return 0;  // AEM: black is transparent
    return rgb | ((u32)(g.texa & 0xFFu) << 24);
}

// ---------------------------------------------------------------------------------------------
// CLUT buffer
// ---------------------------------------------------------------------------------------------

bool is_indexed(u32 psm) { return psm == 0x13 || psm == 0x14 || psm == 0x1B || psm == 0x24 || psm == 0x2C; }

// Writing TEX0/TEX2 loads the palette from VRAM into the on-chip buffer, subject to CLD.
void clut_load(System& s, u64 tex0) {
    Gs& g = s.gs;
    const u32 psm = (u32)((tex0 >> 20) & 0x3Full);
    const u32 cbp = (u32)((tex0 >> 37) & 0x3FFFull);
    const u32 cld = (u32)(tex0 >> 61);
    switch (cld) {
        case 1: break;
        case 2: g.clut_cbp[0] = cbp; break;
        case 3: g.clut_cbp[1] = cbp; break;
        case 4: if (g.clut_cbp[0] == cbp) return; g.clut_cbp[0] = cbp; break;
        case 5: if (g.clut_cbp[1] == cbp) return; g.clut_cbp[1] = cbp; break;
        default: return;
    }
    if (!is_indexed(psm)) return;
    const u32 cpsm = (u32)((tex0 >> 51) & 0xFull);
    const bool csm2 = ((tex0 >> 55) & 1ull) != 0;
    const u32 csa = (u32)((tex0 >> 56) & 0x1Full);
    const u32 count = (psm == 0x13 || psm == 0x1B) ? 256u : 16u;
    const bool c32 = cpsm < 2;
    const Surface su = surface_bp(cbp, csm2 ? (u32)(g.texclut & 0x3Fu) : 1u, cpsm);
    for (u32 i = 0; i < count; i++) {
        u32 x, y;
        if (csm2) {
            x = (u32)((g.texclut >> 6) & 0x3Fu) * 16u + i;
            y = (u32)((g.texclut >> 12) & 0x3FFu);
        } else {  // CSM1: 8x2 tiles, two per 16-pixel row
            x = (i & 7u) | ((i & 0x10u) >> 1);
            y = ((i & 0xE0u) >> 4) | ((i & 8u) >> 3);
        }
        const u32 raw = surf_get_raw(s, su, x, y);
        if (c32) {
            const u32 k = ((csa & 15u) * 16u + i) & 255u;
            g.clut[k] = (u16)raw;
            g.clut[k + 256u] = (u16)(raw >> 16);
        } else {
            g.clut[(csa * 16u + i) & 511u] = (u16)raw;
        }
    }
}

// ---------------------------------------------------------------------------------------------
// Image transfers
// ---------------------------------------------------------------------------------------------

Surface trx_dest_surface(const Gs& g) {
    return surface_bp((u32)((g.bitbltbuf >> 32) & 0x3FFFull), (u32)((g.bitbltbuf >> 48) & 0x3Full),
                      (u32)((g.bitbltbuf >> 56) & 0x3Full));
}

Surface trx_src_surface(const Gs& g) {
    return surface_bp((u32)(g.bitbltbuf & 0x3FFFull), (u32)((g.bitbltbuf >> 16) & 0x3Full),
                      (u32)((g.bitbltbuf >> 24) & 0x3Full));
}

// Optional telemetry for offline analysis (tests/research): MANTA_GS_CAP=<file> writes every
// GIF->VRAM transfer and VRAM->VRAM copy with its pixel data, for frames MANTA_GS_CAP_F.._T.
namespace {
FILE* g_cap = nullptr;
bool g_cap_tried = false;
bool g_cap_pending = false;
u64 g_cap_f0 = 0, g_cap_f1 = ~0ull;
u64 g_cap_frame = 0, g_cap_bbb = 0, g_cap_pos = 0, g_cap_reg = 0;
std::vector<u32> g_cap_pix;

void cap_init() {
    if (g_cap_tried) return;
    g_cap_tried = true;
    const char* p = std::getenv("MANTA_GS_CAP");
    if (!p || !*p) return;
    g_cap = std::fopen(p, "wb");
    if (const char* a = std::getenv("MANTA_GS_CAP_F")) g_cap_f0 = std::strtoull(a, nullptr, 0);
    if (const char* b = std::getenv("MANTA_GS_CAP_T")) g_cap_f1 = std::strtoull(b, nullptr, 0);
}

void cap_flush() {
    if (!g_cap_pending) return;
    g_cap_pending = false;
    const u32 n = (u32)g_cap_pix.size();
    if (g_cap) {
        const u8 type = 1;
        std::fwrite(&type, 1, 1, g_cap);
        std::fwrite(&g_cap_frame, 8, 1, g_cap);
        std::fwrite(&g_cap_bbb, 8, 1, g_cap);
        std::fwrite(&g_cap_pos, 8, 1, g_cap);
        std::fwrite(&g_cap_reg, 8, 1, g_cap);
        std::fwrite(&n, 4, 1, g_cap);
        if (n) std::fwrite(g_cap_pix.data(), 4, n, g_cap);
    }
    g_cap_pix.clear();
}
}  // namespace

// Optional profiler (MANTA_GS_PROF=1): host time and pixel counts per kind of primitive,
// printed at exit.
namespace {
struct GsProfEntry { u64 calls = 0, ns = 0, pixels = 0; };
struct GsProf {
    bool on = false;
    std::map<std::string, GsProfEntry> by_kind;
    GsProf() { const char* e = std::getenv("MANTA_GS_PROF"); on = e && e[0] == '1'; }
    ~GsProf() {
        if (!on) return;
        std::vector<std::pair<std::string, GsProfEntry>> v(by_kind.begin(), by_kind.end());
        std::sort(v.begin(), v.end(), [](const auto& l, const auto& r) { return l.second.ns > r.second.ns; });
        u64 total = 0;
        for (auto& e : v) total += e.second.ns;
        std::fprintf(stderr, "[gsprof] total %.1f ms\n", (double)total / 1e6);
        for (size_t i = 0; i < v.size() && i < 40; i++) {
            const GsProfEntry& e = v[i].second;
            std::fprintf(stderr, "[gsprof] %9.1f ms %5.1f%% calls=%-8llu px=%-11llu %6.1f ns/px  %s\n",
                         (double)e.ns / 1e6, total ? 100.0 * (double)e.ns / (double)total : 0.0,
                         (unsigned long long)e.calls, (unsigned long long)e.pixels,
                         e.pixels ? (double)e.ns / (double)e.pixels : 0.0, v[i].first.c_str());
        }
    }
} g_gs_prof;

struct GsProfScope {
    std::string key;
    u64 pixels = 0;
    std::chrono::steady_clock::time_point t0;
    bool on;
    GsProfScope() : on(g_gs_prof.on) { if (on) t0 = std::chrono::steady_clock::now(); }
    ~GsProfScope() {
        if (!on) return;
        GsProfEntry& e = g_gs_prof.by_kind[key];
        e.calls++;
        e.pixels += pixels;
        e.ns += (u64)std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - t0).count();
    }
};

std::string gs_prof_key(const System& s, const char* shape) {
    const Gs& g = s.gs;
    const u32 attr = s.gs_prim_attr(), ctx = (attr >> 9) & 1u;
    const u64 t0 = g.tex0[ctx], test = g.test[ctx], frame = g.frame[ctx], zbuf = g.zbuf[ctx];
    char b[256];
    int n = std::snprintf(b, sizeof(b), "%s fb=%02x", shape, (u32)((frame >> 24) & 0x3Fu));
    if (frame >> 32) n += std::snprintf(b + n, sizeof(b) - n, " msk=%08x", (u32)(frame >> 32));
    if (attr & 0x08u) n += std::snprintf(b + n, sizeof(b) - n, " gouraud");
    if (attr & 0x10u)
        n += std::snprintf(b + n, sizeof(b) - n, " tex=%02x/%x %s tfx%u tcc%u tex1=%03x clamp=%u/%u", (u32)((t0 >> 20) & 0x3Fu),
                           (u32)((t0 >> 51) & 0xFu), (attr & 0x100u) ? "uv" : "stq", (u32)((t0 >> 35) & 3u),
                           (u32)((t0 >> 34) & 1u), (u32)(g.tex1[ctx] & 0x1FFu), (u32)(g.clamp[ctx] & 3u),
                           (u32)((g.clamp[ctx] >> 2) & 3u));
    if (attr & 0x20u) n += std::snprintf(b + n, sizeof(b) - n, " fog");
    if (attr & 0x40u) n += std::snprintf(b + n, sizeof(b) - n, " abe=%02x", (u32)(g.alpha[ctx] & 0xFFu));
    if (test & 1u) n += std::snprintf(b + n, sizeof(b) - n, " atst%u/%u", (u32)((test >> 1) & 7u), (u32)((test >> 12) & 3u));
    if (test & (1u << 14)) n += std::snprintf(b + n, sizeof(b) - n, " date");
    if (test & (1u << 16))
        n += std::snprintf(b + n, sizeof(b) - n, " z%u%s/%x", (u32)((test >> 17) & 3u), (zbuf & (1ull << 32)) ? "ro" : "rw",
                           (u32)((zbuf >> 24) & 0xFu));
    return b;
}
}  // namespace

// Host -> VRAM. Pixels form one continuous stream, so CT24 pixels may straddle quadwords.
void trx_feed_qword(System& s, u64 q) {
    Gs& g = s.gs;
    const Surface d = trx_dest_surface(g);
    const u32 bits = d.fmt->bits;
    const u32 mask = bits == 32 ? 0xFFFFFFFFu : (1u << bits) - 1u;
    for (int half = 0; half < 2 && g.trx_active; half++) {
        g.trx_acc |= (u64)(u32)(q >> (half * 32)) << g.trx_bits;
        g.trx_bits += 32;
        while (g.trx_bits >= bits && g.trx_active) {
            const u32 raw = (u32)g.trx_acc & mask;
            surf_set_raw(s, d, (g.trx_dx + g.trx_px) & 2047u, (g.trx_dy + g.trx_py) & 2047u, raw);
            if (g_cap_pending) g_cap_pix.push_back(raw);
            g.trx_acc >>= bits;
            g.trx_bits -= bits;
            if (++g.trx_px >= g.trx_w) {
                g.trx_px = 0;
                if (++g.trx_py >= g.trx_h) g.trx_active = false;
            }
        }
    }
    if (!g.trx_active) cap_flush();
    g.frame_dirty = true;
}

void trx_start_gif2vram(System& s) {
    Gs& g = s.gs;
    cap_init();
    cap_flush();
    if (g_cap && g.frame_count >= g_cap_f0 && g.frame_count <= g_cap_f1) {
        g_cap_pending = true;
        g_cap_frame = g.frame_count;
        g_cap_bbb = g.bitbltbuf;
        g_cap_pos = g.trxpos;
        g_cap_reg = g.trxreg;
    }
    g.trx_dx = (u32)((g.trxpos >> 32) & 0x7FFu);
    g.trx_dy = (u32)((g.trxpos >> 48) & 0x7FFu);
    g.trx_w = (u32)(g.trxreg & 0xFFFu);
    g.trx_h = (u32)((g.trxreg >> 32) & 0xFFFu);
    g.trx_px = g.trx_py = 0;
    g.trx_acc = 0;
    g.trx_bits = 0;
    g.trx_active = (g.trx_w > 0 && g.trx_h > 0);
}

void trx_vram_copy(System& s) {
    Gs& g = s.gs;
    const Surface src = trx_src_surface(g), dst = trx_dest_surface(g);
    const u32 rw = (u32)(g.trxreg & 0xFFFu), rh = (u32)((g.trxreg >> 32) & 0xFFFu);
    const u32 sx = (u32)(g.trxpos & 0x7FFu), sy = (u32)((g.trxpos >> 16) & 0x7FFu);
    const u32 dx = (u32)((g.trxpos >> 32) & 0x7FFu), dy = (u32)((g.trxpos >> 48) & 0x7FFu);
    if (!rw || !rh) return;
    cap_init();
    cap_flush();
    if (g_cap && g.frame_count >= g_cap_f0 && g.frame_count <= g_cap_f1) {
        const u8 type = 2;
        const u64 frame = g.frame_count;
        std::fwrite(&type, 1, 1, g_cap);
        std::fwrite(&frame, 8, 1, g_cap);
        std::fwrite(&g.bitbltbuf, 8, 1, g_cap);
        std::fwrite(&g.trxpos, 8, 1, g_cap);
        std::fwrite(&g.trxreg, 8, 1, g_cap);
    }
    // Buffer the whole source rectangle so overlapping copies are safe.
    std::vector<u32> tmp((size_t)rw * rh);
    for (u32 y = 0; y < rh; y++)
        for (u32 x = 0; x < rw; x++)
            tmp[(size_t)y * rw + x] = surf_get_raw(s, src, (sx + x) & 2047u, (sy + y) & 2047u);
    for (u32 y = 0; y < rh; y++)
        for (u32 x = 0; x < rw; x++)
            surf_set_raw(s, dst, (dx + x) & 2047u, (dy + y) & 2047u, tmp[(size_t)y * rw + x]);
    g.frame_dirty = true;
}

}  // namespace

// ---------------------------------------------------------------------------------------------
// Reset
// ---------------------------------------------------------------------------------------------

void System::gs_reset() {
    u8* vram_ptr = gs.vram;
    u64 frame_count = gs.frame_count;
    gs = Gs{};
    gs.vram = vram_ptr;
    gs.frame_count = frame_count;
    // Open scissor: X0=0, X1=2047, Y0=0, Y1=2047 (bits 0-15, 16-31, 32-47, 48-63).
    gs.scissor[0] = gs.scissor[1] = (2047ull << 48) | (2047ull << 16);
    gs.colclamp = 1;
    gs.prmodecont = 1;  // attributes come from PRIM unless a program selects PRMODE
    // IMR bits are interrupt masks: 1 = masked, 0 = enabled. All five GS
    // interrupt sources start masked.
    gs.imr = 0x7F00;
    gs.out_w = 640;
    gs.out_h = 448;
    gs.out.assign((size_t)gs.out_w * gs.out_h, 0);
    gs.frame_dirty = true;
}

// ---------------------------------------------------------------------------------------------
// Texture sampling
// ---------------------------------------------------------------------------------------------

namespace {

// Row-hoisted view of a VRAM surface. The common 32/16-bit formats keep the
// offset-table row pointer and vertical page base in registers, avoiding the
// generic format switch and page arithmetic on every pixel.
struct RowSurf {
    const Surface* su = nullptr;
    const Format* f = nullptr;
    const u16* off = nullptr;
    u32 row_base = 0;
    u32 kind = 3;  // 0: 32-bit store/32-bit pixel, 1: 32-bit store/24-bit pixel, 2: 16-bit, 3: generic
    u32 log_w = 6, page_mask = 63, log_h = 5, page_h_mask = 31;

    void init(const Surface& s) {
        su = &s;
        f = s.fmt;
        log_w = f->log_w;
        page_mask = f->page_w - 1;
        log_h = f->log_h;
        page_h_mask = f->page_h - 1;
        if (f->store == 32 && f->bits == 32 && f->shift == 0) kind = 0;
        else if (f->store == 32 && f->bits == 24 && f->shift == 0) kind = 1;
        else if (f->store == 16 && f->bits == 16 && f->shift == 0) kind = 2;
        else kind = 3;
    }
    inline void set_row(u32 y) {
        off = f->offset.data() + ((y & page_h_mask) << log_w);
        row_base = su->base + (y >> log_h) * su->pages * 8192u;
    }
    inline u32 addr_generic(u32 x, u32& unit) const {
        unit = off[x & page_mask];
        return (row_base + (x >> log_w) * 8192u + ((unit << f->log_store) >> 3)) & kVramMask;
    }
    inline u32 read_raw(const Gs& g, u32 x) const {
        if (kind <= 1) {
            const u32 a = (row_base + ((x >> 6) << 13) + ((u32)off[x & 63] << 2)) & kVramMask;
            const u32 v = rd32(g.vram + a);
            return kind == 1 ? (v & 0xFFFFFFu) : v;
        }
        if (kind == 2) {
            const u32 a = (row_base + ((x >> 6) << 13) + ((u32)off[x & 63] << 1)) & kVramMask;
            return rd16(g.vram + a);
        }
        u32 unit;
        const u32 a = addr_generic(x, unit);
        if (f->store == 32) {
            const u32 v = rd32(g.vram + a);
            return f->bits == 32 ? v : (v >> f->shift) & ((1u << f->bits) - 1u);
        }
        if (f->store == 16) return rd16(g.vram + a);
        if (f->store == 8) return g.vram[a];
        return (g.vram[a] >> ((unit & 1u) * 4u)) & 0xFu;
    }
    inline void write_raw(Gs& g, u32 x, u32 raw) const {
        if (kind == 0) {
            const u32 a = (row_base + ((x >> 6) << 13) + ((u32)off[x & 63] << 2)) & kVramMask;
            wr32(g.vram + a, raw);
            return;
        }
        if (kind == 1) {
            const u32 a = (row_base + ((x >> 6) << 13) + ((u32)off[x & 63] << 2)) & kVramMask;
            wr32(g.vram + a, (rd32(g.vram + a) & 0xFF000000u) | (raw & 0xFFFFFFu));
            return;
        }
        if (kind == 2) {
            const u32 a = (row_base + ((x >> 6) << 13) + ((u32)off[x & 63] << 1)) & kVramMask;
            wr16(g.vram + a, (u16)raw);
            return;
        }
        u32 unit;
        const u32 a = addr_generic(x, unit);
        if (f->store == 32) {
            if (f->bits != 32) {
                const u32 mask = ((1u << f->bits) - 1u) << f->shift;
                raw = (rd32(g.vram + a) & ~mask) | ((raw << f->shift) & mask);
            }
            wr32(g.vram + a, raw);
        } else if (f->store == 16) {
            wr16(g.vram + a, (u16)raw);
        } else if (f->store == 8) {
            g.vram[a] = (u8)raw;
        } else {
            const u32 sh = (unit & 1u) * 4u;
            g.vram[a] = (u8)((g.vram[a] & ~(0xFu << sh)) | ((raw & 0xFu) << sh));
        }
    }
};

// Texture state decoded once per primitive.
struct Sampler {
    Surface su;
    u32 psm = 0, cpsm = 0, csa = 0;
    bool indexed = false;
    int tw = 1, th = 1;
    struct Axis { u32 mode; int size, lo, hi; } au{}, av{};

    // Pre-decoded state for the fast per-pixel sampler (kind 9 = generic fallback).
    u32 kind = 9;
    u32 raw_shift = 0, raw_mask = 0xFFFFFFFFu;
    u32 texa_lo = 0, texa_hi = 0;
    bool aem = false;
    bool bilinear = false;
    u32 clut_base = 0;

    Sampler() = default;
    Sampler(const Gs& g, u64 tex0, u32 ctx) {
        psm = (u32)((tex0 >> 20) & 0x3Full);
        cpsm = (u32)((tex0 >> 51) & 0xFull);
        csa = (u32)((tex0 >> 56) & 0x1Full);
        indexed = is_indexed(psm);
        su = surface_bp((u32)(tex0 & 0x3FFFull), (u32)((tex0 >> 14) & 0x3Full), psm);
        tw = 1 << std::min<u32>((u32)((tex0 >> 26) & 0xFull), 10);
        th = 1 << std::min<u32>((u32)((tex0 >> 30) & 0xFull), 10);
        const u64 cl = g.clamp[ctx];
        au = {(u32)(cl & 3), tw, (int)((cl >> 4) & 0x3FF), (int)((cl >> 14) & 0x3FF)};
        av = {(u32)((cl >> 2) & 3), th, (int)((cl >> 24) & 0x3FF), (int)((cl >> 34) & 0x3FF)};
        texa_lo = (u32)(g.texa & 0xFFu) << 24;
        texa_hi = (u32)((g.texa >> 32) & 0xFFu) << 24;
        aem = (g.texa & 0x8000u) != 0;
        const u64 tex1 = g.tex1[ctx];
        const bool mmag = ((tex1 >> 5) & 1ull) != 0;
        const bool mmin_lin = (((u32)((tex1 >> 6) & 7ull)) & 1u) != 0;
        if (mmag == mmin_lin) {
            bilinear = mmag;
        } else {
            const bool lcm = (tex1 & 1ull) != 0;
            s32 k = (s32)((tex1 >> 32) & 0xFFFull);
            if (k & 0x800) k -= 0x1000;
            bilinear = (lcm && k > 0) ? mmin_lin : mmag;
        }
        const Format& f = *su.fmt;
        if (!indexed) {
            if (f.shift == 0 && f.store == 32 && f.bits == 32) kind = 0;
            else if (f.shift == 0 && f.store == 32 && f.bits == 24) kind = 1;
            else if (f.store == 16 && f.bits == 16) kind = 2;
            else kind = 9;
        } else {
            const bool c16 = cpsm >= 2;
            clut_base = c16 ? csa * 16u : (csa & 15u) * 16u;
            raw_shift = f.shift;
            raw_mask = (1u << f.bits) - 1u;
            if (f.store == 8) kind = 3;
            else if (f.store == 4) kind = 4;
            else if (f.store == 32) kind = 5;
            else kind = 9;
        }
    }
    static int wrap(int c, const Axis& a) {
        switch (a.mode) {
            case 0: c &= a.size - 1; break;                              // REPEAT
            case 1: c = c < 0 ? 0 : std::min(c, a.size - 1); break;      // CLAMP
            case 2: c = c < a.lo ? a.lo : std::min(c, a.hi); break;      // REGION_CLAMP
            default: c = (c & a.lo) | a.hi; break;                       // REGION_REPEAT (mask, fix)
        }
        return c & 2047;
    }
    inline u32 expand16(u32 raw) const {
        const u32 rgb = ((raw & 0x1Fu) << 3) | ((raw & 0x3E0u) << 6) | ((raw & 0x7C00u) << 9);
        if (raw & 0x8000u) return rgb | texa_hi;
        if (aem && rgb == 0) return 0;
        return rgb | texa_lo;
    }
    inline u32 lookup_clut(const Gs& g, u32 raw) const {
        if (cpsm < 2) {
            const u32 k = (clut_base + raw) & 255u;
            const u32 c = (u32)g.clut[k] | ((u32)g.clut[k + 256] << 16);
            if (cpsm == 0) return c;
            const u32 rgb = c & 0xFFFFFFu;
            if (aem && rgb == 0) return 0;
            return rgb | texa_lo;
        }
        return expand16(g.clut[(clut_base + raw) & 511u]);
    }
    // Specialized form of fetch() for the common direct/indexed texture formats.
    inline u32 fetch_fast(const System& s, int u, int v) const {
        if (kind == 9) return fetch(s, u, v);
        const Gs& g = s.gs;
        const u32 uu = (u32)wrap(u, au), vv = (u32)wrap(v, av);
        const Format& f = *su.fmt;
        const u32 unit = f.offset[((size_t)(vv & (f.page_h - 1)) << f.log_w) + (uu & (f.page_w - 1))];
        const u32 page = (vv >> f.log_h) * su.pages + (uu >> f.log_w);
        const u32 a = (su.base + page * 8192u + ((unit << f.log_store) >> 3)) & kVramMask;
        const u8* vr = g.vram;
        switch (kind) {
            case 0: return rd32(vr + a);
            case 1: {
                const u32 raw = rd32(vr + a) & 0xFFFFFFu;
                if (aem && raw == 0) return 0;
                return raw | texa_lo;
            }
            case 2: return expand16(rd16(vr + a));
            case 3: return lookup_clut(g, vr[a]);
            case 4: return lookup_clut(g, (vr[a] >> ((unit & 1u) * 4u)) & 15u);
            default: return lookup_clut(g, (rd32(vr + a) >> raw_shift) & raw_mask);
        }
    }
    // PS2 GS bilinear filter: -0.5 texel shift, 4-bit fractional weights, independent wrap/clamp
    // per corner (matches PCSX2 GSDrawScanline + GSVector4i::lerp16_4).
    inline u32 fetch_bilinear(const System& s, float u_tex, float v_tex) const {
        const float uf = std::clamp(u_tex - 0.5f, -1e6f, 1e6f);
        const float vf = std::clamp(v_tex - 0.5f, -1e6f, 1e6f);
        const s32 u4 = (s32)floorf(uf * 16.0f);
        const s32 v4 = (s32)floorf(vf * 16.0f);
        const int u0 = u4 >> 4, v0 = v4 >> 4;
        const s32 fu = u4 & 15, fv = v4 & 15;
        const u32 c00 = fetch_fast(s, u0, v0);
        if (!fu && !fv) return c00;
        const u32 c01 = fetch_fast(s, u0 + 1, v0);
        const u32 c10 = fetch_fast(s, u0, v0 + 1);
        const u32 c11 = fetch_fast(s, u0 + 1, v0 + 1);
        auto lerp4 = [](s32 a, s32 b, s32 f) -> s32 { return a + (((b - a) * f) >> 4); };
        auto ch = [&](int sh) -> u32 {
            const s32 a00 = (s32)((c00 >> sh) & 0xFFu), a01 = (s32)((c01 >> sh) & 0xFFu);
            const s32 a10 = (s32)((c10 >> sh) & 0xFFu), a11 = (s32)((c11 >> sh) & 0xFFu);
            const s32 top = lerp4(a00, a01, fu);
            const s32 bot = lerp4(a10, a11, fu);
            return (u32)lerp4(top, bot, fv) << sh;
        };
        return ch(0) | ch(8) | ch(16) | ch(24);
    }
    u32 fetch(const System& s, int u, int v) const {
        const Gs& g = s.gs;
        const u32 raw = surf_get_raw(s, su, (u32)wrap(u, au), (u32)wrap(v, av));
        if (!indexed) return texa_expand(g, raw, psm, su.bpp);
        if (cpsm < 2) {
            const u32 k = ((csa & 15u) * 16u + raw) & 255u;
            return texa_expand(g, g.clut[k] | ((u32)g.clut[k + 256u] << 16), cpsm, 32);
        }
        return texa_expand(g, g.clut[(csa * 16u + raw) & 511u], cpsm, 16);
    }
};

}  // namespace

u32 System::gs_texel(u64 tex0, int u, int v) {
    return Sampler(gs, tex0, (gs_prim_attr() >> 9) & 1u).fetch(*this, u, v);
}

// ---------------------------------------------------------------------------------------------
// Blending
// ---------------------------------------------------------------------------------------------

namespace {

// Cv = ((A - B) * C >> 7) + D, alpha taken from the source.
struct Blender {
    u32 a = 0, b = 0, c = 0, d = 0;
    s32 fix = 0;
    bool clamp = true;
    int mode = 0;  // 1: (Cs-Cd)*As+Cd, 2: (Cs-Cd)*Ad+Cd, 3: Cs*As+Cd, 4: Cs*Ad+Cd, 0: generic

    Blender() = default;
    Blender(u64 alpha, bool colclamp)
        : a((u32)(alpha & 3)), b((u32)((alpha >> 2) & 3)), c((u32)((alpha >> 4) & 3)), d((u32)((alpha >> 6) & 3)),
          fix((s32)((alpha >> 32) & 0xFF)), clamp(colclamp) {
        if (a == 0 && b == 1 && c == 0 && d == 1) mode = 1;
        else if (a == 0 && b == 1 && c == 1 && d == 1) mode = 2;
        else if (a == 0 && b == 2 && c == 0 && d == 1) mode = 3;
        else if (a == 0 && b == 2 && c == 1 && d == 1) mode = 4;
    }

    static inline u32 clamp_chan(s32 v, bool cl) {
        if (cl) return (u32)(v < 0 ? 0 : (v > 255 ? 255 : v));
        return (u32)v & 0xFFu;
    }

    // ((ca - cb) * f >> 7) + cc applied to three colour channels.
    template <bool kClamp>
    static inline u32 tris(u32 ca, u32 cb, u32 cc, s32 f) {
        const s32 r = (((s32)(ca & 0xFFu) - (s32)(cb & 0xFFu)) * f >> 7) + (s32)(cc & 0xFFu);
        const s32 g = (((s32)((ca >> 8) & 0xFFu) - (s32)((cb >> 8) & 0xFFu)) * f >> 7) + (s32)((cc >> 8) & 0xFFu);
        const s32 bl = (((s32)((ca >> 16) & 0xFFu) - (s32)((cb >> 16) & 0xFFu)) * f >> 7) + (s32)((cc >> 16) & 0xFFu);
        auto cl = [](s32 v) -> u32 {
            if (kClamp) return (u32)(v < 0 ? 0 : (v > 255 ? 255 : v));
            return (u32)v & 0xFFu;
        };
        return cl(r) | (cl(g) << 8) | (cl(bl) << 16);
    }

    // PS2 GS alpha blending applies only to RGB; output alpha is always source alpha (As).
    inline u32 operator()(u32 src, u32 dst) const {
        const s32 f = c == 0 ? (s32)(src >> 24) : c == 1 ? (s32)(dst >> 24) : c == 2 ? fix : 0;
        u32 out_rgb;
        switch (mode) {
            case 1:
            case 2:
                out_rgb = clamp ? tris<true>(src, dst, dst, f) : tris<false>(src, dst, dst, f);
                break;
            case 3:
            case 4:
                out_rgb = clamp ? tris<true>(src, 0, dst, f) : tris<false>(src, 0, dst, f);
                break;
            default: {
                const u32 ca = a == 0 ? src : (a == 1 ? dst : 0u);
                const u32 cb = b == 0 ? src : (b == 1 ? dst : 0u);
                const u32 cd = d == 0 ? src : (d == 1 ? dst : 0u);
                out_rgb = clamp ? tris<true>(ca, cb, cd, f) : tris<false>(ca, cb, cd, f);
                break;
            }
        }
        return (src & 0xFF000000u) | out_rgb;
    }
};

}  // namespace

u32 System::gs_blend_pixel(u32 src, u32 dst) {
    return Blender(gs.alpha[(gs_prim_attr() >> 9) & 1u], (gs.colclamp & 1ull) != 0)(src, dst);
}

bool System::gs_scissor_ok(int x, int y) const {
    int ctx = (int)((gs_prim_attr() >> 9) & 1u);
    u64 sc = gs.scissor[ctx];
    int x0 = (int)(sc & 0x7FFu), x1 = (int)((sc >> 16) & 0x7FFu);
    int y0 = (int)((sc >> 32) & 0x7FFu), y1 = (int)((sc >> 48) & 0x7FFu);
    return x >= x0 && x <= x1 && y >= y0 && y <= y1;
}

int System::gs_prim_type() const { return (int)(gs.prim & 7u); }

u32 System::gs_prim_attr() const {
    if (gs.prmodecont & 1u) return (u32)(gs.prim & 0x7F8u);
    return (u32)(gs.prmode & 0x7F8u);
}

// ---------------------------------------------------------------------------------------------
// Fragment pipeline
// ---------------------------------------------------------------------------------------------

namespace {

// Interpolated attributes of one fragment.
struct Fragment {
    int x = 0, y = 0;
    u32 z = 0;
    float r = 0, g = 0, b = 0, a = 0;   // 0..255 (alpha 0x80 = 1.0)
    float u = 0, v = 0;                 // 10.4 fixed UV
    float s = 0, t = 0, q = 1;
    float fog = 0;
};

// Pixel pipeline state decoded once per primitive.
struct Pipeline {
    u32 attr = 0, mask = 0, tfx = 0, zmax = 0;
    u64 test = 0;
    bool tcc = false, z_write = false, fba = false, use_z = false, dthe = false;
    s8 dimx[4][4]{};
    float tw = 1, th = 1;
    s32 fog_r = 0, fog_g = 0, fog_b = 0;
    Surface fb, zs;
    RowSurf fb_row, zs_row;
    Sampler tex;
    Blender blend;

    explicit Pipeline(const System& s) {
        const Gs& gs = s.gs;
        attr = s.gs_prim_attr();
        const u32 ctx = (attr >> 9) & 1u;
        const u64 frame_reg = gs.frame[ctx], zbuf = gs.zbuf[ctx], tex0 = gs.tex0[ctx];
        fb = frame_surface(frame_reg);
        fb_row.init(fb);
        mask = (u32)(frame_reg >> 32);  // FBMSK: 1 bits keep the old value
        test = gs.test[ctx];
        fba = (gs.fba[ctx] & 1ull) != 0;
        dthe = (gs.dthe & 1ull) != 0 && fb.fmt->bits == 16;
        if (dthe) {
            for (int r = 0; r < 4; r++) {
                for (int c = 0; c < 4; c++) {
                    s32 v = (s32)((gs.dimx >> ((r * 4 + c) * 4)) & 7ull);
                    if (v & 4) v -= 8;  // 3-bit signed: -4..+3
                    dimx[r][c] = (s8)v;
                }
            }
        }
        fog_r = (s32)(gs.fogcol & 0xFFu);
        fog_g = (s32)((gs.fogcol >> 8) & 0xFFu);
        fog_b = (s32)((gs.fogcol >> 16) & 0xFFu);
        if (test & (1ull << 16)) {
            use_z = true;
            zs = surface_bp((u32)(zbuf & 0x1FFull) << 5, (u32)((frame_reg >> 16) & 0x3Full),
                            0x30u | (u32)((zbuf >> 24) & 0xFull));
            zmax = zs.fmt->bits == 32 ? 0xFFFFFFFFu : (1u << zs.fmt->bits) - 1u;
            z_write = !(zbuf & (1ull << 32));
            zs_row.init(zs);
        }
        if (attr & 0x10u) {
            tex = Sampler(gs, tex0, ctx);
            tw = (float)tex.tw;
            th = (float)tex.th;
            tcc = ((tex0 >> 34) & 1ull) != 0;
            tfx = (u32)((tex0 >> 35) & 3ull);
        }
        blend = Blender(gs.alpha[ctx], (gs.colclamp & 1ull) != 0);
    }
    inline void set_row(u32 y) {
        fb_row.set_row(y);
        if (use_z) zs_row.set_row(y);
    }
};

// Returns false if the fragment is dropped; otherwise the flags say what may be written.
bool alpha_test(u64 test, u32 pa, bool& write_fb, bool& write_z, bool& rgb_only) {
    if (!(test & 1ull)) return true;
    const u32 aref = (u32)((test >> 4) & 0xFFull);
    bool pass = true;
    switch ((u32)((test >> 1) & 7ull)) {
        case 0: pass = false; break;
        case 1: pass = true; break;
        case 2: pass = pa < aref; break;
        case 3: pass = pa <= aref; break;
        case 4: pass = pa == aref; break;
        case 5: pass = pa >= aref; break;
        case 6: pass = pa > aref; break;
        case 7: pass = pa != aref; break;
    }
    if (pass) return true;
    switch ((u32)((test >> 12) & 3ull)) {
        case 0: return false;                                // KEEP
        case 1: write_z = false; break;                      // FB_ONLY
        case 2: write_fb = false; break;                     // ZB_ONLY
        default: write_z = false; rgb_only = true; break;    // RGB_ONLY
    }
    return true;
}

void shade_pixel(System& s, Pipeline& p, const Fragment& f) {
    Gs& gs = s.gs;
    const u32 attr = p.attr;
    const u32 x = (u32)f.x;

    s32 cr = (s32)clamp_u8(f.r), cg = (s32)clamp_u8(f.g), cb = (s32)clamp_u8(f.b), ca = (s32)clamp_u8(f.a);

    if (attr & 0x10u) {  // TME
        u32 tex;
        if (p.tex.bilinear) {
            if (attr & 0x100u) {  // FST: UV coordinates
                tex = p.tex.fetch_bilinear(s, f.u * (1.0f / 16.0f), f.v * (1.0f / 16.0f));
            } else {
                const float invq = f.q != 0.0f ? 1.0f / f.q : 0.0f;
                tex = p.tex.fetch_bilinear(s, f.s * invq * p.tw, f.t * invq * p.th);
            }
        } else {
            int uu, vv;
            // The small bias keeps exact texel boundaries from rounding down.
            if (attr & 0x100u) {  // FST: UV coordinates
                uu = (int)floorf(f.u * (1.0f / 16.0f) + 1.0f / 256.0f);
                vv = (int)floorf(f.v * (1.0f / 16.0f) + 1.0f / 256.0f);
            } else {
                const float invq = f.q != 0.0f ? 1.0f / f.q : 0.0f;
                uu = (int)floorf(std::clamp(f.s * invq * p.tw + 1.0f / 256.0f, -1e6f, 1e6f));
                vv = (int)floorf(std::clamp(f.t * invq * p.th + 1.0f / 256.0f, -1e6f, 1e6f));
            }
            tex = p.tex.fetch_fast(s, uu, vv);
        }
        const s32 tr = (s32)(tex & 0xFFu), tg = (s32)((tex >> 8) & 0xFFu), tb = (s32)((tex >> 16) & 0xFFu);
        const s32 ta = (s32)(tex >> 24);
        const u32 tfx = p.tfx;
        if (tfx == 1) {  // DECAL
            cr = tr; cg = tg; cb = tb;
            if (p.tcc) ca = ta;
        } else {         // MODULATE, HIGHLIGHT, HIGHLIGHT2
            const s32 add = tfx >= 2 ? ca : 0;
            const s32 r = ((cr * tr) >> 7) + add;
            const s32 g = ((cg * tg) >> 7) + add;
            const s32 b = ((cb * tb) >> 7) + add;
            cr = r > 255 ? 255 : r;
            cg = g > 255 ? 255 : g;
            cb = b > 255 ? 255 : b;
            if (p.tcc) {
                if (tfx == 0) { const s32 a = (ca * ta) >> 7; ca = a > 255 ? 255 : a; }
                else if (tfx == 2) { const s32 a = ca + ta; ca = a > 255 ? 255 : a; }
                else ca = ta;
            }
        }
    }

    if (attr & 0x20u) {  // FGE
        const s32 F = (s32)clamp_u8(f.fog);
        cr = (F * cr + (256 - F) * p.fog_r) >> 8;
        cg = (F * cg + (256 - F) * p.fog_g) >> 8;
        cb = (F * cb + (256 - F) * p.fog_b) >> 8;
    }
    if (cr > 255) cr = 255;
    if (cg > 255) cg = 255;
    if (cb > 255) cb = 255;
    if (ca > 255) ca = 255;
    u32 color = (u32)cr | ((u32)cg << 8) | ((u32)cb << 16) | ((u32)ca << 24);

    const u64 test = p.test;
    bool write_fb = true, write_z = true, rgb_only = false;

    if (test & 1ull) {
        if (!alpha_test(test, (u32)ca, write_fb, write_z, rgb_only)) return;
    }

    // PABE: when enabled, only pixels with source alpha bit 7 == 1 (As >= 0x80) are blended.
    const bool blend_on = (attr & 0x40u) && (!gs.pabe || (color >> 31));
    const u32 mask = p.mask | (rgb_only ? 0xFF000000u : 0u);
    const bool date = (test & (1ull << 14)) && p.fb.psm != 0x01 && p.fb.psm != 0x31;
    const bool need_dst = date || (write_fb && (blend_on || mask != 0));
    u32 dst = 0;
    if (need_dst) {
        const u32 dst_raw = p.fb_row.read_raw(gs, x);
        if (p.fb_row.kind == 0) dst = dst_raw;
        else if (p.fb_row.kind == 1) dst = dst_raw | 0x80000000u;
        else if (p.fb_row.kind == 2)
            dst = ((dst_raw & 0x1Fu) << 3) | ((dst_raw & 0x3E0u) << 6) | ((dst_raw & 0x7C00u) << 9) |
                  ((dst_raw & 0x8000u) << 16);
        else dst = raw_to_rgba8(dst_raw, p.fb.psm, p.fb.bpp);
    }
    if (date && ((dst >> 31) != (u32)((test >> 15) & 1ull))) return;

    if (p.use_z) {  // depth test
        const u32 z = std::min(f.z, p.zmax);
        const u32 ztst = (u32)((test >> 17) & 3ull);
        if (ztst == 0) return;
        if (ztst >= 2) {
            const u32 zcur = p.zs_row.read_raw(gs, x);
            if (ztst == 2 ? z < zcur : z <= zcur) return;
        }
        if (write_z && p.z_write) p.zs_row.write_raw(gs, x, z);
    }
    if (!write_fb) return;

    if (blend_on)  // ABE
        color = p.blend(color, dst);
    if (p.dthe) {
        const s32 d = p.dimx[f.y & 3][f.x & 3];
        auto dit = [&](u32 ch) -> u32 {
            const s32 v = (s32)ch + d;
            return p.blend.clamp ? (u32)(v < 0 ? 0 : (v > 255 ? 255 : v)) : ((u32)v & 0xFFu);
        };
        color = (color & 0xFF000000u) | dit(color & 0xFFu) | (dit((color >> 8) & 0xFFu) << 8) |
                (dit((color >> 16) & 0xFFu) << 16);
    }
    if (p.fba) color |= 0x80000000u;
    if (mask) color = (color & ~mask) | (dst & mask);

    if (p.fb_row.kind == 0) {
        p.fb_row.write_raw(gs, x, color);
    } else if (p.fb_row.kind == 1) {
        p.fb_row.write_raw(gs, x, color & 0xFFFFFFu);
    } else if (p.fb_row.kind == 2) {
        const u32 raw16 = ((color >> 3) & 0x1Fu) | ((color >> 6) & 0x3E0u) | ((color >> 9) & 0x7C00u) |
                          ((color >> 16) & 0x8000u);
        p.fb_row.write_raw(gs, x, raw16);
    } else {
        p.fb_row.write_raw(gs, x, rgba8_to_raw(color, p.fb));
    }
    gs.frame_dirty = true;
}

// Untextured, unfogged rectangle (screen clears and fades): colour and Z are constant, so all
// tests on the source are decided once. Must match shade_pixel exactly.
void fill_flat(System& s, const Pipeline& p, u32 color, u32 z, int x0, int y0, int x1, int y1) {
    const u64 test = p.test;
    bool write_fb = true, write_z = true, rgb_only = false;
    if (!alpha_test(test, color >> 24, write_fb, write_z, rgb_only)) return;
    const u32 ztst = (test & (1ull << 16)) ? (u32)((test >> 17) & 3ull) : 1u;
    if (ztst == 0) return;
    z = std::min(z, p.zmax);
    write_z = write_z && p.z_write;
    const bool date = (test & (1ull << 14)) && p.fb.psm != 0x01 && p.fb.psm != 0x31;
    const u32 datm = (u32)((test >> 15) & 1ull);
    const bool blend = (p.attr & 0x40u) && (!s.gs.pabe || (color >> 31));
    const u32 mask = p.mask | (rgb_only ? 0xFF000000u : 0u);
    const bool need_dst = date || (write_fb && (blend || mask));

    // 16-bit targets without depth/scissor complexity (usually clears, fades and untextured
    // rectangles): source colour is constant, so 5-bit blending reduces to 32-entry tables.
    if (!date && !p.dthe && mask == 0 && ztst == 1 && !write_z && x0 >= 0 && y0 >= 0 &&
        p.fb.fmt->store == 16 && p.fb.fmt->bits == 16 && p.fb.fmt->shift == 0) {
        if (!write_fb) {
            s.gs.frame_dirty = true;
            return;
        }
        u8* const vram = s.gs.vram;
        const Format& ff = *p.fb.fmt;
        const u32 log_w = ff.log_w, page_mask = ff.page_w - 1, log_h = ff.log_h, page_h_mask = ff.page_h - 1;
        const u32 page_stride = 8192u * p.fb.pages;
        const u32 alpha_bit = (((color >> 31) | (p.fba ? 1u : 0u)) & 1u) << 15;
        const u32 solid = ((color >> 3) & 0x1Fu) | ((color >> 6) & 0x3E0u) | ((color >> 9) & 0x7C00u) | alpha_bit;
        u32 lut[2][3][32];
        if (blend) {
            for (u32 ab = 0; ab < 2; ab++) {
                const u32 dalpha = ab ? 0x80000000u : 0u;
                for (u32 k = 0; k < 3; k++) {
                    for (u32 v = 0; v < 32; v++) {
                        const u32 dst = ((v << 3) << (k * 8)) | dalpha;
                        const u32 c = p.blend(color, dst);
                        lut[ab][k][v] = ((c >> (k * 8 + 3)) & 0x1Fu) << (k * 5);
                    }
                }
            }
        }
        for (int yi = y0; yi <= y1; yi++) {
            const u32 sy = (u32)yi;
            const u16* off = ff.offset.data() + ((size_t)(sy & page_h_mask) << log_w);
            const u32 row_base = p.fb.base + (sy >> log_h) * page_stride;
            for (int xi = x0; xi <= x1; xi++) {
                const u32 x = (u32)xi;
                const u32 a = (row_base + ((x >> log_w) << 13) + ((u32)off[x & page_mask] << 1)) & kVramMask;
                if (!blend) {
                    wr16(vram + a, (u16)solid);
                } else {
                    const u32 old = rd16(vram + a);
                    const u32 ab = old >> 15;
                    const u32 nr = lut[ab][0][old & 31u] | lut[ab][1][(old >> 5) & 31u] |
                                   lut[ab][2][(old >> 10) & 31u] | alpha_bit;
                    wr16(vram + a, (u16)nr);
                }
            }
        }
        s.gs.frame_dirty = true;
        return;
    }

    // 32-bit targets, the usual case: work on whole rows with everything held in locals. The
    // source is constant, so blending is a function of the destination byte alone unless the
    // destination alpha takes part.
    if (!date && p.fb.fmt->store == 32 && p.fb.fmt->shift == 0 && (ztst == 1 || p.zs.fmt->store == 32) &&
        (!write_z || p.zs.fmt->store == 32) && !(blend && p.blend.c == 1)) {
        u8* const vram = s.gs.vram;
        u32 lut[3][256];
        for (u32 v = 0; v < 256; v++) {
            const u32 c = blend ? p.blend(color, v * 0x010101u) : color;
            for (u32 k = 0; k < 3; k++) lut[k][v] = c & (0xFFu << (k * 8));
        }
        const u32 alpha = (color | (p.fba ? 0x80000000u : 0u)) & 0xFF000000u;
        // Bits that keep their old value: FBMSK plus the byte a 24-bit format does not store.
        const u32 keep = mask | (p.fb.fmt->bits == 24 ? 0xFF000000u : 0u);
        const u32 solid = (color & 0xFFFFFFu) | alpha;
        const bool read_fb = blend || keep;
        const bool use_z = ztst >= 2 || write_z;
        const u32 zbits = p.zmax;
        struct Row { const u16* off; u32 base; };
        auto row_of = [](const Surface& su, u32 y) {
            const Format& f = *su.fmt;
            return Row{f.offset.data() + ((size_t)(y & (f.page_h - 1)) << f.log_w), su.base + (y >> f.log_h) * su.pages * 8192u};
        };
        auto addr = [](const Row& r, u32 x) { return (r.base + (x >> 6) * 8192u + r.off[x & 63u] * 4u) & kVramMask; };
        for (int yi = y0; yi <= y1; yi++) {
            const Row fr = row_of(p.fb, (u32)yi), zr = use_z ? row_of(p.zs, (u32)yi) : fr;
            for (u32 x = (u32)x0; x <= (u32)x1 && x1 >= x0; x++) {
                if (use_z) {
                    u8* zp = vram + addr(zr, x);
                    const u32 old = rd32(zp), zcur = old & zbits;
                    if (ztst == 2 ? z < zcur : (ztst == 3 && z <= zcur)) continue;
                    if (write_z) wr32(zp, (old & ~zbits) | z);
                }
                if (!write_fb) continue;
                u8* fp = vram + addr(fr, x);
                u32 c = solid;
                if (read_fb) {
                    const u32 dst = rd32(fp);
                    if (blend)
                        c = lut[0][dst & 255u] | lut[1][(dst >> 8) & 255u] | lut[2][(dst >> 16) & 255u] | alpha;
                    c = (c & ~keep) | (dst & keep);
                }
                wr32(fp, c);
            }
        }
        s.gs.frame_dirty = true;
        return;
    }
    for (int yi = y0; yi <= y1; yi++)
        for (int xi = x0; xi <= x1; xi++) {
            const u32 x = (u32)xi, y = (u32)yi;
            const u32 dst = need_dst ? raw_to_rgba8(surf_get_raw(s, p.fb, x, y), p.fb.psm, p.fb.bpp) : 0;
            if (date && (dst >> 31) != datm) continue;
            if (ztst >= 2) {
                const u32 zcur = surf_get_raw(s, p.zs, x, y);
                if (ztst == 2 ? z < zcur : z <= zcur) continue;
            }
            if (write_z) surf_set_raw(s, p.zs, x, y, z);
            if (!write_fb) continue;
            u32 c = color;
            if (blend) c = p.blend(c, dst);
            if (p.dthe) {
                const s32 d = p.dimx[yi & 3][xi & 3];
                auto dit = [&](u32 ch) -> u32 {
                    const s32 v = (s32)ch + d;
                    return p.blend.clamp ? (u32)(v < 0 ? 0 : (v > 255 ? 255 : v)) : ((u32)v & 0xFFu);
                };
                c = (c & 0xFF000000u) | dit(c & 0xFFu) | (dit((c >> 8) & 0xFFu) << 8) |
                    (dit((c >> 16) & 0xFFu) << 16);
            }
            if (p.fba) c |= 0x80000000u;
            if (mask) c = (c & ~mask) | (dst & mask);
            surf_set_raw(s, p.fb, x, y, rgba8_to_raw(c, p.fb));
        }
    s.gs.frame_dirty = true;
}

// Fast path for flat textured sprites in screen-space UV mode without depth, fog, alpha test,
// destination alpha test or write mask: the colour is constant and the per-pixel work reduces
// to a row-hoisted texture lookup, optional blend and framebuffer store.
inline s32 clamp255(s32 v) {
    v &= ~(v >> 31);
    const s32 t = v - 255;
    return v - (t & ~(t >> 31));
}

template <int kMode>
inline u32 blend_fast(u32 src, u32 dst) {
    const s32 sr = (s32)(src & 0xFFu), sg = (s32)((src >> 8) & 0xFFu), sb = (s32)((src >> 16) & 0xFFu);
    const s32 dr = (s32)(dst & 0xFFu), dg = (s32)((dst >> 8) & 0xFFu), db = (s32)((dst >> 16) & 0xFFu);
    const s32 f = (kMode == 2 || kMode == 4) ? (s32)(dst >> 24) : (s32)(src >> 24);
    s32 r, g, b;
    if (kMode == 1 || kMode == 2) {
        r = (((sr - dr) * f) >> 7) + dr;
        g = (((sg - dg) * f) >> 7) + dg;
        b = (((sb - db) * f) >> 7) + db;
    } else {
        r = ((sr * f) >> 7) + dr;
        g = ((sg * f) >> 7) + dg;
        b = ((sb * f) >> 7) + db;
    }
    r = clamp255(r);
    g = clamp255(g);
    b = clamp255(b);
    return (src & 0xFF000000u) | (u32)r | ((u32)g << 8) | ((u32)b << 16);
}

template <int kFb, int kTex, int kBlend>
void sprite_fast(System& s, Pipeline& p, const Gs::Vertex& a, const Gs::Vertex& b,
                 int minx, int miny, int maxx, int maxy) {
    Gs& gs = s.gs;
    const Sampler& tx = p.tex;
    const Format& tf = *tx.su.fmt;
    const u32 tbase = tx.su.base, tpages = tx.su.pages;
    const u16* tf_off = tf.offset.data();
    const s32 r0 = (s32)b.r, g0 = (s32)b.g, bl0 = (s32)b.b, a0 = (s32)b.a;
    const u32 tfx = p.tfx;
    const bool tcc = p.tcc;
    const bool fba = p.fba;
    const u32 au_mode = tx.au.mode, av_mode = tx.av.mode;
    const int au_size = tx.au.size, av_size = tx.av.size;
    const u32 au_mask = (u32)(au_size - 1), av_mask = (u32)(av_size - 1);
    const double inv_dx = 1.0 / (double)(b.x - a.x);
    const double inv_dy = 1.0 / (double)(b.y - a.y);
    const float du_dx = (float)(((double)b.u - (double)a.u) * 16.0 * inv_dx);
    const float tx0 = (float)(((double)minx * 16 - (double)a.x) * inv_dx);
    const float u_start = (float)a.u + ((float)b.u - (float)a.u) * tx0;
    u8* const vram = gs.vram;
    for (int y = miny; y <= maxy; y++) {
        const float ty = (float)(((double)y * 16 - (double)a.y) * inv_dy);
        const float vval = (float)a.v + ((float)b.v - (float)a.v) * ty;
        const int vraw = (int)floorf(vval * (1.0f / 16.0f) + 1.0f / 256.0f);
        u32 vv;
        if (av_mode == 0) vv = (u32)vraw & av_mask;
        else {
            const int cr = vraw < 0 ? 0 : (vraw >= av_size ? av_size - 1 : vraw);
            vv = (u32)cr;
        }
        vv &= 2047u;
        const u16* toff = tf_off + ((size_t)(vv & (tf.page_h - 1)) << tf.log_w);
        const u32 trow_base = tbase + (vv >> tf.log_h) * tpages * 8192u;
        p.fb_row.set_row((u32)y);
        const u16* foff = p.fb_row.off;
        const u32 frow_base = p.fb_row.row_base;
        float val_u = u_start;
        for (int x = minx; x <= maxx; x++, val_u += du_dx) {
            const int uraw = (int)floorf(val_u * (1.0f / 16.0f) + 1.0f / 256.0f);
            u32 uu;
            if (au_mode == 0) uu = (u32)uraw & au_mask;
            else {
                const int cr = uraw < 0 ? 0 : (uraw >= au_size ? au_size - 1 : uraw);
                uu = (u32)cr;
            }
            uu &= 2047u;
            u32 texel;
            if (kTex == 0) {
                const u32 ta = (trow_base + ((uu >> 6) << 13) + ((u32)toff[uu & 63] << 2)) & kVramMask;
                texel = rd32(vram + ta);
            } else if (kTex == 2) {
                const u32 ta = (trow_base + ((uu >> 6) << 13) + ((u32)toff[uu & 63] << 1)) & kVramMask;
                const u32 raw16 = rd16(vram + ta);
                const u32 rgb = ((raw16 & 0x1Fu) << 3) | ((raw16 & 0x3E0u) << 6) | ((raw16 & 0x7C00u) << 9);
                if (raw16 & 0x8000u) texel = rgb | tx.texa_hi;
                else if (tx.aem && rgb == 0) texel = 0;
                else texel = rgb | tx.texa_lo;
            } else {
                const u32 ta = (trow_base + ((uu >> 6) << 13) + ((u32)toff[uu & 63] << 2)) & kVramMask;
                const u32 raw = rd32(vram + ta) & 0xFFFFFFu;
                if (tx.aem && raw == 0) texel = 0;
                else texel = raw | tx.texa_lo;
            }
            s32 cr = r0, cg = g0, cb = bl0, ca = a0;
            const s32 tr = (s32)(texel & 0xFFu), tg = (s32)((texel >> 8) & 0xFFu);
            const s32 tb = (s32)((texel >> 16) & 0xFFu), ta = (s32)(texel >> 24);
            if (tfx == 1) {
                cr = tr; cg = tg; cb = tb;
                if (tcc) ca = ta;
            } else {
                const s32 add = tfx >= 2 ? ca : 0;
                const s32 r = ((cr * tr) >> 7) + add;
                const s32 g = ((cg * tg) >> 7) + add;
                const s32 bl = ((cb * tb) >> 7) + add;
                cr = r > 255 ? 255 : r;
                cg = g > 255 ? 255 : g;
                cb = bl > 255 ? 255 : bl;
                if (tcc) {
                    if (tfx == 0) { const s32 al = (ca * ta) >> 7; ca = al > 255 ? 255 : al; }
                    else if (tfx == 2) { const s32 al = ca + ta; ca = al > 255 ? 255 : al; }
                    else ca = ta;
                }
            }
            u32 color = (u32)cr | ((u32)cg << 8) | ((u32)cb << 16) | ((u32)ca << 24);
            if constexpr (kFb == 0) {
                const u32 fa = (frow_base + ((u32)(x >> 6) << 13) + ((u32)foff[(u32)x & 63] << 2)) & kVramMask;
                if constexpr (kBlend != 0) {
                    if (!gs.pabe || (color >> 31)) {
                        const u32 dst = rd32(vram + fa);
                        color = blend_fast<kBlend>(color, dst);
                    }
                }
                if (fba) color |= 0x80000000u;
                wr32(vram + fa, color);
            } else if constexpr (kFb == 1) {
                const u32 fa = (frow_base + ((u32)(x >> 6) << 13) + ((u32)foff[(u32)x & 63] << 2)) & kVramMask;
                const u32 raw = rd32(vram + fa);
                if constexpr (kBlend != 0) {
                    if (!gs.pabe || (color >> 31)) {
                        const u32 dst = raw | 0x80000000u;
                        color = blend_fast<kBlend>(color, dst);
                    }
                }
                if (fba) color |= 0x80000000u;
                wr32(vram + fa, (raw & 0xFF000000u) | (color & 0xFFFFFFu));
            } else {
                const u32 fa = (frow_base + ((u32)(x >> 6) << 13) + ((u32)foff[(u32)x & 63] << 1)) & kVramMask;
                if constexpr (kBlend != 0) {
                    if (!gs.pabe || (color >> 31)) {
                        const u32 raw16 = rd16(vram + fa);
                        const u32 dst = ((raw16 & 0x1Fu) << 3) | ((raw16 & 0x3E0u) << 6) |
                                        ((raw16 & 0x7C00u) << 9) | ((raw16 & 0x8000u) << 16);
                        color = blend_fast<kBlend>(color, dst);
                    }
                }
                if (fba) color |= 0x80000000u;
                const u32 raw16 = ((color >> 3) & 0x1Fu) | ((color >> 6) & 0x3E0u) |
                                  ((color >> 9) & 0x7C00u) | ((color >> 16) & 0x8000u);
                wr16(vram + fa, (u16)raw16);
            }
        }
    }
    gs.frame_dirty = true;
}

template <int kFb, int kTex>
void sprite_fast_blend(System& s, Pipeline& p, const Gs::Vertex& a, const Gs::Vertex& b,
                       int minx, int miny, int maxx, int maxy, int blend_kind) {
    switch (blend_kind) {
        case 0: sprite_fast<kFb, kTex, 0>(s, p, a, b, minx, miny, maxx, maxy); break;
        case 1: sprite_fast<kFb, kTex, 1>(s, p, a, b, minx, miny, maxx, maxy); break;
        case 2: sprite_fast<kFb, kTex, 2>(s, p, a, b, minx, miny, maxx, maxy); break;
        case 3: sprite_fast<kFb, kTex, 3>(s, p, a, b, minx, miny, maxx, maxy); break;
        default: sprite_fast<kFb, kTex, 4>(s, p, a, b, minx, miny, maxx, maxy); break;
    }
}

// Specialised DECAL sprite kernel (TFX=1, TCC=0): pixel alpha is the constant vertex alpha,
// so no modulate/alpha branches remain in the inner loop.
template <int kFb, int kTex, int kBlend>
void sprite_decal(System& s, Pipeline& p, const Gs::Vertex& a, const Gs::Vertex& b,
                  int minx, int miny, int maxx, int maxy) {
    Gs& gs = s.gs;
    const Sampler& tx = p.tex;
    const Format& tf = *tx.su.fmt;
    const u16* tf_off = tf.offset.data();
    const u32 tbase = tx.su.base, tpages = tx.su.pages;
    const u32 a0 = (u32)b.a;
    const u32 alpha_word = a0 << 24;
    const u32 fba_mask = p.fba ? 0x80000000u : 0u;
    const bool do_blend = (kBlend != 0) && (!gs.pabe || a0 >= 0x80u);
    const bool clamp_u = tx.au.mode != 0, clamp_v = tx.av.mode != 0;
    const int usize = tx.au.size, vsize = tx.av.size;
    const u32 umask = (u32)(usize - 1), vmask = (u32)(vsize - 1);
    const double inv_dx = 1.0 / (double)(b.x - a.x);
    const double inv_dy = 1.0 / (double)(b.y - a.y);
    const float du_dx = (float)(((double)b.u - (double)a.u) * 16.0 * inv_dx);
    const float tx0 = (float)(((double)minx * 16 - (double)a.x) * inv_dx);
    const float u_start = (float)a.u + ((float)b.u - (float)a.u) * tx0;
    u8* const vram = gs.vram;
    for (int y = miny; y <= maxy; y++) {
        const float ty = (float)(((double)y * 16 - (double)a.y) * inv_dy);
        const float vval = (float)a.v + ((float)b.v - (float)a.v) * ty;
        const int vraw = (int)floorf(vval * (1.0f / 16.0f) + 1.0f / 256.0f);
        u32 vv;
        if (!clamp_v) vv = (u32)vraw & vmask;
        else vv = (u32)(vraw < 0 ? 0 : (vraw >= vsize ? vsize - 1 : vraw));
        vv &= 2047u;
        const u16* toff = tf_off + ((size_t)(vv & (tf.page_h - 1)) << tf.log_w);
        const u32 trow_base = tbase + (vv >> tf.log_h) * tpages * 8192u;
        p.fb_row.set_row((u32)y);
        const u16* foff = p.fb_row.off;
        const u32 frow_base = p.fb_row.row_base;
        float val_u = u_start;
        for (int x = minx; x <= maxx; x++, val_u += du_dx) {
            const int uraw = (int)floorf(val_u * (1.0f / 16.0f) + 1.0f / 256.0f);
            u32 uu;
            if (!clamp_u) uu = (u32)uraw & umask;
            else uu = (u32)(uraw < 0 ? 0 : (uraw >= usize ? usize - 1 : uraw));
            uu &= 2047u;
            u32 texel;
            if (kTex == 0) {
                const u32 ta = (trow_base + ((uu >> 6) << 13) + ((u32)toff[uu & 63] << 2)) & kVramMask;
                texel = rd32(vram + ta);
            } else if (kTex == 2) {
                const u32 ta = (trow_base + ((uu >> 6) << 13) + ((u32)toff[uu & 63] << 1)) & kVramMask;
                const u32 raw16 = rd16(vram + ta);
                const u32 rgb = ((raw16 & 0x1Fu) << 3) | ((raw16 & 0x3E0u) << 6) | ((raw16 & 0x7C00u) << 9);
                if (raw16 & 0x8000u) texel = rgb | tx.texa_hi;
                else if (tx.aem && rgb == 0) texel = 0;
                else texel = rgb | tx.texa_lo;
            } else {
                const u32 ta = (trow_base + ((uu >> 6) << 13) + ((u32)toff[uu & 63] << 2)) & kVramMask;
                const u32 raw = rd32(vram + ta) & 0xFFFFFFu;
                if (tx.aem && raw == 0) texel = 0;
                else texel = raw | tx.texa_lo;
            }
            u32 color = (texel & 0x00FFFFFFu) | alpha_word;
            if constexpr (kFb == 0) {
                const u32 fa = (frow_base + ((u32)(x >> 6) << 13) + ((u32)foff[(u32)x & 63] << 2)) & kVramMask;
                if constexpr (kBlend != 0) {
                    if (do_blend) {
                        const u32 dst = rd32(vram + fa);
                        color = blend_fast<kBlend>(color, dst);
                    }
                }
                color |= fba_mask;
                wr32(vram + fa, color);
            } else if constexpr (kFb == 1) {
                const u32 fa = (frow_base + ((u32)(x >> 6) << 13) + ((u32)foff[(u32)x & 63] << 2)) & kVramMask;
                const u32 raw = rd32(vram + fa);
                if constexpr (kBlend != 0) {
                    if (do_blend) {
                        const u32 dst = raw | 0x80000000u;
                        color = blend_fast<kBlend>(color, dst);
                    }
                }
                color |= fba_mask;
                wr32(vram + fa, (raw & 0xFF000000u) | (color & 0xFFFFFFu));
            } else {
                const u32 fa = (frow_base + ((u32)(x >> 6) << 13) + ((u32)foff[(u32)x & 63] << 1)) & kVramMask;
                if constexpr (kBlend != 0) {
                    if (do_blend) {
                        const u32 raw16 = rd16(vram + fa);
                        const u32 dst = ((raw16 & 0x1Fu) << 3) | ((raw16 & 0x3E0u) << 6) |
                                        ((raw16 & 0x7C00u) << 9) | ((raw16 & 0x8000u) << 16);
                        color = blend_fast<kBlend>(color, dst);
                    }
                }
                color |= fba_mask;
                const u32 raw16 = ((color >> 3) & 0x1Fu) | ((color >> 6) & 0x3E0u) |
                                  ((color >> 9) & 0x7C00u) | ((color >> 16) & 0x8000u);
                wr16(vram + fa, (u16)raw16);
            }
        }
    }
    gs.frame_dirty = true;
}

template <int kFb, int kTex>
void sprite_decal_blend(System& s, Pipeline& p, const Gs::Vertex& a, const Gs::Vertex& b,
                        int minx, int miny, int maxx, int maxy, int blend_kind) {
    switch (blend_kind) {
        case 0: sprite_decal<kFb, kTex, 0>(s, p, a, b, minx, miny, maxx, maxy); break;
        case 1: sprite_decal<kFb, kTex, 1>(s, p, a, b, minx, miny, maxx, maxy); break;
        case 2: sprite_decal<kFb, kTex, 2>(s, p, a, b, minx, miny, maxx, maxy); break;
        case 3: sprite_decal<kFb, kTex, 3>(s, p, a, b, minx, miny, maxx, maxy); break;
        default: sprite_decal<kFb, kTex, 4>(s, p, a, b, minx, miny, maxx, maxy); break;
    }
}

template <int kFb>
void sprite_decal_fb(System& s, Pipeline& p, const Gs::Vertex& a, const Gs::Vertex& b,
                     int minx, int miny, int maxx, int maxy, int tex_kind, int blend_kind) {
    if (tex_kind == 0) sprite_decal_blend<kFb, 0>(s, p, a, b, minx, miny, maxx, maxy, blend_kind);
    else if (tex_kind == 2) sprite_decal_blend<kFb, 2>(s, p, a, b, minx, miny, maxx, maxy, blend_kind);
    else sprite_decal_blend<kFb, 1>(s, p, a, b, minx, miny, maxx, maxy, blend_kind);
}

template <int kFb>
void sprite_fast_fb(System& s, Pipeline& p, const Gs::Vertex& a, const Gs::Vertex& b,
                    int minx, int miny, int maxx, int maxy, int tex_kind, int blend_kind) {
    if (tex_kind == 0) sprite_fast_blend<kFb, 0>(s, p, a, b, minx, miny, maxx, maxy, blend_kind);
    else if (tex_kind == 2) sprite_fast_blend<kFb, 2>(s, p, a, b, minx, miny, maxx, maxy, blend_kind);
    else sprite_fast_blend<kFb, 1>(s, p, a, b, minx, miny, maxx, maxy, blend_kind);
}

struct Scissor { int x0, y0, x1, y1; };
Scissor scissor_of(const System& s) {
    const u64 sc = s.gs.scissor[(s.gs_prim_attr() >> 9) & 1u];
    return {(int)(sc & 0x7FFu), (int)((sc >> 32) & 0x7FFu), (int)((sc >> 16) & 0x7FFu), (int)((sc >> 48) & 0x7FFu)};
}

// First integer pixel at or after a 12.4 coordinate: the GS samples at integer positions.
inline int ceil4(s32 v) { return (v + 15) >> 4; }

void raster_triangle(System& s, const Gs::Vertex& a, const Gs::Vertex& b0, const Gs::Vertex& c0) {
    const u32 attr = s.gs_prim_attr();
    const bool gouraud = (attr & 0x08u) != 0;
    const Gs::Vertex& flat = c0;
    s64 area = (s64)(b0.x - a.x) * (c0.y - a.y) - (s64)(b0.y - a.y) * (c0.x - a.x);
    if (area == 0) return;
    const Gs::Vertex& b = area > 0 ? b0 : c0;
    const Gs::Vertex& c = area > 0 ? c0 : b0;
    if (area < 0) area = -area;

    const Scissor sc = scissor_of(s);
    const int minx = std::max(sc.x0, ceil4(std::min(a.x, std::min(b.x, c.x))));
    const int maxx = std::min(sc.x1, std::max(a.x, std::max(b.x, c.x)) >> 4);
    const int miny = std::max(sc.y0, ceil4(std::min(a.y, std::min(b.y, c.y))));
    const int maxy = std::min(sc.y1, std::max(a.y, std::max(b.y, c.y)) >> 4);

    // Edge functions with a top-left fill rule, so shared edges are drawn exactly once.
    struct Edge { s64 dx, dy, bias; const Gs::Vertex* o; };
    auto edge = [](const Gs::Vertex& p, const Gs::Vertex& q) {
        Edge e{(s64)q.x - p.x, (s64)q.y - p.y, 0, &p};
        const bool top_left = e.dy < 0 || (e.dy == 0 && e.dx > 0);
        e.bias = top_left ? 0 : -1;
        return e;
    };
    const Edge e0 = edge(b, c), e1 = edge(c, a), e2 = edge(a, b);
    auto eval = [](const Edge& e, int px, int py) {
        return e.dx * ((s64)py * 16 - e.o->y) - e.dy * ((s64)px * 16 - e.o->x);
    };
    const double inv = 1.0 / (double)area;
    Pipeline pipe(s);
    Fragment f;
    // Attribute gradients along X in double, then kept in float registers per pixel.
    const double dw0d = -(double)(e0.dy * 16) * inv;
    const double dw1d = -(double)(e1.dy * 16) * inv;
    const double dw2d = -(double)(e2.dy * 16) * inv;
    const s64 sx0 = e0.dy * 16, sx1 = e1.dy * 16, sx2 = e2.dy * 16;
    const double dz_dx = dw0d * a.z + dw1d * b.z + dw2d * c.z;
    const float du_dx = (float)(dw0d * a.u + dw1d * b.u + dw2d * c.u);
    const float dv_dx = (float)(dw0d * a.v + dw1d * b.v + dw2d * c.v);
    const float ds_dx = (float)(dw0d * (double)a.s + dw1d * (double)b.s + dw2d * (double)c.s);
    const float dt_dx = (float)(dw0d * (double)a.t + dw1d * (double)b.t + dw2d * (double)c.t);
    const float dq_dx = (float)(dw0d * (double)a.q + dw1d * (double)b.q + dw2d * (double)c.q);
    const float df_dx = (float)(dw0d * a.fog + dw1d * b.fog + dw2d * c.fog);
    const float dr_dx = gouraud ? (float)(dw0d * a.r + dw1d * b.r + dw2d * c.r) : 0.0f;
    const float dg_dx = gouraud ? (float)(dw0d * a.g + dw1d * b.g + dw2d * c.g) : 0.0f;
    const float db_dx = gouraud ? (float)(dw0d * a.b + dw1d * b.b + dw2d * c.b) : 0.0f;
    const float da_dx = gouraud ? (float)(dw0d * a.a + dw1d * b.a + dw2d * c.a) : 0.0f;
    if (!gouraud) {
        f.r = (float)flat.r; f.g = (float)flat.g; f.b = (float)flat.b; f.a = (float)flat.a;
    }
    for (int y = miny; y <= maxy; y++) {
        s64 v0 = eval(e0, minx, y), v1 = eval(e1, minx, y), v2 = eval(e2, minx, y);
        const double d0 = (double)v0 * inv, d1 = (double)v1 * inv, d2 = (double)v2 * inv;
        const float w0 = (float)d0, w1 = (float)d1, w2 = (float)d2;
        double zval = d0 * a.z + d1 * b.z + d2 * c.z;
        float val_u = w0 * a.u + w1 * b.u + w2 * c.u;
        float val_v = w0 * a.v + w1 * b.v + w2 * c.v;
        float val_s = w0 * a.s + w1 * b.s + w2 * c.s;
        float val_t = w0 * a.t + w1 * b.t + w2 * c.t;
        float val_q = w0 * a.q + w1 * b.q + w2 * c.q;
        float val_f = w0 * a.fog + w1 * b.fog + w2 * c.fog;
        float val_r = 0, val_g = 0, val_b = 0, val_a = 0;
        if (gouraud) {
            val_r = w0 * a.r + w1 * b.r + w2 * c.r;
            val_g = w0 * a.g + w1 * b.g + w2 * c.g;
            val_b = w0 * a.b + w1 * b.b + w2 * c.b;
            val_a = w0 * a.a + w1 * b.a + w2 * c.a;
        }
        pipe.set_row((u32)y);
        f.y = y;
        for (int x = minx; x <= maxx; x++, v0 -= sx0, v1 -= sx1, v2 -= sx2) {
            if (v0 + e0.bias >= 0 && v1 + e1.bias >= 0 && v2 + e2.bias >= 0) {
                f.x = x;
                f.z = (u32)std::clamp(zval + 0.5, 0.0, 4294967295.0);
                if (gouraud) {
                    f.r = val_r; f.g = val_g; f.b = val_b; f.a = val_a;
                }
                // Texture coordinates, fog and Z are interpolated regardless of IIP.
                f.u = val_u; f.v = val_v;
                f.s = val_s; f.t = val_t; f.q = val_q;
                f.fog = val_f;
                shade_pixel(s, pipe, f);
            }
            zval += dz_dx;
            val_u += du_dx; val_v += dv_dx;
            val_s += ds_dx; val_t += dt_dx; val_q += dq_dx;
            val_f += df_dx;
            if (gouraud) { val_r += dr_dx; val_g += dg_dx; val_b += db_dx; val_a += da_dx; }
        }
    }
}

}  // namespace

// ---------------------------------------------------------------------------------------------
// Primitive rasterization
// ---------------------------------------------------------------------------------------------

void System::gs_draw_triangle(const Gs::Vertex& a, const Gs::Vertex& b, const Gs::Vertex& c) {
    gs_prims++;
    GsProfScope prof;
    if (prof.on) {
        prof.key = gs_prof_key(*this, "tri");
        const s64 ar = (s64)(b.x - a.x) * (c.y - a.y) - (s64)(b.y - a.y) * (c.x - a.x);
        prof.pixels = (u64)(ar < 0 ? -ar : ar) / 512u;  // before scissoring
    }
    raster_triangle(*this, a, b, c);
}

void System::gs_draw_sprite(const Gs::Vertex& a, const Gs::Vertex& b) {
    gs_prims++;
    if (a.x == b.x || a.y == b.y) return;
    const Scissor sc = scissor_of(*this);
    const int minx = std::max(sc.x0, ceil4(std::min(a.x, b.x)));
    const int maxx = std::min(sc.x1, ceil4(std::max(a.x, b.x)) - 1);
    const int miny = std::max(sc.y0, ceil4(std::min(a.y, b.y)));
    const int maxy = std::min(sc.y1, ceil4(std::max(a.y, b.y)) - 1);

    GsProfScope prof;
    if (prof.on) {
        prof.key = gs_prof_key(*this, "sprite");
        if (maxx >= minx && maxy >= miny) prof.pixels = (u64)(maxx - minx + 1) * (u64)(maxy - miny + 1);
    }

    // Colour, Z, fog and Q are flat and come from the second vertex.
    Pipeline pipe(*this);
    if (!(pipe.attr & 0x30u)) {
        const u32 color = (b.r & 255u) | ((b.g & 255u) << 8) | ((b.b & 255u) << 16) | ((b.a & 255u) << 24);
        fill_flat(*this, pipe, color, b.z, minx, miny, maxx, maxy);
        return;
    }
    if (minx > maxx || miny > maxy) return;
#ifndef MANTA_NO_SPRITE_FAST
    if ((pipe.attr & 0x10u) && (pipe.attr & 0x100u) && !(pipe.attr & 0x20u) && !pipe.use_z &&
        !pipe.tex.bilinear && !pipe.dthe &&
        !(pipe.test & 1ull) && !(pipe.test & (1ull << 14)) && pipe.mask == 0 &&
        pipe.tex.au.mode <= 1 && pipe.tex.av.mode <= 1 && pipe.tex.kind <= 2 && pipe.fb_row.kind <= 2) {
        int blend_kind = 0;
        bool fast_ok = true;
        const bool decal = (pipe.tfx == 1) && !pipe.tcc;
        if (pipe.attr & 0x40u) {
            const int m = pipe.blend.mode;
            if (!pipe.blend.clamp || m < 1 || m > 4) fast_ok = false;
            else if (m == 1 && !pipe.tcc && b.a == 0x80) blend_kind = 0;  // identity blend
            else if (decal && gs.pabe && b.a < 0x80) blend_kind = 0;        // PABE: alpha MSB=0, no blend
            else blend_kind = m;
        }
        if (fast_ok) {
            const int tk = (int)pipe.tex.kind;
            if (decal) {
                switch (pipe.fb_row.kind) {
                    case 0: sprite_decal_fb<0>(*this, pipe, a, b, minx, miny, maxx, maxy, tk, blend_kind); return;
                    case 1: sprite_decal_fb<1>(*this, pipe, a, b, minx, miny, maxx, maxy, tk, blend_kind); return;
                    default: sprite_decal_fb<2>(*this, pipe, a, b, minx, miny, maxx, maxy, tk, blend_kind); return;
                }
            }
            switch (pipe.fb_row.kind) {
                case 0: sprite_fast_fb<0>(*this, pipe, a, b, minx, miny, maxx, maxy, tk, blend_kind); return;
                case 1: sprite_fast_fb<1>(*this, pipe, a, b, minx, miny, maxx, maxy, tk, blend_kind); return;
                default: sprite_fast_fb<2>(*this, pipe, a, b, minx, miny, maxx, maxy, tk, blend_kind); return;
            }
        }
    }
#endif
    Fragment f;
    f.z = b.z;
    f.r = (float)b.r; f.g = (float)b.g; f.b = (float)b.b; f.a = (float)b.a;
    f.q = b.q;
    f.fog = (float)b.fog;
    const double inv_dx = 1.0 / (b.x - a.x), inv_dy = 1.0 / (b.y - a.y);
    const float du_dx = (float)(((double)b.u - (double)a.u) * 16.0 * inv_dx);
    const float ds_dx = (float)(((double)b.s - (double)a.s) * 16.0 * inv_dx);
    for (int y = miny; y <= maxy; y++) {
        const float ty = (float)((y * 16 - a.y) * inv_dy);
        pipe.set_row((u32)y);
        f.y = y;
        f.v = (float)a.v + ((float)b.v - (float)a.v) * ty;
        f.t = a.t + (b.t - a.t) * ty;
        const float tx0 = (float)((minx * 16 - a.x) * inv_dx);
        float val_u = (float)a.u + ((float)b.u - (float)a.u) * tx0;
        float val_s = a.s + (b.s - a.s) * tx0;
        for (int x = minx; x <= maxx; x++) {
            f.x = x;
            f.u = val_u;
            f.s = val_s;
            shade_pixel(*this, pipe, f);
            val_u += du_dx;
            val_s += ds_dx;
        }
    }
}

void System::gs_draw_line(const Gs::Vertex& a, const Gs::Vertex& b) {
    gs_prims++;
    const bool gouraud = (gs_prim_attr() & 0x08u) != 0;
    const int span = std::max(std::abs(b.x - a.x), std::abs(b.y - a.y));
    const int steps = std::min((span + 15) >> 4, 4096);
    Pipeline pipe(*this);
    Fragment f;
    for (int i = 0; i < std::max(steps, 1); i++) {  // the end point is not drawn
        const float t = steps ? (float)i / (float)steps : 0.0f;
        f.x = (int)floorf(((float)a.x + (float)(b.x - a.x) * t) / 16.0f + 0.5f);
        f.y = (int)floorf(((float)a.y + (float)(b.y - a.y) * t) / 16.0f + 0.5f);
        if (!gs_scissor_ok(f.x, f.y)) continue;
        auto mix = [t](float p, float q) { return p + (q - p) * t; };
        const Gs::Vertex& c0 = gouraud ? a : b;
        f.r = mix((float)c0.r, (float)b.r);
        f.g = mix((float)c0.g, (float)b.g);
        f.b = mix((float)c0.b, (float)b.b);
        f.a = mix((float)c0.a, (float)b.a);
        f.u = mix((float)a.u, (float)b.u);
        f.v = mix((float)a.v, (float)b.v);
        f.s = mix(a.s, b.s);
        f.t = mix(a.t, b.t);
        f.q = mix(a.q, b.q);
        f.fog = mix((float)a.fog, (float)b.fog);
        f.z = (u32)((double)a.z + ((double)b.z - (double)a.z) * t);
        pipe.set_row((u32)f.y);
        shade_pixel(*this, pipe, f);
    }
}

void System::gs_draw_point(const Gs::Vertex& a) {
    gs_prims++;
    Pipeline pipe(*this);
    Fragment f;
    f.x = (a.x + 8) >> 4;
    f.y = (a.y + 8) >> 4;
    if (!gs_scissor_ok(f.x, f.y)) return;
    f.z = a.z;
    f.r = (float)a.r; f.g = (float)a.g; f.b = (float)a.b; f.a = (float)a.a;
    f.u = (float)a.u; f.v = (float)a.v;
    f.s = a.s; f.t = a.t; f.q = a.q;
    f.fog = (float)a.fog;
    pipe.set_row((u32)f.y);
    shade_pixel(*this, pipe, f);
}

// ---------------------------------------------------------------------------------------------
// Vertex assembly
// ---------------------------------------------------------------------------------------------

// Add a vertex to the primitive assembly. `skip` is the XYZ2/XYZF2 ADC bit
// (or an XYZ3/XYZF3 write): the vertex is still queued (PCSX2 VertexKick),
// but if it completes the batch the resulting primitive is discarded.
void System::gs_vertex_kick(const Gs::Vertex& v, bool skip) {
    Gs& g = gs;
    int type = gs_prim_type();
    switch (type) {
        case 0:  // point
            if (!skip) gs_draw_point(v);
            break;
        case 1:  // independent lines
            g.vtx[g.vtx_count++] = v;
            if (g.vtx_count == 2) {
                if (!skip) gs_draw_line(g.vtx[0], g.vtx[1]);
                g.vtx_count = 0;
            }
            break;
        case 2:  // line strip
            if (g.vtx_count == 0) {
                g.vtx[0] = v;
                g.vtx_count = 1;
            } else {
                if (!skip) gs_draw_line(g.vtx[0], v);
                g.vtx[0] = v;
            }
            break;
        case 3:  // independent triangles
            g.vtx[g.vtx_count++] = v;
            if (g.vtx_count == 3) {
                if (!skip) gs_draw_triangle(g.vtx[0], g.vtx[1], g.vtx[2]);
                g.vtx_count = 0;
            }
            break;
        case 4:  // triangle strip
            g.vtx[g.vtx_count++] = v;
            if (g.vtx_count == 3) {
                if (!skip) gs_draw_triangle(g.vtx[0], g.vtx[1], g.vtx[2]);
                g.vtx[0] = g.vtx[1];
                g.vtx[1] = g.vtx[2];
                g.vtx_count = 2;
            }
            break;
        case 5:  // triangle fan
            g.vtx[g.vtx_count++] = v;
            if (g.vtx_count == 3) {
                if (!skip) gs_draw_triangle(g.vtx[0], g.vtx[1], g.vtx[2]);
                g.vtx[1] = g.vtx[2];
                g.vtx_count = 2;
            }
            break;
        case 6:  // sprites
            g.vtx[g.vtx_count++] = v;
            if (g.vtx_count == 2) {
                if (!skip) gs_draw_sprite(g.vtx[0], g.vtx[1]);
                g.vtx_count = 0;
            }
            break;
        default:
            break;
    }
    if (g.vtx_count > 2) g.vtx_count = 0;
}

// ---------------------------------------------------------------------------------------------
// Register file
// ---------------------------------------------------------------------------------------------

u32 System::gs_read_reg(u32 idx) {
    const Gs& g = gs;
    switch (idx & 0xFFu) {
        case 0x00: return (u32)(g.prim & 0x7FFu);
        case 0x01: return (u32)g.rgbaq;
        case 0x02: return (u32)g.st;
        case 0x03: return (u32)g.uv;
        case 0x04: return (u32)g.xyzf2;
        case 0x05: return (u32)g.xyz2;
        case 0x06: return (u32)g.tex0[0];
        case 0x07: return (u32)g.tex0[1];
        case 0x08: return (u32)g.clamp[0];
        case 0x09: return (u32)g.clamp[1];
        case 0x0A: return (u32)g.fog;
        case 0x0C: return (u32)g.xyzf3;
        case 0x0D: return (u32)g.xyz3;
        case 0x14: return (u32)g.tex1[0];
        case 0x15: return (u32)g.tex1[1];
        case 0x16: return (u32)g.tex2[0];
        case 0x17: return (u32)g.tex2[1];
        case 0x18: return (u32)g.xyoffset[0];
        case 0x19: return (u32)g.xyoffset[1];
        case 0x1A: return (u32)g.prmodecont;
        case 0x1B: return (u32)g.prmode;
        case 0x1C: return (u32)g.texclut;
        case 0x22: return (u32)g.scanmsk;
        case 0x34: return (u32)g.miptbp1[0];
        case 0x35: return (u32)g.miptbp1[1];
        case 0x36: return (u32)g.miptbp2[0];
        case 0x37: return (u32)g.miptbp2[1];
        case 0x3B: return (u32)g.texa;
        case 0x3D: return (u32)g.fogcol;
        case 0x3F: return 0;
        case 0x40: return (u32)g.scissor[0];
        case 0x41: return (u32)g.scissor[1];
        case 0x42: return (u32)g.alpha[0];
        case 0x43: return (u32)g.alpha[1];
        case 0x44: return (u32)g.dimx;
        case 0x45: return (u32)g.dthe;
        case 0x46: return (u32)g.colclamp;
        case 0x47: return (u32)g.test[0];
        case 0x48: return (u32)g.test[1];
        case 0x49: return (u32)g.pabe;
        case 0x4A: return (u32)g.fba[0];
        case 0x4B: return (u32)g.fba[1];
        case 0x4C: return (u32)g.frame[0];
        case 0x4D: return (u32)g.frame[1];
        case 0x4E: return (u32)g.zbuf[0];
        case 0x4F: return (u32)g.zbuf[1];
        case 0x50: return (u32)g.bitbltbuf;
        case 0x51: return (u32)g.trxpos;
        case 0x52: return (u32)g.trxreg;
        case 0x53: return (u32)g.trxdir;
        case 0x54: return (u32)g.hwreg;
        case 0x60: return (u32)g.siglblid;
        case 0x61: return 0;
        case 0x62: return (u32)(g.siglblid >> 32);
        default: return 0;
    }
}

void System::gs_write_reg(u32 idx, u64 data) {
    Gs& g = gs;
    idx &= 0xFFu;
    switch (idx) {
        case 0x00: {  // PRIM
            // Writing PRIM discards any partially assembled primitive.
            g.vtx_count = 0;
            g.prim = data & 0x7FFu;
            break;
        }
        case 0x01:  // RGBAQ
            g.rgbaq = data;
            break;
        case 0x02:  // ST
            g.st = data;
            break;
        case 0x03:  // UV: guest register layout U bits 0-15, V bits 16-31
            g.uv = data & 0x3FFF3FFFull;
            break;
        case 0x04:  // XYZF2
        case 0x05:  // XYZ2
        case 0x0C:  // XYZF3
        case 0x0D: {  // XYZ3
            bool z32 = (idx == 0x05 || idx == 0x0D);
            // XYZ3/XYZF3 (and the packed ADC bit, routed here as 0x0C/0x0D) queue
            // the vertex with kick suppressed instead of aborting the batch.
            bool skip_kick = (idx == 0x0C || idx == 0x0D);
            u32 attr = gs_prim_attr();
            int ctx = (int)((attr >> 9) & 1u);
            Gs::Vertex v;
            // X/Y raw fields are zero-extended u16 12.4 values; XYOFFSET is
            // subtracted as a plain integer (PCSX2 GSVertexKick behaviour).
            s32 vx = (s32)(data & 0xFFFFu) - (s32)(g.xyoffset[ctx] & 0xFFFFu);
            s32 vy = (s32)((data >> 16) & 0xFFFFu) - (s32)((g.xyoffset[ctx] >> 32) & 0xFFFFu);
            v.x = vx;
            v.y = vy;
            if (z32) {
                v.z = (u32)(data >> 32);
                v.z32 = true;
                v.fog = (u32)(g.fog & 0xFFu);
            } else {
                v.z = (u32)((data >> 32) & 0xFFFFFFu);
                v.z32 = false;
                v.fog = (u32)((data >> 56) & 0xFFu);
                g.fog = v.fog;
            }
            v.color = (u32)g.rgbaq;
            v.r = v.color & 0xFFu;
            v.g = (v.color >> 8) & 0xFFu;
            v.b = (v.color >> 16) & 0xFFu;
            v.a = (v.color >> 24) & 0xFFu;
            v.u = (u32)(g.uv & 0x3FFFu);
            v.v = (u32)((g.uv >> 16) & 0x3FFFu);
            v.s = bits_to_float((u32)(g.st & 0xFFFFFFFFull));
            v.t = bits_to_float((u32)(g.st >> 32));
            v.q = bits_to_float((u32)(g.rgbaq >> 32));
            if (v.q == 0.0f) v.q = 1.0f;
            gs_vertex_kick(v, skip_kick);
            if (idx == 0x04) g.xyzf2 = data;
            else if (idx == 0x05) g.xyz2 = data;
            else if (idx == 0x0C) g.xyzf3 = data;
            else g.xyz3 = data;
            break;
        }
        case 0x06: g.tex0[0] = data; clut_load(*this, data); break;
        case 0x07: g.tex0[1] = data; clut_load(*this, data); break;
        case 0x08: g.clamp[0] = data; break;
        case 0x09: g.clamp[1] = data; break;
        case 0x0A: g.fog = data >> 56; break;
        case 0x14: g.tex1[0] = data; break;
        case 0x15: g.tex1[1] = data; break;
        case 0x16:    // TEX2: replaces only the PSM and CLUT fields of TEX0
        case 0x17: {
            const u32 n = idx - 0x16;
            const u64 mask = (0x3Full << 20) | (~0ull << 37);
            g.tex0[n] = (g.tex0[n] & ~mask) | (data & mask);
            g.tex2[n] = data;
            clut_load(*this, g.tex0[n]);
            break;
        }
        case 0x18: g.xyoffset[0] = data & 0x0000FFFF0000FFFFull; break;
        case 0x19: g.xyoffset[1] = data & 0x0000FFFF0000FFFFull; break;
        case 0x1A:
            g.prmodecont = data & 1ull; break;
        case 0x1B:
            g.prmode = data & 0x7F8ull;
            break;
        case 0x1C: g.texclut = data; break;
        case 0x22: g.scanmsk = data & 3ull; break;
        case 0x34: g.miptbp1[0] = data; break;
        case 0x35: g.miptbp1[1] = data; break;
        case 0x36: g.miptbp2[0] = data; break;
        case 0x37: g.miptbp2[1] = data; break;
        case 0x3B: g.texa = data; break;
        case 0x3D: g.fogcol = data & 0xFFFFFFull; break;
        case 0x3F: break;  // TEXFLUSH
        case 0x40: g.scissor[0] = data; break;
        case 0x41: g.scissor[1] = data; break;
        case 0x42: g.alpha[0] = data & 0xFF000000FFull; break;
        case 0x43: g.alpha[1] = data & 0xFF000000FFull; break;
        case 0x44: g.dimx = data; break;
        case 0x45: g.dthe = data & 1ull; break;
        case 0x46: g.colclamp = data & 1ull; break;
        case 0x47: g.test[0] = data; break;
        case 0x48: g.test[1] = data; break;
        case 0x49: g.pabe = data & 1ull; break;
        case 0x4A: g.fba[0] = data & 1ull; break;
        case 0x4B: g.fba[1] = data & 1ull; break;
        case 0x4C: g.frame[0] = data; break;
        case 0x4D: g.frame[1] = data; break;
        case 0x4E: g.zbuf[0] = data; break;
        case 0x4F: g.zbuf[1] = data; break;
        case 0x50: g.bitbltbuf = data; break;
        case 0x51: g.trxpos = data; break;
        case 0x52: g.trxreg = data; break;
        case 0x53: {  // TRXDIR
            u32 dir = (u32)(data & 3ull);
            g.trxdir = dir;
            if (dir == 0) {
                trx_start_gif2vram(*this);
            } else if (dir == 2) {
                trx_vram_copy(*this);
                g.trxdir = 3;
                g.trx_active = false;
            } else {
                g.trx_active = false;
                if (dir == 1) g.trxdir = 3;  // VRAM->GIF reads unsupported
            }
            break;
        }
        case 0x54: {  // HWREG: image data
            g.hwreg = data;
            if (g.trxdir == 0 && g.trx_active) {
                if (g_gs_prof.on) {
                    GsProfScope prof;
                    char k[32];
                    std::snprintf(k, sizeof(k), "upload psm=%02x", (u32)((g.bitbltbuf >> 56) & 0x3Fu));
                    prof.key = k;
                    prof.pixels = 64u / std::max(1u, trx_dest_surface(g).fmt->bits);
                    trx_feed_qword(*this, data);
                } else {
                    trx_feed_qword(*this, data);
                }
            }
            break;
        }
        case 0x60: {  // SIGNAL
            g.siglblid = (g.siglblid & 0xFFFFFFFF00000000ull) | ((u32)data);
            g.csr |= 0x01ull;
            if (!(g.imr & 0x100ull)) intc_raise(0);
            break;
        }
        case 0x61: {  // FINISH
            g.csr |= 0x02ull;
            if (!(g.imr & 0x200ull)) intc_raise(0);
            break;
        }
        case 0x62: {  // LABEL
            g.siglblid = (g.siglblid & 0xFFFFFFFFull) | (data << 32);
            break;
        }
        default:
            break;
    }
}

// ---------------------------------------------------------------------------------------------
// Presentation
// ---------------------------------------------------------------------------------------------

void System::gs_present() {
    Gs& g = gs;
    if (!g.vram) return;
    cap_flush();

    u32 w = 640, h = 448, dbx = 0, dby = 0;
    Surface src = frame_surface(g.frame[0]);  // fallback without valid display registers
    if (!((g.frame[0] >> 16) & 0x3Full)) src = surface_bp((u32)(g.frame[0] & 0x1FFull) << 5, 10, src.psm);
    // Prefer the read circuits enabled in PMODE (EN1, EN2), then any configured one.
    const bool en[2] = {(g.pmode & 1ull) != 0, (g.pmode & 2ull) != 0};
    for (int pass = 0, found = 0; pass < 2 && !found; pass++) {
        for (int i = 0; i < 2 && !found; i++) {
            const u64 disp = i ? g.display2 : g.display1, fb = i ? g.dispfb2 : g.dispfb1;
            // DISPLAY counts magnified units: a 640-pixel mode uses DW = 2560 with MAGH = 3.
            const u32 dw = ((u32)((disp >> 32) & 0xFFFull) + 1u) / ((u32)((disp >> 23) & 0xFull) + 1u);
            const u32 dh = ((u32)((disp >> 44) & 0x7FFull) + 1u) / ((u32)((disp >> 27) & 0x3ull) + 1u);
            if ((pass == 0 && !en[i]) || disp == 0 || dw < 16 || dh < 16) continue;
            w = std::min(dw, 1024u);
            h = std::min(dh, 1024u);
            src = surface_bp((u32)(fb & 0x1FFull) << 5, (u32)((fb >> 9) & 0x3Full), (u32)((fb >> 15) & 0x1Full));
            dbx = (u32)((fb >> 32) & 0x7FFull);
            dby = (u32)((fb >> 43) & 0x7FFull);
            found = 1;
        }
    }
    // Interlaced FRAME mode: both fields scan the same half-height buffer.
    const u32 half = (g.smode2 & 3ull) == 3ull ? 1u : 0u;

    g.out_w = (int)w;
    g.out_h = (int)h;
    if (g.out.size() != (size_t)w * h) g.out.resize((size_t)w * h);
    const Format& sf = *src.fmt;
    if (sf.store == 32 && sf.shift == 0 && (sf.bits == 32 || sf.bits == 24)) {
        const u32 log_w = sf.log_w, page_mask = sf.page_w - 1, log_h = sf.log_h, page_h_mask = sf.page_h - 1;
        const u32 page_stride = 8192u * src.pages;
        for (u32 y = 0; y < h; y++) {
            const u32 sy = (dby + (y >> half)) & 2047u;
            const u16* off = sf.offset.data() + ((size_t)(sy & page_h_mask) << log_w);
            const u32 row_base = src.base + (sy >> log_h) * page_stride;
            u32* out = g.out.data() + (size_t)y * w;
            for (u32 x = 0; x < w; x++) {
                const u32 sx = (dbx + x) & 2047u;
                const u32 a = (row_base + ((sx >> log_w) << 13) + ((u32)off[sx & page_mask] << 2)) & kVramMask;
                const u32 raw = rd32(g.vram + a);
                out[x] = ((raw & 0xFFu) << 16) | (raw & 0xFF00u) | ((raw >> 16) & 0xFFu);
            }
        }
    } else if (sf.store == 16 && sf.bits == 16 && sf.shift == 0) {
        const u32 log_w = sf.log_w, page_mask = sf.page_w - 1, log_h = sf.log_h, page_h_mask = sf.page_h - 1;
        const u32 page_stride = 8192u * src.pages;
        for (u32 y = 0; y < h; y++) {
            const u32 sy = (dby + (y >> half)) & 2047u;
            const u16* off = sf.offset.data() + ((size_t)(sy & page_h_mask) << log_w);
            const u32 row_base = src.base + (sy >> log_h) * page_stride;
            u32* out = g.out.data() + (size_t)y * w;
            for (u32 x = 0; x < w; x++) {
                const u32 sx = (dbx + x) & 2047u;
                const u32 a = (row_base + ((sx >> log_w) << 13) + ((u32)off[sx & page_mask] << 1)) & kVramMask;
                const u32 raw = rd16(g.vram + a);
                out[x] = ((raw & 0x1Fu) << 19) | ((raw & 0x3E0u) << 6) | ((raw & 0x7C00u) >> 7);
            }
        }
    } else {
        for (u32 y = 0; y < h; y++)
            for (u32 x = 0; x < w; x++) {
                const u32 raw = surf_get_raw(*this, src, (dbx + x) & 2047u, (dby + (y >> half)) & 2047u);
                const u32 c = raw_to_rgba8(raw, src.psm, src.bpp);
                g.out[(size_t)y * w + x] = ((c & 0xFFu) << 16) | (c & 0xFF00u) | ((c >> 16) & 0xFFu);
            }
    }
    g.frame_dirty = false;
}

// ---------------------------------------------------------------------------------------------
// Direct helpers (declared for tests / legacy callers)
// ---------------------------------------------------------------------------------------------

void System::gs_put_pixel(int x, int y, u32 rgba) {
    if (x < 0 || y < 0) return;
    Surface fb = frame_surface(gs.frame[0]);
    gs.frame_dirty = true;
    if (fb.bpp == 32 && !(gs.frame[0] >> 32)) {
        surf_set_raw(*this, fb, (u32)x, (u32)y, rgba);
        return;
    }
    u32 r = rgba & 0xFF, g = (rgba >> 8) & 0xFF, b = (rgba >> 16) & 0xFF, a = (rgba >> 24) & 0xFF;
    u32 color = r | (g << 8) | (b << 16) | (a << 24);
    surf_set_raw(*this, fb, (u32)x, (u32)y, rgba8_to_raw(color, fb));
}

void System::gs_put_pixel_blend(int x, int y, u32 rgba) {
    if (x < 0 || y < 0) return;
    Surface fb = frame_surface(gs.frame[0]);
    u32 old = surf_get_raw(*this, fb, (u32)x, (u32)y);
    u32 dst = raw_to_rgba8(old, fb.psm, fb.bpp);
    u32 blended = gs_blend_pixel(rgba, dst);
    surf_set_raw(*this, fb, (u32)x, (u32)y, rgba8_to_raw(blended, fb));
    gs.frame_dirty = true;
}

void System::gs_image_write(u32 x, u32 y, u32 w, u32 h, u32 psm, const u8* data, u32 words) {
    // Write a packed pixel stream (least-significant bit first) into VRAM at
    // (x, y) using the destination format from BITBLTBUF (or `psm` if given).
    if (!w || !h || !data) return;
    Gs& g = gs;
    Surface su = trx_dest_surface(g);
    if (psm) su = surface_bp((u32)((g.bitbltbuf >> 32) & 0x3FFFull), (u32)((g.bitbltbuf >> 48) & 0x3Full), psm);
    u32 total = w * h;
    u32 avail_bits = words * 32u;
    u32 bitpos = 0;
    for (u32 i = 0; i < total && bitpos + su.bpp <= avail_bits; i++, bitpos += su.bpp) {
        u32 raw = 0;
        for (u32 k = 0; k < su.bpp; k++) {
            u32 bit = bitpos + k;
            if (data[bit >> 3] & (1u << (bit & 7))) raw |= (1u << k);
        }
        surf_set_raw(*this, su, x + i % w, y + i / w, raw);
    }
    g.frame_dirty = true;
}

void System::gs_image_transfer(const u8* data, u32 bytes, u32 w, u32 h) {
    (void)data; (void)bytes; (void)w; (void)h;
}
