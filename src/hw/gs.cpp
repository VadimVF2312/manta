// Graphics Synthesizer (GS) model: register file, vertex assembly, software
// rasterizer (points, lines, sprites, triangles, strips, fans), textures,
// alpha/depth tests, blending, fog, and GIF/HWREG image transfers.
//
// VRAM uses the real page/block/column layout, so data may be written in one
// pixel format and read back in another.
#include "../system.h"
#include <algorithm>
#include <cmath>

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

// Host -> VRAM. Pixels form one continuous stream, so CT24 pixels may straddle quadwords.
void trx_feed_qword(System& s, u64 q) {
    Gs& g = s.gs;
    static int dbg_feed = 0;
    if (dbg_feed < 3) {
        dbg_feed++;
        std::fprintf(stderr, "[dbgtrx] feed q=%016llx active=%d dir=%u px=%u py=%u w=%u h=%u\n",
                     (unsigned long long)q, g.trx_active ? 1 : 0, (u32)g.trxdir, g.trx_px, g.trx_py, g.trx_w, g.trx_h);
    }
    const Surface d = trx_dest_surface(g);
    const u32 bits = d.fmt->bits;
    const u32 mask = bits == 32 ? 0xFFFFFFFFu : (1u << bits) - 1u;
    for (int half = 0; half < 2 && g.trx_active; half++) {
        g.trx_acc |= (u64)(u32)(q >> (half * 32)) << g.trx_bits;
        g.trx_bits += 32;
        while (g.trx_bits >= bits && g.trx_active) {
            surf_set_raw(s, d, (g.trx_dx + g.trx_px) & 2047u, (g.trx_dy + g.trx_py) & 2047u, (u32)g.trx_acc & mask);
            g.trx_acc >>= bits;
            g.trx_bits -= bits;
            if (++g.trx_px >= g.trx_w) {
                g.trx_px = 0;
                if (++g.trx_py >= g.trx_h) g.trx_active = false;
            }
        }
    }
    g.frame_dirty = true;
}

void trx_start_gif2vram(System& s) {
    Gs& g = s.gs;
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

// Texture state decoded once per primitive.
struct Sampler {
    Surface su;
    u32 psm = 0, cpsm = 0, csa = 0;
    bool indexed = false;
    int tw = 1, th = 1;
    struct Axis { u32 mode; int size, lo, hi; } au{}, av{};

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

    Blender() = default;
    Blender(u64 alpha, bool colclamp)
        : a((u32)(alpha & 3)), b((u32)((alpha >> 2) & 3)), c((u32)((alpha >> 4) & 3)), d((u32)((alpha >> 6) & 3)),
          fix((s32)((alpha >> 32) & 0xFF)), clamp(colclamp) {}

    u32 operator()(u32 src, u32 dst) const {
        const u32 color[4] = {src, dst, 0, 0};
        const s32 factor[4] = {(s32)(src >> 24), (s32)(dst >> 24), fix, 0};
        const u32 ca = color[a], cb = color[b], cd = color[d];
        const s32 f = factor[c];
        u32 out = src & 0xFF000000u;
        for (int sh = 0; sh < 24; sh += 8) {
            const s32 v = ((((s32)((ca >> sh) & 0xFF) - (s32)((cb >> sh) & 0xFF)) * f) >> 7) + (s32)((cd >> sh) & 0xFF);
            out |= (u32)(clamp ? std::clamp(v, 0, 255) : (v & 0xFF)) << sh;
        }
        return out;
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
    bool tcc = false, z_write = false, fba = false;
    float tw = 1, th = 1;
    Surface fb, zs;
    Sampler tex;
    Blender blend;

    explicit Pipeline(const System& s) {
        const Gs& gs = s.gs;
        attr = s.gs_prim_attr();
        const u32 ctx = (attr >> 9) & 1u;
        const u64 frame_reg = gs.frame[ctx], zbuf = gs.zbuf[ctx], tex0 = gs.tex0[ctx];
        fb = frame_surface(frame_reg);
        mask = (u32)(frame_reg >> 32);  // FBMSK: 1 bits keep the old value
        test = gs.test[ctx];
        fba = (gs.fba[ctx] & 1ull) != 0;
        if (test & (1ull << 16)) {
            zs = surface_bp((u32)(zbuf & 0x1FFull) << 5, (u32)((frame_reg >> 16) & 0x3Full),
                            0x30u | (u32)((zbuf >> 24) & 0xFull));
            zmax = zs.fmt->bits == 32 ? 0xFFFFFFFFu : (1u << zs.fmt->bits) - 1u;
            z_write = !(zbuf & (1ull << 32));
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

void shade_pixel(System& s, const Pipeline& p, const Fragment& f) {
    Gs& gs = s.gs;
    const u32 attr = p.attr;
    const u32 x = (u32)f.x, y = (u32)f.y;
    const Surface& fb = p.fb;

    s32 cr = (s32)clamp_u8(f.r), cg = (s32)clamp_u8(f.g), cb = (s32)clamp_u8(f.b), ca = (s32)clamp_u8(f.a);

    if (attr & 0x10u) {  // TME
        int uu, vv;
        // The small bias keeps exact texel boundaries from rounding down.
        if (attr & 0x100u) {  // FST: UV coordinates
            uu = (int)floorf(f.u / 16.0f + 1.0f / 256.0f);
            vv = (int)floorf(f.v / 16.0f + 1.0f / 256.0f);
        } else {
            const float invq = f.q != 0.0f ? 1.0f / f.q : 0.0f;
            uu = (int)floorf(std::clamp(f.s * invq * p.tw + 1.0f / 256.0f, -1e6f, 1e6f));
            vv = (int)floorf(std::clamp(f.t * invq * p.th + 1.0f / 256.0f, -1e6f, 1e6f));
        }
        const u32 tex = p.tex.fetch(s, uu, vv);
        static int dbg_tex = 0;
        if (dbg_tex < 12) {
            dbg_tex++;
            std::fprintf(stderr, "[dbgtex] attr=%03x f=(%d,%d) uu=%d vv=%d s=%f t=%f q=%f tex=%08x tex0=%016llx\n",
                         attr, f.x, f.y, uu, vv, f.s, f.t, f.q, tex, (unsigned long long)gs.tex0[0]);
        }
        const s32 tr = (s32)(tex & 0xFFu), tg = (s32)((tex >> 8) & 0xFFu), tb = (s32)((tex >> 16) & 0xFFu);
        const s32 ta = (s32)(tex >> 24);
        const u32 tfx = p.tfx;
        if (tfx == 1) {  // DECAL
            cr = tr; cg = tg; cb = tb;
            if (p.tcc) ca = ta;
        } else {         // MODULATE, HIGHLIGHT, HIGHLIGHT2
            const s32 add = tfx >= 2 ? ca : 0;
            cr = std::min(255, ((cr * tr) >> 7) + add);
            cg = std::min(255, ((cg * tg) >> 7) + add);
            cb = std::min(255, ((cb * tb) >> 7) + add);
            if (p.tcc) ca = tfx == 0 ? std::min(255, (ca * ta) >> 7) : tfx == 2 ? std::min(255, ca + ta) : ta;
        }
    }

    if (attr & 0x20u) {  // FGE
        const s32 F = (s32)clamp_u8(f.fog);
        const s32 fr = (s32)(gs.fogcol & 0xFFu), fg = (s32)((gs.fogcol >> 8) & 0xFFu), fbl = (s32)((gs.fogcol >> 16) & 0xFFu);
        cr = (F * cr + (256 - F) * fr) >> 8;
        cg = (F * cg + (256 - F) * fg) >> 8;
        cb = (F * cb + (256 - F) * fbl) >> 8;
    }
    u32 color = (u32)std::min(cr, 255) | ((u32)std::min(cg, 255) << 8) | ((u32)std::min(cb, 255) << 16) | ((u32)ca << 24);

    const u64 test = p.test;
    bool write_fb = true, write_z = true, rgb_only = false;

    if (!alpha_test(test, (u32)ca, write_fb, write_z, rgb_only)) return;

    const u32 dst_raw = surf_get_raw(s, fb, x, y);
    const u32 dst = raw_to_rgba8(dst_raw, fb.psm, fb.bpp);
    if ((test & (1ull << 14)) && fb.psm != 0x01 && fb.psm != 0x31) {  // destination alpha test
        if ((dst >> 31) != (u32)((test >> 15) & 1ull)) return;
    }

    if (test & (1ull << 16)) {  // depth test
        const Surface& zs = p.zs;
        const u32 z = std::min(f.z, p.zmax);
        const u32 ztst = (u32)((test >> 17) & 3ull);
        if (ztst == 0) return;
        if (ztst >= 2) {
            const u32 zcur = surf_get_raw(s, zs, x, y);
            if (ztst == 2 ? z < zcur : z <= zcur) return;
        }
        if (write_z && p.z_write) surf_set_raw(s, zs, x, y, z);
    }
    if (!write_fb) return;

    if ((attr & 0x40u) && (!gs.pabe || (color >> 31)))  // ABE
        color = (color & 0xFF000000u) | (p.blend(color, dst) & 0x00FFFFFFu);
    if (p.fba) color |= 0x80000000u;

    u32 mask = p.mask;
    if (rgb_only) mask |= 0xFF000000u;
    if (mask) color = (color & ~mask) | (dst & mask);
    surf_set_raw(s, fb, x, y, rgba8_to_raw(color, fb));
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
                    if (blend) c = lut[0][dst & 255u] | lut[1][(dst >> 8) & 255u] | lut[2][(dst >> 16) & 255u] | alpha;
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
            if (blend) c = (c & 0xFF000000u) | (p.blend(c, dst) & 0x00FFFFFFu);
            if (p.fba) c |= 0x80000000u;
            if (mask) c = (c & ~mask) | (dst & mask);
            surf_set_raw(s, p.fb, x, y, rgba8_to_raw(c, p.fb));
        }
    s.gs.frame_dirty = true;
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
    const Pipeline pipe(s);
    Fragment f;
    for (int y = miny; y <= maxy; y++) {
        s64 v0 = eval(e0, minx, y), v1 = eval(e1, minx, y), v2 = eval(e2, minx, y);
        for (int x = minx; x <= maxx; x++, v0 -= e0.dy * 16, v1 -= e1.dy * 16, v2 -= e2.dy * 16) {
            if (v0 + e0.bias < 0 || v1 + e1.bias < 0 || v2 + e2.bias < 0) continue;
            const double d0 = (double)v0 * inv, d1 = (double)v1 * inv, d2 = (double)v2 * inv;
            const float w0 = (float)d0, w1 = (float)d1, w2 = (float)d2;
            f.x = x;
            f.y = y;
            f.z = (u32)std::min(4294967295.0, d0 * a.z + d1 * b.z + d2 * c.z + 0.5);
            if (gouraud) {
                f.r = w0 * a.r + w1 * b.r + w2 * c.r;
                f.g = w0 * a.g + w1 * b.g + w2 * c.g;
                f.b = w0 * a.b + w1 * b.b + w2 * c.b;
                f.a = w0 * a.a + w1 * b.a + w2 * c.a;
            } else {
                f.r = (float)flat.r; f.g = (float)flat.g; f.b = (float)flat.b; f.a = (float)flat.a;
            }
            // Texture coordinates, fog and Z are interpolated regardless of IIP.
            f.u = w0 * a.u + w1 * b.u + w2 * c.u;
            f.v = w0 * a.v + w1 * b.v + w2 * c.v;
            f.s = w0 * a.s + w1 * b.s + w2 * c.s;
            f.t = w0 * a.t + w1 * b.t + w2 * c.t;
            f.q = w0 * a.q + w1 * b.q + w2 * c.q;
            f.fog = w0 * a.fog + w1 * b.fog + w2 * c.fog;
            shade_pixel(s, pipe, f);
        }
    }
}

}  // namespace

// ---------------------------------------------------------------------------------------------
// Primitive rasterization
// ---------------------------------------------------------------------------------------------

static int g_dbg_draws = 0;
static void dbg_draw(const char* kind, const System& s, const Gs::Vertex& a, const Gs::Vertex& b, const Gs::Vertex& c) {
    if (g_dbg_draws >= 24) return;
    g_dbg_draws++;
    const Gs& g = s.gs;
    std::fprintf(stderr, "[dbgdraw] %s prim=%03llx attr=%03x frame0=%016llx scissor0=%016llx test0=%016llx n=%d a=(%d,%d,z=%x,c=%08x) b=(%d,%d) c=(%d,%d) vtx=%d tex0=%016llx tex1=%016llx\n",
                 kind, (unsigned long long)g.prim, (unsigned)s.gs_prim_attr(),
                 (unsigned long long)g.frame[0], (unsigned long long)g.scissor[0],
                 (unsigned long long)g.test[0], g_dbg_draws,
                 a.x, a.y, a.z, a.color, b.x, b.y, c.x, c.y, g.vtx_count,
                 (unsigned long long)g.tex0[0], (unsigned long long)g.tex1[0]);
}

void System::gs_draw_triangle(const Gs::Vertex& a, const Gs::Vertex& b, const Gs::Vertex& c) {
    gs_prims++;
    dbg_draw("tri", *this, a, b, c);
    raster_triangle(*this, a, b, c);
}

void System::gs_draw_sprite(const Gs::Vertex& a, const Gs::Vertex& b) {
    gs_prims++;
    dbg_draw("spr", *this, a, b, a);
    if (a.x == b.x || a.y == b.y) return;
    const Scissor sc = scissor_of(*this);
    const int minx = std::max(sc.x0, ceil4(std::min(a.x, b.x)));
    const int maxx = std::min(sc.x1, ceil4(std::max(a.x, b.x)) - 1);
    const int miny = std::max(sc.y0, ceil4(std::min(a.y, b.y)));
    const int maxy = std::min(sc.y1, ceil4(std::max(a.y, b.y)) - 1);

    // Colour, Z, fog and Q are flat and come from the second vertex.
    const Pipeline pipe(*this);
    if (!(pipe.attr & 0x30u)) {
        const u32 color = (b.r & 255u) | ((b.g & 255u) << 8) | ((b.b & 255u) << 16) | ((b.a & 255u) << 24);
        fill_flat(*this, pipe, color, b.z, minx, miny, maxx, maxy);
        return;
    }
    Fragment f;
    f.z = b.z;
    f.r = (float)b.r; f.g = (float)b.g; f.b = (float)b.b; f.a = (float)b.a;
    f.q = b.q;
    f.fog = (float)b.fog;
    const double inv_dx = 1.0 / (b.x - a.x), inv_dy = 1.0 / (b.y - a.y);
    for (int y = miny; y <= maxy; y++) {
        const float ty = (float)((y * 16 - a.y) * inv_dy);
        f.y = y;
        f.v = (float)a.v + ((float)b.v - (float)a.v) * ty;
        f.t = a.t + (b.t - a.t) * ty;
        for (int x = minx; x <= maxx; x++) {
            const float tx = (float)((x * 16 - a.x) * inv_dx);
            f.x = x;
            f.u = (float)a.u + ((float)b.u - (float)a.u) * tx;
            f.s = a.s + (b.s - a.s) * tx;
            shade_pixel(*this, pipe, f);
        }
    }
}

void System::gs_draw_line(const Gs::Vertex& a, const Gs::Vertex& b) {
    gs_prims++;
    dbg_draw("line", *this, a, b, a);
    const bool gouraud = (gs_prim_attr() & 0x08u) != 0;
    const int span = std::max(std::abs(b.x - a.x), std::abs(b.y - a.y));
    const int steps = std::min((span + 15) >> 4, 4096);
    const Pipeline pipe(*this);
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
        shade_pixel(*this, pipe, f);
    }
}

void System::gs_draw_point(const Gs::Vertex& a) {
    gs_prims++;
    dbg_draw("pt", *this, a, a, a);
    const Pipeline pipe(*this);
    Fragment f;
    f.x = (a.x + 8) >> 4;
    f.y = (a.y + 8) >> 4;
    if (!gs_scissor_ok(f.x, f.y)) return;
    f.z = a.z;
    f.r = (float)a.r; f.g = (float)a.g; f.b = (float)a.b; f.a = (float)a.a;
    f.u = (float)a.u; f.v = (float)a.v;
    f.s = a.s; f.t = a.t; f.q = a.q;
    f.fog = (float)a.fog;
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
            s32 vx = (s32)(data & 0xFFFFu);
            s32 vy = (s32)((data >> 16) & 0xFFFFu);
            s32 ox = (s32)(g.xyoffset[ctx] & 0xFFFFu);
            s32 oy = (s32)((g.xyoffset[ctx] >> 32) & 0xFFFFu);
            v.x = vx - ox;
            v.y = vy - oy;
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
        case 0x06: g.tex0[0] = data; clut_load(*this, data); {
            static int dbg_t0 = 0;
            if (dbg_t0 < 6) { dbg_t0++; std::fprintf(stderr, "[dbgreg] TEX0_0=%016llx\n", (unsigned long long)data); }
        } break;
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
        case 0x4C: g.frame[0] = data; {
            static int dbg_f0 = 0;
            if (dbg_f0 < 12) { dbg_f0++; std::fprintf(stderr, "[dbgreg] FRAME0=%016llx\n", (unsigned long long)data); }
        } break;
        case 0x4D: g.frame[1] = data; break;
        case 0x4E: g.zbuf[0] = data; break;
        case 0x4F: g.zbuf[1] = data; break;
        case 0x50: g.bitbltbuf = data; break;
        case 0x51: g.trxpos = data; break;
        case 0x52: g.trxreg = data; break;
        case 0x53: {  // TRXDIR
            u32 dir = (u32)(data & 3ull);
            static u64 last_bb = ~0ull, last_reg = ~0ull; static u32 last_dir = ~0u; static int dbg_trx = 0;
            if ((g.bitbltbuf != last_bb || g.trxreg != last_reg || dir != last_dir) && dbg_trx < 60) {
                dbg_trx++; last_bb = g.bitbltbuf; last_reg = g.trxreg; last_dir = dir;
                std::fprintf(stderr, "[dbgtrx] TRXDIR=%u bitbltbuf=%016llx trxpos=%016llx trxreg=%016llx\n",
                             dir, (unsigned long long)g.bitbltbuf, (unsigned long long)g.trxpos,
                             (unsigned long long)g.trxreg);
            }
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
            if (g.trxdir == 0 && g.trx_active) trx_feed_qword(*this, data);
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
    g.out.resize((size_t)w * h);
    for (u32 y = 0; y < h; y++)
        for (u32 x = 0; x < w; x++) {
            const u32 raw = surf_get_raw(*this, src, (dbx + x) & 2047u, (dby + (y >> half)) & 2047u);
            const u32 c = raw_to_rgba8(raw, src.psm, src.bpp);
            g.out[(size_t)y * w + x] = ((c & 0xFFu) << 16) | (c & 0xFF00u) | ((c >> 16) & 0xFFu);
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
