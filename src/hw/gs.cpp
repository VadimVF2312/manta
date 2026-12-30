// Graphics Synthesizer (GS) model: register file, vertex assembly, software
// rasterizer (points, lines, sprites, triangles, strips, fans), textures,
// alpha/depth tests, blending, fog, and GIF/HWREG image transfers.
//
// VRAM layout note: the real GS stores pixels in a swizzled page/block layout.
// We keep VRAM in a simple linear layout and use the same addressing rules for
// framebuffer writes, texture sampling, image transfers and display readback.
// That is self-consistent for everything that goes through the GS, which is
// the only way the EE can touch VRAM.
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
// Surface description and raw access
// ---------------------------------------------------------------------------------------------

int psm_bpp(u32 psm) {
    switch (psm) {
        case 0x00: case 0x01: case 0x30: case 0x31: return 32;
        case 0x02: case 0x0A: case 0x32: case 0x3A: return 16;
        case 0x13: case 0x1B: return 8;
        case 0x14: case 0x24: case 0x2C: return 4;
        default: return 32;
    }
}

struct Surface {
    u32 base = 0;    // byte offset in VRAM
    u32 stride = 0;  // bytes per row
    u32 bpp = 32;    // bits per pixel
    u32 psm = 0;
};

Surface frame_surface(u64 frame_reg) {
    Surface su;
    su.base = (u32)((frame_reg & 0x1FFull) << 13) & kVramMask;
    u32 fbw = (u32)((frame_reg >> 16) & 0x3Full);
    if (!fbw) fbw = 1;
    su.psm = (u32)((frame_reg >> 24) & 0x3Full);
    su.bpp = (u32)psm_bpp(su.psm);
    su.stride = fbw * 64u * su.bpp / 8u;
    return su;
}

Surface surface_bp(u32 bp, u32 bw, u32 psm) {
    Surface su;
    su.base = (bp << 8) & kVramMask;
    if (!bw) bw = 1;
    su.psm = psm;
    su.bpp = (u32)psm_bpp(psm);
    su.stride = bw * 64u * su.bpp / 8u;
    return su;
}

inline u32 surf_addr(const Surface& su, u32 x, u32 y) {
    u64 off = (u64)su.base + (u64)y * su.stride + ((u64)x * su.bpp >> 3);
    return (u32)off & kVramMask;
}

u32 surf_get_raw(const System& s, const Surface& su, u32 x, u32 y) {
    u32 a = surf_addr(su, x, y);
    switch (su.bpp) {
        case 32: return vram_rd32(s, a);
        case 16: return vram_rd16(s, a);
        case 8: return s.gs.vram[a & kVramMask];
        default: {
            u8 b = s.gs.vram[a & kVramMask];
            return (x & 1u) ? (u32)(b >> 4) : (u32)(b & 0xFu);
        }
    }
}

void surf_set_raw(System& s, const Surface& su, u32 x, u32 y, u32 raw) {
    u32 a = surf_addr(su, x, y);
    switch (su.bpp) {
        case 32: vram_wr32(s, a, raw); break;
        case 16: vram_wr16(s, a, (u16)raw); break;
        case 8: s.gs.vram[a & kVramMask] = (u8)raw; break;
        default: {
            u8& b = s.gs.vram[a & kVramMask];
            if (x & 1u) b = (u8)((b & 0x0Fu) | ((raw & 0x0Fu) << 4));
            else b = (u8)((b & 0xF0u) | (raw & 0x0Fu));
            break;
        }
    }
}

// Convert a raw stored pixel to PS2-layout RGBA8 (R bits 0-7, G 8-15, B 16-23, A 24-31).
// PS2 alpha is 7-bit style: 0x80 = fully opaque.
u32 raw_to_rgba8(u32 raw, u32 psm, u32 bpp) {
    switch (bpp) {
        case 32:
            if (psm == 0x01 || psm == 0x31) return (raw & 0x00FFFFFFu) | 0x80000000u;
            return raw;
        case 16: {
            u32 r = raw & 0x1Fu, g = (raw >> 5) & 0x1Fu, b = (raw >> 10) & 0x1Fu;
            u32 a = (raw >> 15) & 1u;
            r = (r << 3) | (r >> 2);
            g = (g << 3) | (g >> 2);
            b = (b << 3) | (b >> 2);
            return r | (g << 8) | (b << 16) | (a ? 0x80000000u : 0u);
        }
        default:
            return raw;
    }
}

u32 rgba8_to_raw(u32 c, const Surface& su) {
    u32 r = c & 0xFFu, g = (c >> 8) & 0xFFu, b = (c >> 16) & 0xFFu, a = (c >> 24) & 0xFFu;
    switch (su.bpp) {
        case 32:
            if (su.psm == 0x01 || su.psm == 0x31) return c & 0x00FFFFFFu;
            return c;
        case 16: {
            u32 r5 = r >> 3, g5 = g >> 3, b5 = b >> 3, a1 = (a >> 7) & 1u;
            return r5 | (g5 << 5) | (b5 << 10) | (a1 << 15);
        }
        default:
            return c & ((1u << su.bpp) - 1u);
    }
}

// ---------------------------------------------------------------------------------------------
// Image transfers
// ---------------------------------------------------------------------------------------------

Surface trx_dest_surface(const Gs& g) {
    u32 dbp = (u32)((g.bitbltbuf >> 32) & 0x3FFFull);
    u32 dbw = (u32)((g.bitbltbuf >> 48) & 0x3Full);
    u32 dpsm = (u32)((g.bitbltbuf >> 56) & 0x3Full);
    return surface_bp(dbp, dbw, dpsm);
}

Surface trx_src_surface(const Gs& g) {
    u32 sbp = (u32)(g.bitbltbuf & 0x3FFFull);
    u32 sbw = (u32)((g.bitbltbuf >> 16) & 0x3Full);
    u32 spsm = (u32)((g.bitbltbuf >> 24) & 0x3Full);
    return surface_bp(sbp, sbw, spsm);
}

void trx_decode_chunk(System& s) {
    Gs& g = s.gs;
    Surface d = trx_dest_surface(g);
    u32 bpp = d.bpp;
    u32 bitpos = 0;
    while (bitpos + bpp <= 128 && g.trx_done < g.trx_total) {
        u32 raw = 0;
        for (u32 k = 0; k < bpp; k++) {
            u32 bit = bitpos + k;
            if (g.trx_qbuf[bit >> 3] & (1u << (bit & 7))) raw |= (1u << k);
        }
        surf_set_raw(s, d, g.trx_dx + g.trx_px, g.trx_dy + g.trx_py, raw);
        bitpos += bpp;
        g.trx_done++;
        if (++g.trx_px >= g.trx_w) {
            g.trx_px = 0;
            if (++g.trx_py >= g.trx_h) { g.trx_done = g.trx_total; break; }
        }
    }
    if (g.trx_done >= g.trx_total) g.trx_active = false;
    s.gs.frame_dirty = true;
}

void trx_feed_qword(System& s, u64 q) {
    Gs& g = s.gs;
    if (!g.trx_active) return;
    for (int i = 0; i < 8; i++) {
        if (g.trx_qhave < 16) g.trx_qbuf[g.trx_qhave++] = (u8)(q >> (i * 8));
    }
    if (g.trx_qhave == 16) {
        g.trx_qhave = 0;
        trx_decode_chunk(s);
    }
}

void trx_start_gif2vram(System& s) {
    Gs& g = s.gs;
    g.trx_dx = (u32)(g.trxpos & 0x7FFu);
    g.trx_dy = (u32)((g.trxpos >> 48) & 0x7FFu);
    g.trx_w = (u32)(g.trxreg & 0xFFFu);
    g.trx_h = (u32)((g.trxreg >> 32) & 0xFFFu);
    g.trx_px = 0;
    g.trx_py = 0;
    g.trx_done = 0;
    g.trx_total = g.trx_w * g.trx_h;
    g.trx_psm = (u32)((g.bitbltbuf >> 56) & 0x3Full);
    g.trx_qhave = 0;
    g.trx_active = (g.trx_w > 0 && g.trx_h > 0);
}

void trx_vram_copy(System& s) {
    Gs& g = s.gs;
    Surface src = trx_src_surface(g);
    Surface dst = trx_dest_surface(g);
    u32 rw = (u32)(g.trxreg & 0xFFFu);
    u32 rh = (u32)((g.trxreg >> 32) & 0xFFFu);
    u32 sx = (u32)(g.trxpos & 0x7FFu);
    u32 sy = (u32)((g.trxpos >> 16) & 0x7FFu);
    u32 dx = (u32)((g.trxpos >> 32) & 0x7FFu);
    u32 dy = (u32)((g.trxpos >> 48) & 0x7FFu);
    if (!rw || !rh) return;
    // Read the whole source rectangle first so overlapping copies work like
    // the hardware (which buffers through the transfer engine).
    std::vector<u32> tmp((size_t)rw * rh);
    for (u32 y = 0; y < rh; y++)
        for (u32 x = 0; x < rw; x++)
            tmp[(size_t)y * rw + x] = surf_get_raw(s, src, sx + x, sy + y);
    bool same_layout = (src.bpp == dst.bpp);
    for (u32 y = 0; y < rh; y++) {
        for (u32 x = 0; x < rw; x++) {
            u32 v = tmp[(size_t)y * rw + x];
            if (!same_layout) {
                u32 c = raw_to_rgba8(v, src.psm, src.bpp);
                v = rgba8_to_raw(c, dst);
            }
            surf_set_raw(s, dst, dx + x, dy + y, v);
        }
    }
    s.gs.frame_dirty = true;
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
    // Open scissor: X1=0, X2=2047, Y1=0, Y2=2047 (bits 0-15, 16-31, 32-47, 48-63).
    gs.scissor[0] = gs.scissor[1] = (2047ull << 48) | (2047ull << 16);
    gs.colclamp = 1;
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

u32 System::gs_texel(u64 tex0, int u, int v) {
    const Gs& g = gs;
    u32 tbp = (u32)(tex0 & 0x3FFFull);
    u32 tbw = (u32)((tex0 >> 14) & 0x3Full);
    if (!tbw) tbw = 1;
    u32 psm = (u32)((tex0 >> 20) & 0x3Full);
    u32 tws = (u32)((tex0 >> 26) & 0xFull);
    u32 ths = (u32)((tex0 >> 30) & 0xFull);
    if (tws > 10) tws = 10;
    if (ths > 10) ths = 10;
    u32 tw = 1u << tws, th = 1u << ths;
    bool tcc = ((tex0 >> 34) & 1ull) != 0;
    u32 cbp = (u32)((tex0 >> 37) & 0x3FFFull);
    u32 cpsm = (u32)((tex0 >> 51) & 0xFull);
    u32 csa = (u32)((tex0 >> 56) & 0x1Full);

    int ctx = (int)((gs_prim_attr() >> 9) & 1u);
    u64 clampreg = g.clamp[ctx];
    u32 wms = (u32)(clampreg & 3ull);
    u32 wmt = (u32)((clampreg >> 2) & 3ull);

    auto wrapc = [](int c, u32 size, u32 mode) -> int {
        if (mode == 1 || mode == 3) {
            if (c < 0) c = 0;
            if (c >= (int)size) c = (int)size - 1;
        } else {
            c &= (int)(size - 1);
        }
        return c;
    };
    u = wrapc(u, tw, wms);
    v = wrapc(v, th, wmt);

    Surface su = surface_bp(tbp, tbw, psm);
    u32 result = 0;
    if (su.bpp >= 16) {
        u32 raw = surf_get_raw(*this, su, (u32)u, (u32)v);
        result = raw_to_rgba8(raw, psm, su.bpp);
    } else {
        u32 raw = surf_get_raw(*this, su, (u32)u, (u32)v);
        u32 entry = csa * 16u + raw;
        u32 cbpp = (cpsm == 2 || cpsm == 0xA) ? 16u : 32u;
        u32 cbase = (cbp << 8) & kVramMask;
        u32 caddr;
        if (su.bpp == 4) {
            // 16-entry CLUTs are uploaded as an 8x2 rectangle into a 32-bit
            // surface with DBW=1 (64-pixel rows = 256-byte stride in our linear
            // VRAM model). Map entries accordingly.
            u32 row = entry >> 3;
            u32 col = entry & 7u;
            caddr = (cbase + row * 256u + col * (cbpp / 8u)) & kVramMask;
        } else {
            caddr = (cbase + entry * (cbpp / 8u)) & kVramMask;
        }
        if (cbpp == 32) {
            u32 c = vram_rd32(*this, caddr);
            result = (cpsm == 1) ? ((c & 0x00FFFFFFu) | 0x80000000u) : c;
        } else {
            result = raw_to_rgba8(vram_rd16(*this, caddr), 0x02, 16);
        }
    }
    if (!tcc) result = (result & 0x00FFFFFFu) | 0x80000000u;
    return result;
}

// ---------------------------------------------------------------------------------------------
// Blending
// ---------------------------------------------------------------------------------------------

u32 System::gs_blend_pixel(u32 src, u32 dst) {
    const Gs& g = gs;
    int ctx = (int)((gs_prim_attr() >> 9) & 1u);
    u64 alpha = g.alpha[ctx];
    u32 asel = (u32)(alpha & 3ull);
    u32 bsel = (u32)((alpha >> 2) & 3ull);
    u32 csel = (u32)((alpha >> 4) & 3ull);
    u32 dsel = (u32)((alpha >> 6) & 3ull);
    s32 fix = (s32)((alpha >> 8) & 0xFFull);
    s32 sa = (s32)((src >> 24) & 0xFFu);
    s32 da = (s32)((dst >> 24) & 0xFFu);
    bool clamp = (g.colclamp & 1ull) != 0;

    u32 out = 0;
    for (int c = 0; c < 3; c++) {
        s32 s = (s32)((src >> (c * 8)) & 0xFFu);
        s32 d = (s32)((dst >> (c * 8)) & 0xFFu);
        s32 A = (asel == 0) ? s : (asel == 1) ? d : 0;
        s32 B = (bsel == 0) ? s : (bsel == 1) ? d : 0;
        s32 C = (csel == 0) ? sa : (csel == 1) ? da : (csel == 2) ? fix : 0;
        s32 D = (dsel == 0) ? s : (dsel == 1) ? d : 0;
        s32 r = (((A - B) * C) >> 7) + D;
        if (clamp) {
            if (r < 0) r = 0;
            if (r > 255) r = 255;
        } else {
            r &= 0xFF;
        }
        out |= ((u32)r & 0xFFu) << (c * 8);
    }
    out |= src & 0xFF000000u;
    return out;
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

// Shade and write one fragment. Coordinates are integer pixel coordinates.
// Color components are 0..255 floats (alpha 0..128 typically), tu/tv are 10.4
// fixed UV coordinates, ss/tt/qq are STQ floats, fog is 0..255.
void shade_pixel(System& s, int x, int y, u32 z, bool z32, float r, float g, float b, float a,
                 float tu, float tv, bool use_st, float ss, float tt, float qq, float fog) {
    Gs& gs = s.gs;
    u32 attr = s.gs_prim_attr();
    int ctx = (int)((attr >> 9) & 1u);
    u64 frame_reg = gs.frame[ctx];
    Surface fb = frame_surface(frame_reg);
    if (!fb.stride) return;

    u32 cr = clamp_u8(r), cg = clamp_u8(g), cb = clamp_u8(b), ca = clamp_u8(a);
    u32 color = cr | (cg << 8) | (cb << 16) | (ca << 24);

    u32 dbg_in = color;
    u32 dbg_tex = 0;
    int dbg_uu = -1, dbg_vv = -1;
    // Texture mapping
    if (attr & 0x10u) {
        u64 tex0 = gs.tex0[ctx];
        u32 tfx = (u32)((tex0 >> 35) & 3ull);
        int uu, vv;
        if (use_st) {
            u32 tws = (u32)((tex0 >> 26) & 0xFull), ths = (u32)((tex0 >> 30) & 0xFull);
            if (tws > 10) tws = 10;
            if (ths > 10) ths = 10;
            float tw = (float)(1u << tws), th = (float)(1u << ths);
            float invq = (qq != 0.0f) ? (1.0f / qq) : 0.0f;
            float fu = ss * invq * tw, fv = tt * invq * th;
            uu = (int)floorf(fu);
            vv = (int)floorf(fv);
        } else {
            uu = (int)floorf(tu / 16.0f);
            vv = (int)floorf(tv / 16.0f);
        }
        u32 tex = s.gs_texel(tex0, uu, vv);
        dbg_tex = tex;
        dbg_uu = uu;
        dbg_vv = vv;
        u32 tr = tex & 0xFFu, tg = (tex >> 8) & 0xFFu, tb = (tex >> 16) & 0xFFu, ta = (tex >> 24) & 0xFFu;
        u32 vr = color & 0xFFu, vg = (color >> 8) & 0xFFu, vb = (color >> 16) & 0xFFu, va = (color >> 24) & 0xFFu;
        u32 nr, ng, nb, na;
        switch (tfx) {
            case 0:  // modulate
                nr = std::min<u32>(255, (vr * tr) >> 7);
                ng = std::min<u32>(255, (vg * tg) >> 7);
                nb = std::min<u32>(255, (vb * tb) >> 7);
                na = std::min<u32>(255, (va * ta) >> 7);
                break;
            case 1:  // decal
                nr = tr; ng = tg; nb = tb; na = va;
                break;
            case 2:  // highlight
                nr = std::min<u32>(255, vr + tr);
                ng = std::min<u32>(255, vg + tg);
                nb = std::min<u32>(255, vb + tb);
                na = std::min<u32>(255, va + ta);
                break;
            default:  // highlight2
                nr = std::min<u32>(255, vr + 2u * tr);
                ng = std::min<u32>(255, vg + 2u * tg);
                nb = std::min<u32>(255, vb + 2u * tb);
                na = std::min<u32>(255, va + 2u * ta);
                break;
        }
        color = nr | (ng << 8) | (nb << 16) | (na << 24);
    }

    // Fog
    if (attr & 0x20u) {
        u32 F = clamp_u8(fog);
        u64 fc = gs.fogcol[ctx];
        u32 fr = (u32)(fc & 0xFFu), fg = (u32)((fc >> 8) & 0xFFu), fbcol = (u32)((fc >> 16) & 0xFFu);
        u32 rr = (color & 0xFFu), gg = (color >> 8) & 0xFFu, bb = (color >> 16) & 0xFFu;
        rr = std::min<u32>(255, ((F * rr) >> 8) + (((255 - F) * fr) >> 8));
        gg = std::min<u32>(255, ((F * gg) >> 8) + (((255 - F) * fg) >> 8));
        bb = std::min<u32>(255, ((F * bb) >> 8) + (((255 - F) * fbcol) >> 8));
        color = (color & 0xFF000000u) | rr | (gg << 8) | (bb << 16);
    }

    u64 test = gs.test[ctx];
    bool allow_fb = true, allow_z = true, rgb_only = false;
    u32 zval = z32 ? z : ((z & 0xFFFFFFu) << 8);

    // Alpha test
    if (test & 1ull) {
        u32 atst = (u32)((test >> 1) & 7ull);
        u32 aref = (u32)((test >> 4) & 0xFFull);
        u32 afail = (u32)((test >> 12) & 3ull);
        u32 pa = (color >> 24) & 0xFFu;
        bool pass = true;
        switch (atst) {
            case 0: pass = false; break;
            case 1: pass = true; break;
            case 2: pass = pa < aref; break;
            case 3: pass = pa <= aref; break;
            case 4: pass = pa == aref; break;
            case 5: pass = pa >= aref; break;
            case 6: pass = pa > aref; break;
            case 7: pass = pa != aref; break;
        }
        if (!pass) {
            if (afail == 0) return;
            if (afail == 1) { allow_z = false; }             // framebuffer only
            else if (afail == 2) { allow_fb = false; }       // zbuffer only
            else { allow_z = false; rgb_only = true; }       // RGB only
        }
    }

    // Destination alpha test
    if (test & (1ull << 14)) {
        u32 datm = (u32)((test >> 15) & 1ull);
        u32 draw = surf_get_raw(s, fb, (u32)x, (u32)y);
        if (fb.bpp == 32) {
            if (fb.psm != 0x01) {  // CT24 has no alpha: always passes
                u32 da = ((draw >> 24) & 0x80u) ? 1u : 0u;
                if (da != datm) return;
            }
        } else if (fb.bpp == 16) {
            u32 da = (draw >> 15) & 1u;
            if (da != datm) return;
        }
    }

    // Depth test
    u64 zbuf = gs.zbuf[ctx];
    u32 zbp = (u32)(zbuf & 0x1FFull);
    u32 zpsm = (u32)((zbuf >> 24) & 0x3Full);
    bool z16 = (zpsm == 0x02 || zpsm == 0x0A);
    u32 zfmt = zpsm & 0x3F;
    bool ztest = (test & (1ull << 16)) != 0;
    u32 fbw = (u32)((frame_reg >> 16) & 0x3Full);
    if (!fbw) fbw = 1;
    u32 zstride = fbw * 64u * (z16 ? 2u : 4u);
    u32 zaddr = ((zbp << 13) + (u32)y * zstride + (u32)x * (z16 ? 2u : 4u)) & kVramMask;
    if (ztest) {
        u32 ztst = (u32)((test >> 17) & 3ull);
        u32 zraw = z16 ? (u32)vram_rd16(s, zaddr) : vram_rd32(s, zaddr);
        u32 zcur;
        if (z16) zcur = zraw << 16;
        else if (zfmt == 1 || zfmt == 0x31) zcur = (zraw & 0xFFFFFFu) << 8;
        else zcur = zraw;
        bool pass = true;
        switch (ztst) {
            case 0: pass = false; break;
            case 1: pass = true; break;
            case 2: pass = zval >= zcur; break;
            case 3: pass = zval > zcur; break;
        }
        if (!pass) return;
    }
    if (ztest && allow_z && !(zbuf & (1ull << 32))) {
        if (z16) vram_wr16(s, zaddr, (u16)(zval >> 16));
        else if (zfmt == 1 || zfmt == 0x31) vram_wr32(s, zaddr, (zval >> 8) & 0xFFFFFFu);
        else vram_wr32(s, zaddr, zval);
    }

    if (!allow_fb) return;

    // Alpha blending (RGB only)
    if (attr & 0x40u) {
        u32 draw = surf_get_raw(s, fb, (u32)x, (u32)y);
        u32 dst = raw_to_rgba8(draw, fb.psm, fb.bpp);
        u32 blended = s.gs_blend_pixel(color, dst);
        color = (color & 0xFF000000u) | (blended & 0x00FFFFFFu);
    }
    if (rgb_only) {
        u32 draw = surf_get_raw(s, fb, (u32)x, (u32)y);
        u32 dst = raw_to_rgba8(draw, fb.psm, fb.bpp);
        color = (color & 0x00FFFFFFu) | (dst & 0xFF000000u);
    }

    if (x == 150 && y == 198 && gs.frame_count >= 200 && gs.frame_count <= 232) {
        u32 dbgraw = surf_get_raw(s, fb, (u32)x, (u32)y);
        s.logf("[px] f=%llu attr=%03x in=%08x color=%08x old=%08x prim=%03llx tex0=%016llx test=%016llx alpha=%03llx uv=(%d,%d) tex=%08x frame=%016llx\n",
             (unsigned long long)gs.frame_count, attr, dbg_in, color, dbgraw,
             (unsigned long long)gs.prim, (unsigned long long)gs.tex0[ctx],
             (unsigned long long)gs.test[ctx], (unsigned long long)gs.alpha[ctx],
             dbg_uu, dbg_vv, dbg_tex, (unsigned long long)frame_reg);
    }
    // Frame mask
    u32 fbmask = (u32)(frame_reg >> 32);
    if (fbmask) {
        if (fb.bpp == 32) {
            u32 cand = rgba8_to_raw(color, fb);
            u32 old = surf_get_raw(s, fb, (u32)x, (u32)y);
            u32 v = (cand & ~fbmask) | (old & fbmask);
            surf_set_raw(s, fb, (u32)x, (u32)y, v);
        } else {
            u32 oldraw = surf_get_raw(s, fb, (u32)x, (u32)y);
            u32 old = raw_to_rgba8(oldraw, fb.psm, fb.bpp);
            u32 comb = (color & ~fbmask) | (old & fbmask);
            surf_set_raw(s, fb, (u32)x, (u32)y, rgba8_to_raw(comb, fb));
        }
    } else {
        surf_set_raw(s, fb, (u32)x, (u32)y, rgba8_to_raw(color, fb));
    }
    gs.frame_dirty = true;
}

// Triangle setup shared by all triangle-like primitives.
void raster_triangle(System& s, const Gs::Vertex& a, const Gs::Vertex& b, const Gs::Vertex& c) {
    Gs& gs = s.gs;
    u32 attr = s.gs_prim_attr();
    bool gouraud = (attr & 0x08u) != 0;
    bool use_st = (attr & 0x100u) == 0;
    int ctx = (int)((attr >> 9) & 1u);
    u64 sc = gs.scissor[ctx];
    int scx0 = (int)(sc & 0x7FFu), scx1 = (int)((sc >> 16) & 0x7FFu);
    int scy0 = (int)((sc >> 32) & 0x7FFu), scy1 = (int)((sc >> 48) & 0x7FFu);

    float ax = (float)a.x / 16.0f, ay = (float)a.y / 16.0f;
    float bx = (float)b.x / 16.0f, by = (float)b.y / 16.0f;
    float cx = (float)c.x / 16.0f, cy = (float)c.y / 16.0f;
    float area = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
    if (fabsf(area) < 1e-7f) return;
    float inv_area = 1.0f / area;

    float fminx = std::min(ax, std::min(bx, cx));
    float fmaxx = std::max(ax, std::max(bx, cx));
    float fminy = std::min(ay, std::min(by, cy));
    float fmaxy = std::max(ay, std::max(by, cy));
    int minx = std::max(scx0, (int)floorf(fminx));
    int maxx = std::min(scx1, (int)ceilf(fmaxx));
    int miny = std::max(scy0, (int)floorf(fminy));
    int maxy = std::min(scy1, (int)ceilf(fmaxy));
    if (minx > maxx || miny > maxy) return;

    const Gs::Vertex& flat = c;
    for (int y = miny; y <= maxy; y++) {
        float py = (float)y + 0.5f;
        for (int x = minx; x <= maxx; x++) {
            float px = (float)x + 0.5f;
            float w0 = ((bx - px) * (cy - py) - (by - py) * (cx - px)) * inv_area;
            float w1 = ((cx - px) * (ay - py) - (cy - py) * (ax - px)) * inv_area;
            float w2 = 1.0f - w0 - w1;
            if (w0 < -1e-4f || w1 < -1e-4f || w2 < -1e-4f) continue;
            w0 = w0 < 0 ? 0 : w0;
            w1 = w1 < 0 ? 0 : w1;
            w2 = w2 < 0 ? 0 : w2;

            float r, g, bl, al;
            if (gouraud) {
                r = w0 * a.r + w1 * b.r + w2 * c.r;
                g = w0 * a.g + w1 * b.g + w2 * c.g;
                bl = w0 * a.b + w1 * b.b + w2 * c.b;
                al = w0 * a.a + w1 * b.a + w2 * c.a;
            } else {
                r = (float)flat.r; g = (float)flat.g; bl = (float)flat.b; al = (float)flat.a;
            }
            // Texture coordinates, fog and Z are always interpolated; IIP only
            // controls whether the vertex color is interpolated or flat.
            float tu = w0 * a.u + w1 * b.u + w2 * c.u;
            float tv = w0 * a.v + w1 * b.v + w2 * c.v;
            float ss = w0 * a.s + w1 * b.s + w2 * c.s;
            float tt = w0 * a.t + w1 * b.t + w2 * c.t;
            float qq = w0 * a.q + w1 * b.q + w2 * c.q;
            float fog = w0 * (float)a.fog + w1 * (float)b.fog + w2 * (float)c.fog;
            u32 z = (u32)(w0 * (float)a.z + w1 * (float)b.z + w2 * (float)c.z);
            shade_pixel(s, x, y, z, flat.z32, r, g, bl, al, tu, tv, use_st, ss, tt, qq, fog);
        }
    }
}

}  // namespace

// ---------------------------------------------------------------------------------------------
// Primitive rasterization
// ---------------------------------------------------------------------------------------------

void System::gs_draw_triangle(const Gs::Vertex& a, const Gs::Vertex& b, const Gs::Vertex& c) {
    gs_prims++;
    if (gs_prims <= 120 || (gs.frame_count >= 203 && gs.frame_count <= 232))
        logf("[dbg] tri n=%llu f=%llu attr=%03x a=(%d,%d,z=%u,c=%08x) b=(%d,%d,c=%08x) c=(%d,%d,c=%08x) frame=%016llx sc=%016llx\n",
             (unsigned long long)gs_prims, (unsigned long long)gs.frame_count, gs_prim_attr(),
             a.x, a.y, a.z, a.color, b.x, b.y, b.color, c.x, c.y, c.color,
             (unsigned long long)gs.frame[0], (unsigned long long)gs.scissor[0]);
    raster_triangle(*this, a, b, c);
}

void System::gs_draw_sprite(const Gs::Vertex& a, const Gs::Vertex& b) {
    gs_prims++;
    if (gs_prims <= 120 || (gs.frame_count >= 203 && gs.frame_count <= 232))
        logf("[dbg] spr n=%llu f=%llu attr=%03x prim=%03llx prm=%03llx pmc=%llu a=(%d,%d,z=%u,c=%08x,u=%u,v=%u) b=(%d,%d,c=%08x,u=%u,v=%u) frame=%016llx sc=%016llx tex0=%016llx test=%016llx\n",
             (unsigned long long)gs_prims, (unsigned long long)gs.frame_count, gs_prim_attr(),
             (unsigned long long)gs.prim, (unsigned long long)gs.prmode, (unsigned long long)gs.prmodecont,
             a.x, a.y, a.z, a.color, a.u, a.v, b.x, b.y, b.color, b.u, b.v,
             (unsigned long long)gs.frame[0], (unsigned long long)gs.scissor[0],
             (unsigned long long)gs.tex0[0], (unsigned long long)gs.test[0]);
    Gs& g = gs;
    u32 attr = gs_prim_attr();
    bool gouraud = (attr & 0x08u) != 0;
    bool textured = (attr & 0x10u) != 0;
    bool use_st = (attr & 0x100u) == 0;
    int ctx = (int)((attr >> 9) & 1u);
    u64 sc = g.scissor[ctx];
    int scx0 = (int)(sc & 0x7FFu), scx1 = (int)((sc >> 16) & 0x7FFu);
    int scy0 = (int)((sc >> 32) & 0x7FFu), scy1 = (int)((sc >> 48) & 0x7FFu);

    float ax = (float)a.x / 16.0f, ay = (float)a.y / 16.0f;
    float bx = (float)b.x / 16.0f, by = (float)b.y / 16.0f;
    float x0 = std::min(ax, bx), x1 = std::max(ax, bx);
    float y0 = std::min(ay, by), y1 = std::max(ay, by);
    if (!(x1 > x0) || !(y1 > y0)) return;

    int minx = std::max(scx0, (int)floorf(x0));
    int maxx = std::min(scx1, (int)ceilf(x1) - 1);
    int miny = std::max(scy0, (int)floorf(y0));
    int maxy = std::min(scy1, (int)ceilf(y1) - 1);
    if (minx > maxx || miny > maxy) return;

    float dx = bx - ax;
    float inv_dx = (fabsf(dx) > 1e-9f) ? (1.0f / dx) : 0.0f;
    float dy = by - ay;
    float inv_dy = (fabsf(dy) > 1e-9f) ? (1.0f / dy) : 0.0f;
    const Gs::Vertex& flat = b;
    for (int y = miny; y <= maxy; y++) {
        float py = (float)y + 0.5f;
        if (py < y0 || py >= y1) continue;
        float ty = (py - ay) * inv_dy;
        if (ty < 0.0f) ty = 0.0f;
        if (ty > 1.0f) ty = 1.0f;
        for (int x = minx; x <= maxx; x++) {
            float px = (float)x + 0.5f;
            if (px < x0 || px >= x1) continue;
            float t = (px - ax) * inv_dx;
            if (t < 0.0f) t = 0.0f;
            if (t > 1.0f) t = 1.0f;
            float r, g, bl, al;
            if (gouraud) {
                r = a.r + (b.r - a.r) * t;
                g = a.g + (b.g - a.g) * t;
                bl = a.b + (b.b - a.b) * t;
                al = a.a + (b.a - a.a) * t;
            } else {
                r = (float)flat.r; g = (float)flat.g; bl = (float)flat.b; al = (float)flat.a;
            }
            // Sprites map U/S/Q along X and V/T along Y.
            float tu = a.u + (b.u - a.u) * t;
            float tv = a.v + (b.v - a.v) * ty;
            float ss = a.s + (b.s - a.s) * t;
            float tt = a.t + (b.t - a.t) * ty;
            float qq = a.q + (b.q - a.q) * t;
            float fog = a.fog + ((float)b.fog - (float)a.fog) * t;
            u32 z = (u32)(a.z + ((float)(b.z - a.z)) * t);
            shade_pixel(*this, x, y, z, flat.z32, r, g, bl, al, tu, tv, use_st, ss, tt, qq, fog);
        }
    }
    (void)textured;
}

void System::gs_draw_line(const Gs::Vertex& a, const Gs::Vertex& b) {
    gs_prims++;
    if (gs_prims <= 120 || (gs.frame_count >= 203 && gs.frame_count <= 232))
        logf("[dbg] line n=%llu f=%llu attr=%03x a=(%d,%d,c=%08x) b=(%d,%d,c=%08x)\n",
             (unsigned long long)gs_prims, (unsigned long long)gs.frame_count, gs_prim_attr(),
             a.x, a.y, a.color, b.x, b.y, b.color);
    u32 attr = gs_prim_attr();
    bool gouraud = (attr & 0x08u) != 0;
    bool use_st = (attr & 0x100u) == 0;
    float ax = (float)a.x / 16.0f, ay = (float)a.y / 16.0f;
    float bx = (float)b.x / 16.0f, by = (float)b.y / 16.0f;
    float dx = bx - ax, dy = by - ay;
    float len = std::max(fabsf(dx), fabsf(dy));
    int steps = (int)ceilf(len * 2.0f);
    if (steps < 1) steps = 1;
    if (steps > 4096) steps = 4096;
    const Gs::Vertex& flat = b;
    int lastx = -1, lasty = -1;
    for (int i = 0; i <= steps; i++) {
        float t = (float)i / (float)steps;
        float px = ax + dx * t, py = ay + dy * t;
        int ix = (int)floorf(px), iy = (int)floorf(py);
        if (ix == lastx && iy == lasty) continue;
        lastx = ix; lasty = iy;
        if (!gs_scissor_ok(ix, iy)) continue;
        float r, g, bl, al;
        if (gouraud) {
            r = a.r + (b.r - a.r) * t;
            g = a.g + (b.g - a.g) * t;
            bl = a.b + (b.b - a.b) * t;
            al = a.a + (b.a - a.a) * t;
        } else {
            r = (float)flat.r; g = (float)flat.g; bl = (float)flat.b; al = (float)flat.a;
        }
        float tu = a.u + (b.u - a.u) * t;
        float tv = a.v + (b.v - a.v) * t;
        float ss = a.s + (b.s - a.s) * t;
        float tt = a.t + (b.t - a.t) * t;
        float qq = a.q + (b.q - a.q) * t;
        float fog = a.fog + ((float)b.fog - (float)a.fog) * t;
        u32 z = (u32)(a.z + ((float)(b.z - a.z)) * t);
        shade_pixel(*this, ix, iy, z, flat.z32, r, g, bl, al, tu, tv, use_st, ss, tt, qq, fog);
    }
}

void System::gs_draw_point(const Gs::Vertex& a) {
    gs_prims++;
    if (gs_prims <= 120 || (gs.frame_count >= 203 && gs.frame_count <= 232))
        logf("[dbg] pt n=%llu f=%llu attr=%03x a=(%d,%d,c=%08x)\n",
             (unsigned long long)gs_prims, (unsigned long long)gs.frame_count, gs_prim_attr(),
             a.x, a.y, a.color);
    int x = (a.x + 8) >> 4;
    int y = (a.y + 8) >> 4;
    if (!gs_scissor_ok(x, y)) return;
    u32 attr = gs_prim_attr();
    bool use_st = (attr & 0x100u) == 0;
    shade_pixel(*this, x, y, a.z, a.z32, (float)a.r, (float)a.g, (float)a.b, (float)a.a,
                (float)a.u, (float)a.v, use_st, a.s, a.t, a.q, (float)a.fog);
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
        case 0x3D: return (u32)g.fogcol[0];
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
            // With PRMODECONT=1 the attribute bits (3-10) come from PRIM; otherwise
            // PRIM only supplies the primitive type and PRMODE supplies the attributes.
            // Writing PRIM discards any partially assembled primitive.
            u64 old = g.prim;
            g.vtx_count = 0;
            if (g.prmodecont & 1ull) g.prim = data & 0x7FFu;
            else g.prim = (g.prim & ~7ull) | (data & 7u);
            if (g.prim != old && g.frame_count >= 88 && g.frame_count <= 100)
                logf("[dbg] PRIM f=%llu -> %03llx (data=%llx pmc=%llu prm=%03llx)\n",
                     (unsigned long long)g.frame_count, (unsigned long long)g.prim,
                     (unsigned long long)data, (unsigned long long)g.prmodecont,
                     (unsigned long long)g.prmode);
            break;
        }
        case 0x01:  // RGBAQ
            g.rgbaq = data;
            break;
        case 0x02:  // ST
            g.st = data;
            break;
        case 0x03:  // UV
            g.uv = data & 0x00003FFF00003FFFull;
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
            v.v = (u32)((g.uv >> 32) & 0x3FFFu);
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
        case 0x06: g.tex0[0] = data; break;
        case 0x07: g.tex0[1] = data; break;
        case 0x08: g.clamp[0] = data & 0x7Full; break;
        case 0x09: g.clamp[1] = data & 0x7Full; break;
        case 0x0A: g.fog = data & 0xFFu; break;
        case 0x14: g.tex1[0] = data; break;
        case 0x15: g.tex1[1] = data; break;
        case 0x16: {  // TEX2: only format and CLUT fields are taken
            u64 keep = (1ull << 20) - 1ull;  // TBP0+TBW
            keep |= (0xFull << 26) | (0xFull << 30) | (1ull << 34) | (3ull << 35);  // TW/TH/TCC/TFX
            keep |= 0x1Full << 61;
            g.tex0[0] = (g.tex0[0] & keep) | (data & ~keep);
            g.tex2[0] = data;
            break;
        }
        case 0x17: {
            u64 keep = (1ull << 20) - 1ull;
            keep |= (0xFull << 26) | (0xFull << 30) | (1ull << 34) | (3ull << 35);
            keep |= 0x1Full << 61;
            g.tex0[1] = (g.tex0[1] & keep) | (data & ~keep);
            g.tex2[1] = data;
            break;
        }
        case 0x18: g.xyoffset[0] = data & 0x0000FFFF0000FFFFull; break;
        case 0x19: g.xyoffset[1] = data & 0x0000FFFF0000FFFFull; break;
        case 0x1A:
            if ((data & 1ull) != g.prmodecont && g.frame_count >= 88 && g.frame_count <= 100)
                logf("[dbg] PRMODECONT f=%llu -> %llu\n", (unsigned long long)g.frame_count,
                     (unsigned long long)(data & 1ull));
            g.prmodecont = data & 1ull; break;
        case 0x1B:
            // Writes to PRMODE are ignored while PRMODECONT selects PRIM attributes.
            if (!(g.prmodecont & 1ull)) {
                u64 old = g.prmode;
                g.prmode = data & 0x7F8ull;
                if (g.prmode != old && g.frame_count >= 88 && g.frame_count <= 100)
                    logf("[dbg] PRMODE f=%llu -> %03llx (raw=%llx)\n",
                         (unsigned long long)g.frame_count, (unsigned long long)g.prmode,
                         (unsigned long long)data);
            }
            break;
        case 0x1C: g.texclut = data; break;
        case 0x22: g.scanmsk = data & 3ull; break;
        case 0x34: g.miptbp1[0] = data; break;
        case 0x35: g.miptbp1[1] = data; break;
        case 0x36: g.miptbp2[0] = data; break;
        case 0x37: g.miptbp2[1] = data; break;
        case 0x3B: g.texa = data; break;
        case 0x3D: g.fogcol[0] = data & 0xFFFFFFull; break;
        case 0x3F: break;  // TEXFLUSH
        case 0x40: g.scissor[0] = data; break;
        case 0x41: g.scissor[1] = data; break;
        case 0x42: g.alpha[0] = data & 0x1FFull; break;
        case 0x43: g.alpha[1] = data & 0x1FFull; break;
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
            if (dir == 0 && g.frame_count >= 180 && g.frame_count <= 260) {
                logf("[trx] f=%llu dir=0 bitblt=%016llx pos=%016llx reg=%016llx\n",
                     (unsigned long long)g.frame_count, (unsigned long long)g.bitbltbuf,
                     (unsigned long long)g.trxpos, (unsigned long long)g.trxreg);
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
            if (g.frame_count >= 80 && g.frame_count <= 95)
                logf("[gs] f=%llu SIGNAL data=%08x imr=%04x csr=%08x\n",
                     (unsigned long long)g.frame_count, (u32)data, (u32)g.imr, (u32)g.csr);
            if (!(g.imr & 0x100ull)) intc_raise(0);
            break;
        }
        case 0x61: {  // FINISH
            g.csr |= 0x02ull;
            if (g.frame_count >= 80 && g.frame_count <= 95)
                logf("[gs] f=%llu FINISH imr=%04x csr=%08x\n",
                     (unsigned long long)g.frame_count, (u32)g.imr, (u32)g.csr);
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

    u32 dw = 0, dh = 0, magh = 0, magv = 0;
    u32 fbp = 0, fbw = 10, fpsm = 0, dbx = 0, dby = 0;
    bool have_disp = false;

    for (int circuit = 0; circuit < 2 && !have_disp; circuit++) {
        u64 disp = circuit == 0 ? g.display1 : g.display2;
        u64 fb = circuit == 0 ? g.dispfb1 : g.dispfb2;
        u32 w = (u32)((disp >> 32) & 0xFFFull) + 1u;
        u32 h = (u32)((disp >> 44) & 0x7FFull) + 1u;
        if (disp != 0 && w >= 16 && h >= 16) {
            // DISPLAY.DW/DH count in MAGH/MAGV-magnified units; the framebuffer
            // read size is DW/(MAGH+1) x DH/(MAGV+1). A typical 640x448 NTSC
            // mode uses DW=2560 with MAGH=3.
            magh = (u32)((disp >> 23) & 0xFull);
            magv = (u32)((disp >> 27) & 0x3ull);
            u32 mw = magh + 1u, mh = magv + 1u;
            dw = w / mw;
            dh = h / mh;
            if (dw < 16) dw = w;
            if (dh < 16) dh = h;
            fbp = (u32)(fb & 0x1FFull);
            fbw = (u32)((fb >> 9) & 0x3Full);
            fpsm = (u32)((fb >> 15) & 0x1Full);
            dbx = (u32)((fb >> 32) & 0x7FFull);
            dby = (u32)((fb >> 43) & 0x7FFull);
            have_disp = true;
        }
    }
    if (!have_disp) {
        // No valid display registers: fall back to the frame buffer of context 1.
        u64 fr = g.frame[0];
        dw = 640; dh = 448;
        fbp = (u32)(fr & 0x1FFull);
        fbw = (u32)((fr >> 16) & 0x3Full);
        if (!fbw) fbw = 10;
        fpsm = (u32)((fr >> 24) & 0x3Full);
        dbx = dby = 0;
    }
    if (!fbw) fbw = 1;
    if (dw > 1024) dw = 1024;
    if (dh > 1024) dh = 1024;

    Surface src;
    src.base = (fbp << 13) & kVramMask;
    src.psm = fpsm;
    src.bpp = (u32)psm_bpp(fpsm);
    src.stride = fbw * 64u * src.bpp / 8u;

    g.out_w = (int)dw;
    g.out_h = (int)dh;
    g.out.resize((size_t)dw * dh);
    for (u32 y = 0; y < dh; y++) {
        u32 fy = dby + y;
        for (u32 x = 0; x < dw; x++) {
            u32 fx = dbx + x;
            u32 raw = surf_get_raw(*this, src, fx, fy);
            u32 c = raw_to_rgba8(raw, fpsm, src.bpp);
            u32 r = c & 0xFFu, gg = (c >> 8) & 0xFFu, b = (c >> 16) & 0xFFu;
            g.out[(size_t)y * dw + x] = (r << 16) | (gg << 8) | b;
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
    if (psm) {
        su.psm = psm;
        su.bpp = (u32)psm_bpp(psm);
    }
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
