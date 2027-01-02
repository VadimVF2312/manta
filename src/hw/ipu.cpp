// Image Processing Unit: MPEG-1/2 macroblock decoder and colour conversion.
//
// The unit is synchronous: a command runs to completion as soon as its input is available.
// Input is pulled on demand from DMA channel 4 so that MADR/QWC/IPU_BP always describe how far
// the bitstream was really consumed (libmpeg saves and restores the DMA state from them). When
// the input runs dry in the middle of a macroblock, the command rolls back to the start of that
// macroblock, stays BUSY and resumes when more data arrives.
#include "bus.h"
#include "system.h"
#include "ipu_tables.hpp"

#include <algorithm>
#include <cstdio>

namespace {

using namespace manta::ipu_tables;

// ---------------------------------------------------------------------------------------------
// Video decoder tables
//
// The VLC tables are adapted from PS2 Web Recomp / Play! (see ipu_tables.hpp and
// third_party/ps2-web-recomp/runtime/src/ipu/NOTICE).
// ---------------------------------------------------------------------------------------------
constexpr int kEscape = -1, kEob = -2;
constexpr int kMbaStuffing = 34;
enum MbFlag { kIntra = 1, kPattern = 2, kBackward = 4, kForward = 8, kQuant = 16 };
constexpr u8 kNonLinearQ[32] = {
    0, 1, 2, 3, 4, 5, 6, 7, 8, 10, 12, 14, 16, 18, 20, 22,
    24, 28, 32, 36, 40, 44, 48, 52, 56, 64, 72, 80, 88, 96, 104, 112,
};

struct Code { u16 bits; u8 len; };

// Direct lookup on the next Bits bits. len == 0 marks an invalid code.
template <int Bits>
struct Lut {
    struct Entry { s16 value = 0; u8 len = 0; };
    Entry e[1u << Bits];
    void add(Code c, int value) {
        const u32 first = (u32)c.bits << (Bits - c.len);
        const u32 n = 1u << (Bits - c.len);
        for (u32 i = 0; i < n; i++) {
            e[first + i].value = (s16)value;
            e[first + i].len = c.len;
        }
    }
};

struct Tables {
    Lut<16> dct[2];
    Lut<10> dc[2];
    Lut<9> cbp;
    Lut<11> mba;
    Lut<11> motion;
    Lut<2> dmv;
    Lut<6> mb[4];
    s32 cosine[8][8];  // cosine[u][x] = c(u)/2 * cos((2x+1)u*pi/16), 12-bit fraction

    Tables() {
        auto add_dct = [this](int t, const auto& src) {
            for (const Dct& e : src) {
                if (e.run == manta::ipu_tables::kEscape) dct[t].add({e.code, e.length}, kEscape);
                else dct[t].add({e.code, e.length}, (int)e.run * 64 + e.level);
            }
        };
        add_dct(0, kDctTable0);
        add_dct(1, kDctTable1);
        dct[0].add({0x2, 2}, kEob);
        dct[1].add({0x6, 4}, kEob);
        for (const Vlc& e : kDcSizeLuma) dc[0].add({e.code, e.length}, (int)e.value);
        for (const Vlc& e : kDcSizeChroma) dc[1].add({e.code, e.length}, (int)e.value);
        for (const Vlc& e : kCodedBlockPattern) cbp.add({e.code, e.length}, (int)e.value);
        for (const Vlc& e : kMbAddressIncrement) mba.add({e.code, e.length}, (int)(e.value & 0xFFFFu));
        for (const Vlc& e : kMbTypeI) mb[0].add({e.code, e.length}, (int)(e.value & 0xFFFFu));
        for (const Vlc& e : kMbTypeP) mb[1].add({e.code, e.length}, (int)(e.value & 0xFFFFu));
        for (const Vlc& e : kMbTypeB) mb[2].add({e.code, e.length}, (int)(e.value & 0xFFFFu));
        mb[3].add({0x1, 1}, 1);  // D-picture macroblocks are intra; Play! has no separate table
        for (const Vlc& e : kMotionCode) motion.add({e.code, e.length}, (int)(s16)(u16)e.value);
        for (const Vlc& e : kDmVector) dmv.add({e.code, e.length}, (int)(s16)(u16)e.value);

        // cos(k*pi/16)/2 * 4096 for k = 0..8; the u = 0 row carries the extra 1/sqrt(2).
        static const s32 kHalfCos[9] = {2048, 2009, 1892, 1703, 1448, 1138, 784, 400, 0};
        for (int u = 0; u < 8; u++)
            for (int x = 0; x < 8; x++) {
                int k = ((2 * x + 1) * u) % 32;
                if (k > 16) k = 32 - k;
                const s32 c = k <= 8 ? kHalfCos[k] : -kHalfCos[16 - k];
                cosine[u][x] = u == 0 ? 1448 : c;
            }
    }
};

const Tables& tables() {
    static const Tables t;
    return t;
}

struct ColorLuts {
    s32 lum[256], rcr[256], gcr[256], gcb[256], bcb[256];
    ColorLuts() {
        for (int i = 0; i < 256; i++) {
            lum[i] = (0x95 * (i > 16 ? i - 16 : 0)) >> 6;
            const int c = i - 128;
            rcr[i] = (0xcc * c) >> 6;
            gcr[i] = (-0x68 * c) >> 6;
            gcb[i] = (-0x32 * c) >> 6;
            bcb[i] = (0x102 * c) >> 6;
        }
    }
};
const ColorLuts& color_luts() {
    static const ColorLuts l;
    return l;
}

void idct(const s32 in[64], s16 out[64]) {
    const Tables& t = tables();
    // All-AC-zero blocks (flat macroblocks) produce one constant value.
    bool has_ac = false;
    for (int i = 1; i < 64; i++)
        if (in[i]) { has_ac = true; break; }
    if (!has_ac) {
        const s32 tmp = (in[0] * 1448 + 128) >> 8;
        const s16 v = (s16)((tmp * 1448 + (1 << 15)) >> 16);
        for (int i = 0; i < 64; i++) out[i] = v;
        return;
    }
    s32 tmp[64];
    int nz_rows[8], nz_count = 0;
    // Row pass: accumulate the eight outputs of each nonzero input row in parallel over x so
    // the compiler can vectorise it (same integer accumulation order as before).
    for (int y = 0; y < 8; y++) {
        const s32* row = in + y * 8;
        int idx[8], n = 0;
        for (int u = 0; u < 8; u++)
            if (row[u]) idx[n++] = u;
        if (!n) continue;
        nz_rows[nz_count++] = y;
        s32 acc[8] = {};
        for (int k = 0; k < n; k++) {
            const int u = idx[k];
            const s32 c = row[u];
            const s32* cosu = t.cosine[u];
            for (int x = 0; x < 8; x++) acc[x] += c * cosu[x];
        }
        s32* dst = tmp + y * 8;
        for (int x = 0; x < 8; x++) dst[x] = (acc[x] + 128) >> 8;  // keep 4 fraction bits
    }
    // Column pass: produce one output row at a time from the nonzero intermediate rows.
    for (int y = 0; y < 8; y++) {
        s32 acc[8] = {};
        for (int k = 0; k < nz_count; k++) {
            const int v = nz_rows[k];
            const s32 c = t.cosine[v][y];
            const s32* src = tmp + v * 8;
            for (int x = 0; x < 8; x++) acc[x] += src[x] * c;
        }
        s16* dst = out + y * 8;
        for (int x = 0; x < 8; x++) dst[x] = (s16)((acc[x] + (1 << 15)) >> 16);
    }
}

// ---------------------------------------------------------------------------------------------
// Decoder: one command execution attempt
// ---------------------------------------------------------------------------------------------

class Decoder {
public:
    Decoder(System& sys) : s(sys), ipu(sys.ipu), t(tables()) {}

    // Runs the current command. Returns false if it must wait for more input.
    bool run() {
        const u32 cmd = ipu.cmd;
        if (!ipu.started) {
            // FB (bits to skip first) exists only in IDEC, BDEC, VDEC, FDEC and SETIQ.
            if ((cmd >> 28) <= 5) skip(cmd & 0x3Fu);
            if (starved) return rollback();
            ipu.started = true;
            commit();
        }
        switch (cmd >> 28) {
            case 1: return idec();
            case 2: return bdec();
            case 3: return vdec();
            case 4: {  // FDEC
                const u32 v = peek(32);
                if (avail() < 32) return rollback();
                ipu.cmd_data = v;
                return true;
            }
            case 5: return setiq();
            case 6: return setvq();
            case 7: return csc();
            case 8: return pack();
            default: return true;
        }
    }

private:
    System& s;
    Ipu& ipu;
    const Tables& t;
    bool starved = false;
    bool bad = false;

    // ---- bitstream ----
    s64 avail() const { return (s64)ipu.in.size() * 8 - (s64)ipu.pos; }
    void fill(u32 n) {
        u64 lo, hi;
        while (avail() < (s64)n && s.ipu_dma_pull(lo, hi)) s.ipu_in_append(lo, hi);
    }
    // Next n (1..32) bits, zero padded past the end of the available input.
    u32 peek(u32 n) {
        if (avail() < (s64)n) fill(n);
        const size_t byte = ipu.pos >> 3;
        const u32 sh = (u32)(ipu.pos & 7u);
        u64 v;
        if (byte + 8 <= ipu.in.size()) {
            v = bswap64(rd64(ipu.in.data() + byte));
        } else {
            v = 0;
            const size_t sz = ipu.in.size();
            for (size_t i = 0; i < 8; i++) v = (v << 8) | (byte + i < sz ? ipu.in[byte + i] : 0);
        }
        return (u32)((v >> (64 - sh - n)) & (n == 32 ? 0xFFFFFFFFull : ((1ull << n) - 1)));
    }
    void skip(u32 n) {
        if (avail() < (s64)n) {
            fill(n);
            if (avail() < (s64)n) { starved = true; return; }
        }
        ipu.pos += n;
    }
    u32 get(u32 n) {
        if (avail() < (s64)n) {
            fill(n);
            if (avail() < (s64)n) {
                const u32 v = peek(n);
                starved = true;
                return v;
            }
        }
        const u32 v = peek(n);
        ipu.pos += n;
        return v;
    }
    template <int Bits>
    int vlc(const Lut<Bits>& lut) {
        const auto e = lut.e[peek(Bits)];
        if (!e.len) {
            if (avail() < Bits) starved = true; else bad = true;
            return 0;
        }
        skip(e.len);
        return e.value;
    }
    void commit() { ipu.saved = ipu.st; ipu.saved_pos = ipu.pos; }
    bool rollback() { ipu.st = ipu.saved; ipu.pos = ipu.saved_pos; return false; }

    // ---- macroblock decoding ----
    void reset_dc() {
        const int v = 128 << ((ipu.ctrl >> 16) & 3u);
        for (int& d : ipu.st.dc) d = v;
    }
    int quant_scale(u32 code) const { return (ipu.ctrl & (1u << 22)) ? kNonLinearQ[code & 31u] : (int)(code & 31u) * 2; }

    void block(bool intra, int comp, s16 out[64]) {
        const bool mpeg1 = (ipu.ctrl & (1u << 23)) != 0;
        const u8* scan = (ipu.ctrl & (1u << 20)) ? kAlternate : kZigzag;
        const u8* matrix = intra ? ipu.iq : ipu.niq;
        s32 c[64] = {};
        int i = 0;
        s32 parity = 0;
        if (intra) {
            const int size = vlc(t.dc[comp ? 1 : 0]);
            if (size) {
                const int v = (int)get((u32)size);
                ipu.st.dc[comp] += (v >> (size - 1)) ? v : v - (1 << size) + 1;
            }
            c[0] = ipu.st.dc[comp] << (3 - ((ipu.ctrl >> 16) & 3u));
            parity = c[0];
            i = 1;
        }
        const Lut<16>& lut = t.dct[(intra && (ipu.ctrl & (1u << 21))) ? 1 : 0];
        for (bool first = !intra; !starved && !bad; first = false) {
            int run, level;
            if (first && peek(1)) {  // the first coefficient of a non-intra block codes 0/1 as '1'
                skip(1);
                run = 0;
                level = get(1) ? -1 : 1;
            } else {
                const int v = vlc(lut);
                if (starved || bad || v == kEob) break;
                if (v == kEscape) {
                    run = (int)get(6);
                    if (mpeg1) {
                        level = (s8)get(8);
                        if (level == 0) level = (int)get(8);
                        else if (level == -128) level = (int)get(8) - 256;
                    } else {
                        level = (int)get(12);
                        if (level & 0x800) level -= 0x1000;
                    }
                } else {
                    run = v >> 6;
                    level = v & 63;
                    if (get(1)) level = -level;
                }
            }
            i += run;
            if (i > 63) { bad = true; break; }
            const int j = scan[i];
            const int mag = level < 0 ? -level : level;
            int val = intra ? (mag * ipu.st.qscale * matrix[i]) >> 4
                            : ((2 * mag + 1) * ipu.st.qscale * matrix[i]) >> 5;
            if (mpeg1 && val && !(val & 1)) val--;  // MPEG-1 oddification
            val = level < 0 ? -val : val;
            c[j] = std::clamp(val, -2048, 2047);
            i++;
        }
        if (!starved) idct(c, out);
    }

    // Decodes the coded blocks into a planar macroblock: Y 16x16, Cb 8x8, Cr 8x8.
    void macroblock(bool intra, bool field_dct, u32 cbp, s16 mb[384]) {
        if (cbp != 0x3Fu) std::fill(mb, mb + 384, (s16)0);
        for (int b = 0; b < 6 && !starved && !bad; b++) {
            if (!(cbp & (32u >> b))) continue;
            s16 px[64];
            block(intra, b < 4 ? 0 : b - 3, px);
            if (starved) return;
            s16* dst;
            int stride = 8;
            if (b < 4) {
                stride = field_dct ? 32 : 16;
                dst = mb + (b & 1) * 8 + (b >> 1) * (field_dct ? 16 : 128);
            } else {
                dst = mb + 256 + (b - 4) * 64;
            }
            const int lo = intra ? 0 : -256;
            for (int y = 0; y < 8; y++)
                for (int x = 0; x < 8; x++) dst[y * stride + x] = (s16)std::clamp<int>(px[y * 8 + x], lo, 255);
        }
    }

    // After a slice/macroblock the unit byte-aligns over zero stuffing and looks for the
    // next start code: 000001 sets SCD, anything else sets ECD.
    bool finish_stream(u32 cbp) {
        if (peek(8) == 0) {
            if (avail() < 8) return false;
            skip((8 - (ipu.pos & 7u)) & 7u);
            for (;;) {
                const u32 v = peek(24);
                if (avail() < 24) return false;
                if (v) {
                    ipu.ctrl |= v == 1 ? (1u << 15) : (1u << 14);
                    break;
                }
                skip(8);
            }
        }
        ipu.ctrl = (ipu.ctrl & ~0x3F00u) | (cbp << 8);
        return true;
    }

    bool bdec() {
        const u32 cmd = ipu.cmd;
        const bool intra = (cmd & (1u << 27)) != 0;
        if (cmd & (1u << 26)) reset_dc();
        ipu.st.qscale = quant_scale(cmd >> 16);
        const u32 cbp = intra ? 0x3Fu : (u32)vlc(t.cbp);
        s16 mb[384];
        macroblock(intra, (cmd & (1u << 25)) != 0, cbp, mb);
        if (starved) return rollback();
        if (bad) {
            ipu.ctrl |= 1u << 14;
        } else if (!finish_stream(cbp)) {
            return rollback();
        }
        s.ipu_out_append((const u8*)mb, sizeof(mb));
        return true;
    }

    bool idec() {
        const u32 cmd = ipu.cmd;
        if (!ipu.st.in_slice) {
            ipu.st.in_slice = true;
            ipu.st.qscale = quant_scale(cmd >> 16);
            reset_dc();
            commit();
        }
        for (;;) {
            if (ipu.st.need_mb) {
                const int flags = vlc(t.mb[0]);
                const bool field_dct = (cmd & (1u << 24)) && !bad && get(1);
                if (flags & kQuant) ipu.st.qscale = quant_scale(get(5));
                s16 mb[384];
                macroblock(true, field_dct, 0x3F, mb);
                if (starved) return rollback();
                if (bad) { ipu.ctrl |= 1u << 14; break; }
                u8 raw[384];
                for (int i = 0; i < 384; i++) raw[i] = (u8)mb[i];
                emit_rgb(raw);
                ipu.st.need_mb = false;
                commit();
            }
            // The next macroblock follows only if a valid address increment does.
            const int inc = vlc(t.mba);
            if (starved) return rollback();
            if (bad) {
                bad = false;
                if (!finish_stream(0x3F)) return rollback();
                break;
            }
            if (inc < kMbaStuffing) {
                if (inc > 1) reset_dc();
                ipu.st.need_mb = true;
            }
            commit();
        }
        return true;
    }

    bool vdec() {
        const u32 pct = (ipu.ctrl >> 24) & 7u;
        const size_t start = ipu.pos;
        int value = 0;
        switch ((ipu.cmd >> 26) & 3u) {
            case 0: value = vlc(t.mba); break;
            case 1: {
                const int p = pct >= 1 && pct <= 4 ? (int)pct - 1 : 0;
                value = vlc(t.mb[p]);
                // The IPU reports the motion type inline for frame-predicted P/B macroblocks.
                if (value && p == 1 && (value & kForward)) value |= 0x80;  // MC_FRAME
                if (value && p == 2) value |= 0x80;
                break;
            }
            case 2: value = vlc(t.motion); break;
            case 3: value = vlc(t.dmv); break;
        }
        if (starved) return rollback();
        const u32 len = (u32)(ipu.pos - start);
        ipu.cmd_data = bad ? 0u : ((u32)(u16)(s16)value | (len << 16));
        if (bad) ipu.ctrl |= 1u << 14;
        return true;
    }

    // ---- tables and colour conversion ----
    bool read_bytes(u8* dst, u32 n) {
        u32 done = 0;
        while (done < n) {
            if ((ipu.pos & 7u) == 0) {
                const size_t byte = ipu.pos >> 3;
                size_t have = byte < ipu.in.size() ? ipu.in.size() - byte : 0;
                if (have == 0) {
                    fill(8);
                    have = byte < ipu.in.size() ? ipu.in.size() - byte : 0;
                    if (have == 0) { starved = true; return false; }
                }
                const u32 take = (u32)std::min<size_t>(n - done, have);
                std::memcpy(dst + done, ipu.in.data() + byte, take);
                ipu.pos += (s64)take * 8;
                done += take;
                continue;
            }
            const u32 v = get(8);
            if (starved) return false;
            dst[done++] = (u8)v;
        }
        return true;
    }
    bool setiq() {
        u8 m[64];
        if (!read_bytes(m, 64)) return rollback();
        u8* dst = (ipu.cmd & (1u << 27)) ? ipu.niq : ipu.iq;
        std::memcpy(dst, m, 64);  // raw stream order, indexed by scan position
        return true;
    }
    bool setvq() {
        u8 m[32];
        if (!read_bytes(m, 32)) return rollback();
        for (int i = 0; i < 16; i++) ipu.vq[i] = rd16(m + i * 2);
        return true;
    }
    bool csc() {
        const u32 mbc = ipu.cmd & 0x7FFu;
        while (ipu.st.count < mbc) {
            u8 raw[384];
            if (!read_bytes(raw, 384)) return rollback();
            emit_rgb(raw);
            ipu.st.count++;
            commit();
        }
        return true;
    }
    bool pack() {
        while (ipu.st.count < (ipu.cmd & 0x7FFu)) {
            u8 raw[1024];
            if (!read_bytes(raw, 1024)) return rollback();
            if (ipu.cmd & (1u << 27)) {
                emit_rgb16(raw);
            } else {  // INDX4: nearest entry of the VQ colour table
                u8 out[128] = {};
                for (int i = 0; i < 256; i++) {
                    int best = 0, best_d = 1 << 30;
                    for (int k = 0; k < 16; k++) {
                        const int dr = (raw[i * 4] >> 3) - (ipu.vq[k] & 31);
                        const int dg = (raw[i * 4 + 1] >> 3) - ((ipu.vq[k] >> 5) & 31);
                        const int db = (raw[i * 4 + 2] >> 3) - ((ipu.vq[k] >> 10) & 31);
                        const int d = dr * dr + dg * dg + db * db;
                        if (d < best_d) { best_d = d; best = k; }
                    }
                    out[i >> 1] |= (u8)(best << ((i & 1) * 4));
                }
                s.ipu_out_append(out, sizeof(out));
            }
            ipu.st.count++;
            commit();
        }
        return true;
    }
    void emit_rgb16(const u8 rgba[1024]) {  // dithering (DTE) is not modelled
        u8 out[512];
        for (int i = 0; i < 256; i++) {
            const u8* p = rgba + i * 4;
            wr16(out + i * 2, (u16)((p[0] >> 3) | ((p[1] >> 3) << 5) | ((p[2] >> 3) << 10) |
                                    (p[3] == 0x40 ? 0x8000 : 0)));
        }
        s.ipu_out_append(out, sizeof(out));
    }
    void emit_rgb(const u8 raw[384]) {
        const ColorLuts& L = color_luts();
        const bool idec_cmd = (ipu.cmd >> 28) == 1;
        const u8 sign = idec_cmd && (ipu.cmd & (1u << 25)) ? 0x80 : 0;
        const int th0 = (int)(ipu.th & 0x1FFu), th1 = (int)((ipu.th >> 16) & 0x1FFu);
        u8 out[1024];
        for (int y = 0; y < 16; y += 2) {
            for (int x = 0; x < 16; x += 2) {
                // One chroma pair drives a 2x2 pixel group.
                const int ci = 256 + (y >> 1) * 8 + (x >> 1);
                const u8 cbv = raw[ci], crv = raw[ci + 64];
                const int rcr = L.rcr[crv], gcr = L.gcr[crv], gcb = L.gcb[cbv], bcb = L.bcb[cbv];
                for (int dy = 0; dy < 2; dy++) {
                    const int row = (y + dy) * 16 + x;
                    u8* p = out + row * 4;
                    for (int dx = 0; dx < 2; dx++, p += 4) {
                        const int lum = L.lum[raw[row + dx]];
                        int r = (lum + rcr + 1) >> 1;
                        int g = (lum + gcr + gcb + 1) >> 1;
                        int b = (lum + bcb + 1) >> 1;
                        r = r < 0 ? 0 : (r > 255 ? 255 : r);
                        g = g < 0 ? 0 : (g > 255 ? 255 : g);
                        b = b < 0 ? 0 : (b > 255 ? 255 : b);
                        p[0] = (u8)r;
                        p[1] = (u8)g;
                        p[2] = (u8)b;
                        p[3] = 0x80;
                        if (th0 > 0 && r < th0 && g < th0 && b < th0) {
                            p[0] = p[1] = p[2] = p[3] = 0;
                        } else if (th1 > 0 && r < th1 && g < th1 && b < th1) {
                            p[3] = 0x40;
                        }
                        if (sign) { p[0] ^= 0x80; p[1] ^= 0x80; p[2] ^= 0x80; }
                    }
                }
            }
        }
        if (ipu.cmd & (1u << 27)) emit_rgb16(out);
        else s.ipu_out_append(out, sizeof(out));
    }
};

}  // namespace

// ---------------------------------------------------------------------------------------------
// FIFOs
// ---------------------------------------------------------------------------------------------
void System::ipu_in_append(u64 lo, u64 hi) {
    const size_t n = ipu.in.size();
    ipu.in.resize(n + 16);
    wr64(ipu.in.data() + n, lo);
    wr64(ipu.in.data() + n + 8, hi);
}

void System::ipu_out_append(const u8* data, u32 bytes) {
    ipu.out.insert(ipu.out.end(), data, data + bytes);
}

bool System::ipu_out_pop(u64& lo, u64& hi) {
    if (ipu.out.size() - ipu.out_pos < 16) return false;
    lo = rd64(ipu.out.data() + ipu.out_pos);
    hi = rd64(ipu.out.data() + ipu.out_pos + 8);
    ipu.out_pos += 16;
    if (ipu.out_pos == ipu.out.size()) { ipu.out.clear(); ipu.out_pos = 0; }
    return true;
}

// Moves as much work as possible: input DMA -> command -> output DMA.
void System::ipu_pump() {
    if (ipu.pumping) return;  // reached again through DMA completion
    ipu.pumping = true;
    if (ipu.busy && Decoder(*this).run()) {
        ipu.busy = false;
        intc_raise(8);
    }
    // Drop consumed quadwords, then keep the 8-quadword input FIFO topped up.
    if (!ipu.busy) {
        const size_t used = std::min(ipu.pos / 128, ipu.in.size() / 16);
        ipu.in.erase(ipu.in.begin(), ipu.in.begin() + (std::ptrdiff_t)(used * 16));
        ipu.pos -= used * 128;
    }
    u64 lo, hi;
    while (ipu.in.size() < 8 * 16 && ipu_dma_pull(lo, hi)) ipu_in_append(lo, hi);
    ipu_dma_drain();
    ipu.pumping = false;
}

// ---------------------------------------------------------------------------------------------
// Registers
// ---------------------------------------------------------------------------------------------
u32 System::ipu_read(u32 off) {
    ipu_pump();
    const u32 qwords = (u32)(ipu.in.size() / 16);
    const u32 fp = std::min(qwords, 2u);
    const u32 ifc = std::min(qwords - fp, 8u);
    const u32 busy = ipu.busy ? 0x80000000u : 0u;
    switch (off) {
        case 0x00: return ipu.cmd_data;
        case 0x04: return busy;
        case 0x10: {
            const u32 ofc = (u32)std::min<size_t>((ipu.out.size() - ipu.out_pos) / 16, 8);
            return (ipu.ctrl & 0x47F3FF00u) | busy | (ofc << 4) | ifc;
        }
        case 0x20: return (u32)(ipu.pos & 127u) | (ifc << 8) | (fp << 16);
        case 0x30:
        case 0x34: {
            const s64 avail = (s64)ipu.in.size() * 8 - (s64)ipu.pos;
            if (off == 0x34) return (busy || avail < 32) ? 0x80000000u : 0u;
            u64 v = 0;
            for (size_t i = 0; i < 5; i++) {
                const size_t b = (ipu.pos >> 3) + i;
                v = (v << 8) | (b < ipu.in.size() ? ipu.in[b] : 0);
            }
            return (u32)(v >> (8 - (ipu.pos & 7u)));
        }
        default: return 0;
    }
}

void System::ipu_write(u32 off, u32 v) {
    if (off == 0x10) {
        if (v & 0x40000000u) {  // RST: abort the command and flush both FIFOs
            ipu.busy = false;
            ipu.in.clear();
            ipu.out.clear();
            ipu.pos = ipu.out_pos = 0;
            ipu.cmd_data = 0;
            ipu.ctrl = 0;
        }
        ipu.ctrl = (ipu.ctrl & 0xFF00u) | (v & 0x07F30000u);
        return;
    }
    if (off != 0x00) return;
    if (ipu.busy) {
        logf("[ipu] command %08x written while busy with %08x\n", v, ipu.cmd);
        return;
    }
    ipu.cmd = v;
    ipu.ctrl &= ~0xC000u;  // ECD / SCD
    ipu.commands++;
    if ((v >> 28) == 0) {  // BCLR: flush the input FIFO and set the bit position
        ipu.in.clear();
        ipu.pos = v & 0x7Fu;
        ipu_pump();
        return;
    }
    if ((v >> 28) == 9) {  // SETTH
        ipu.th = v & 0x01FF01FFu;
        return;
    }
    ipu.st.in_slice = false;
    ipu.st.need_mb = true;
    ipu.st.count = 0;
    ipu.started = false;
    ipu.saved = ipu.st;
    ipu.saved_pos = ipu.pos;
    ipu.busy = true;
    ipu_pump();
}
