// Image Processing Unit: MPEG-1/2 macroblock decoder and colour conversion.
//
// The unit is synchronous: a command runs to completion as soon as its input is available.
// Input is pulled on demand from DMA channel 4 so that MADR/QWC/IPU_BP always describe how far
// the bitstream was really consumed (libmpeg saves and restores the DMA state from them). When
// the input runs dry in the middle of a macroblock, the command rolls back to the start of that
// macroblock, stays BUSY and resumes when more data arrives.
#include "bus.h"
#include "system.h"

#include <algorithm>
#include <cstdio>

namespace {

// ---------------------------------------------------------------------------------------------
// Variable length code tables (ISO/IEC 13818-2 Annex B)
// ---------------------------------------------------------------------------------------------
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

constexpr int kEscape = -1, kEob = -2;

// DCT coefficients: codes are grouped by run, each group listing levels 1, 2, 3...
// Value encoding in the LUT: run * 64 + level.
constexpr u8 kLevelsPerRun[2][32] = {
    {40, 18, 5, 4, 3, 3, 3, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1},
    {40, 18, 5, 4, 3, 3, 3, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1},
};

constexpr Code kDctB14[111] = {
    {0x03,2},{0x04,4},{0x05,5},{0x06,7},{0x26,8},{0x21,8},{0x0a,10},{0x1d,12},
    {0x18,12},{0x13,12},{0x10,12},{0x1a,13},{0x19,13},{0x18,13},{0x17,13},{0x1f,14},
    {0x1e,14},{0x1d,14},{0x1c,14},{0x1b,14},{0x1a,14},{0x19,14},{0x18,14},{0x17,14},
    {0x16,14},{0x15,14},{0x14,14},{0x13,14},{0x12,14},{0x11,14},{0x10,14},{0x18,15},
    {0x17,15},{0x16,15},{0x15,15},{0x14,15},{0x13,15},{0x12,15},{0x11,15},{0x10,15},
    {0x03,3},{0x06,6},{0x25,8},{0x0c,10},{0x1b,12},{0x16,13},{0x15,13},{0x1f,15},{0x1e,15},
    {0x1d,15},{0x1c,15},{0x1b,15},{0x1a,15},{0x19,15},{0x13,16},{0x12,16},{0x11,16},{0x10,16},
    {0x05,4},{0x04,7},{0x0b,10},{0x14,12},{0x14,13},
    {0x07,5},{0x24,8},{0x1c,12},{0x13,13},
    {0x06,5},{0x0f,10},{0x12,12},
    {0x07,6},{0x09,10},{0x12,13},
    {0x05,6},{0x1e,12},{0x14,16},
    {0x04,6},{0x15,12},
    {0x07,7},{0x11,12},
    {0x05,7},{0x11,13},
    {0x27,8},{0x10,13},
    {0x23,8},{0x1a,16},
    {0x22,8},{0x19,16},
    {0x20,8},{0x18,16},
    {0x0e,10},{0x17,16},
    {0x0d,10},{0x16,16},
    {0x08,10},{0x15,16},
    {0x1f,12},{0x1a,12},{0x19,12},{0x17,12},{0x16,12},
    {0x1f,13},{0x1e,13},{0x1d,13},{0x1c,13},{0x1b,13},
    {0x1f,16},{0x1e,16},{0x1d,16},{0x1c,16},{0x1b,16},
};

constexpr Code kDctB15[111] = {
    {0x02,2},{0x06,3},{0x07,4},{0x1c,5},{0x1d,5},{0x05,6},{0x04,6},{0x7b,7},
    {0x7c,7},{0x23,8},{0x22,8},{0xfa,8},{0xfb,8},{0xfe,8},{0xff,8},{0x1f,14},
    {0x1e,14},{0x1d,14},{0x1c,14},{0x1b,14},{0x1a,14},{0x19,14},{0x18,14},{0x17,14},
    {0x16,14},{0x15,14},{0x14,14},{0x13,14},{0x12,14},{0x11,14},{0x10,14},{0x18,15},
    {0x17,15},{0x16,15},{0x15,15},{0x14,15},{0x13,15},{0x12,15},{0x11,15},{0x10,15},
    {0x02,3},{0x06,5},{0x79,7},{0x27,8},{0x20,8},{0x16,13},{0x15,13},{0x1f,15},{0x1e,15},
    {0x1d,15},{0x1c,15},{0x1b,15},{0x1a,15},{0x19,15},{0x13,16},{0x12,16},{0x11,16},{0x10,16},
    {0x05,5},{0x07,7},{0xfc,8},{0x0c,10},{0x14,13},
    {0x07,5},{0x26,8},{0x1c,12},{0x13,13},
    {0x06,6},{0xfd,8},{0x12,12},
    {0x07,6},{0x04,9},{0x12,13},
    {0x06,7},{0x1e,12},{0x14,16},
    {0x04,7},{0x15,12},
    {0x05,7},{0x11,12},
    {0x78,7},{0x11,13},
    {0x7a,7},{0x10,13},
    {0x21,8},{0x1a,16},
    {0x25,8},{0x19,16},
    {0x24,8},{0x18,16},
    {0x05,9},{0x17,16},
    {0x07,9},{0x16,16},
    {0x0d,10},{0x15,16},
    {0x1f,12},{0x1a,12},{0x19,12},{0x17,12},{0x16,12},
    {0x1f,13},{0x1e,13},{0x1d,13},{0x1c,13},{0x1b,13},
    {0x1f,16},{0x1e,16},{0x1d,16},{0x1c,16},{0x1b,16},
};

constexpr Code kDcLuma[12] = {
    {0x4,3},{0x0,2},{0x1,2},{0x5,3},{0x6,3},{0xe,4},{0x1e,5},{0x3e,6},{0x7e,7},{0xfe,8},{0x1fe,9},{0x1ff,9},
};
constexpr Code kDcChroma[12] = {
    {0x0,2},{0x1,2},{0x2,2},{0x6,3},{0xe,4},{0x1e,5},{0x3e,6},{0x7e,7},{0xfe,8},{0x1fe,9},{0x3fe,10},{0x3ff,10},
};

constexpr Code kCbp[64] = {
    {0x01,9},{0x0b,5},{0x09,5},{0x0d,6},{0x0d,4},{0x17,7},{0x13,7},{0x1f,8},
    {0x0c,4},{0x16,7},{0x12,7},{0x1e,8},{0x13,5},{0x1b,8},{0x17,8},{0x13,8},
    {0x0b,4},{0x15,7},{0x11,7},{0x1d,8},{0x11,5},{0x19,8},{0x15,8},{0x11,8},
    {0x0f,6},{0x0f,8},{0x0d,8},{0x03,9},{0x0f,5},{0x0b,8},{0x07,8},{0x07,9},
    {0x0a,4},{0x14,7},{0x10,7},{0x1c,8},{0x0e,6},{0x0e,8},{0x0c,8},{0x02,9},
    {0x10,5},{0x18,8},{0x14,8},{0x10,8},{0x0e,5},{0x0a,8},{0x06,8},{0x06,9},
    {0x12,5},{0x1a,8},{0x16,8},{0x12,8},{0x0d,5},{0x09,8},{0x05,8},{0x05,9},
    {0x0c,5},{0x08,8},{0x04,8},{0x04,9},{0x07,3},{0x0a,5},{0x08,5},{0x0c,6},
};

// Index 0..32 = increment 1..33; the IPU reports stuffing as 34 and escape as 35.
constexpr Code kMbaInc[35] = {
    {0x1,1},{0x3,3},{0x2,3},{0x3,4},{0x2,4},{0x3,5},{0x2,5},{0x7,7},{0x6,7},
    {0xb,8},{0xa,8},{0x9,8},{0x8,8},{0x7,8},{0x6,8},
    {0x17,10},{0x16,10},{0x15,10},{0x14,10},{0x13,10},{0x12,10},
    {0x23,11},{0x22,11},{0x21,11},{0x20,11},{0x1f,11},{0x1e,11},{0x1d,11},{0x1c,11},{0x1b,11},
    {0x1a,11},{0x19,11},{0x18,11},{0x0f,11},{0x08,11},
};
constexpr int kMbaStuffing = 34, kMbaEscape = 35;

constexpr Code kMotion[17] = {
    {0x1,1},{0x1,2},{0x1,3},{0x1,4},{0x3,6},{0x5,7},{0x4,7},{0x3,7},{0xb,9},{0xa,9},{0x9,9},
    {0x11,10},{0x10,10},{0x0f,10},{0x0e,10},{0x0d,10},{0x0c,10},
};

enum MbFlag { kIntra = 1, kPattern = 2, kBackward = 4, kForward = 8, kQuant = 16 };
struct MbType { Code c; u8 flags; };
constexpr MbType kMbI[] = {{{1,1}, kIntra}, {{1,2}, kIntra | kQuant}};
constexpr MbType kMbP[] = {
    {{1,1}, kForward | kPattern}, {{1,2}, kPattern}, {{1,3}, kForward}, {{3,5}, kIntra},
    {{2,5}, kQuant | kForward | kPattern}, {{1,5}, kQuant | kPattern}, {{1,6}, kQuant | kIntra},
};
constexpr MbType kMbB[] = {
    {{2,2}, kForward | kBackward}, {{3,2}, kForward | kBackward | kPattern},
    {{2,3}, kBackward}, {{3,3}, kBackward | kPattern}, {{2,4}, kForward}, {{3,4}, kForward | kPattern},
    {{3,5}, kIntra}, {{2,5}, kQuant | kForward | kBackward | kPattern},
    {{3,6}, kQuant | kForward | kPattern}, {{2,6}, kQuant | kBackward | kPattern}, {{1,6}, kQuant | kIntra},
};
constexpr MbType kMbD[] = {{{1,1}, kIntra}};

constexpr u8 kZigzag[64] = {
     0,  1,  8, 16,  9,  2,  3, 10, 17, 24, 32, 25, 18, 11,  4,  5,
    12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13,  6,  7, 14, 21, 28,
    35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51,
    58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63,
};
constexpr u8 kAltScan[64] = {
     0,  8, 16, 24,  1,  9,  2, 10, 17, 25, 32, 40, 48, 56, 57, 49,
    41, 33, 26, 18,  3, 11,  4, 12, 19, 27, 34, 42, 50, 58, 35, 43,
    51, 59, 20, 28,  5, 13,  6, 14, 21, 29, 36, 44, 52, 60, 37, 45,
    53, 61, 22, 30,  7, 15, 23, 31, 38, 46, 54, 62, 39, 47, 55, 63,
};
constexpr u8 kNonLinearQ[32] = {
    0, 1, 2, 3, 4, 5, 6, 7, 8, 10, 12, 14, 16, 18, 20, 22,
    24, 28, 32, 36, 40, 44, 48, 52, 56, 64, 72, 80, 88, 96, 104, 112,
};

struct Tables {
    Lut<16> dct[2];
    Lut<10> dc[2];
    Lut<9> cbp;
    Lut<11> mba;
    Lut<10> motion;
    Lut<6> mb[4];
    s32 cosine[8][8];  // cosine[u][x] = c(u)/2 * cos((2x+1)u*pi/16), 12-bit fraction

    Tables() {
        const Code* src[2] = {kDctB14, kDctB15};
        for (int t = 0; t < 2; t++) {
            int k = 0;
            for (int run = 0; run < 32; run++)
                for (int level = 1; level <= kLevelsPerRun[t][run]; level++)
                    dct[t].add(src[t][k++], run * 64 + level);
            dct[t].add({0x1, 6}, kEscape);
        }
        dct[0].add({0x2, 2}, kEob);
        dct[1].add({0x6, 4}, kEob);
        for (int i = 0; i < 12; i++) { dc[0].add(kDcLuma[i], i); dc[1].add(kDcChroma[i], i); }
        for (int i = 0; i < 64; i++) cbp.add(kCbp[i], i);
        for (int i = 0; i < 35; i++) mba.add(kMbaInc[i], i + 1);
        for (int i = 0; i < 17; i++) motion.add(kMotion[i], i);
        for (const auto& m : kMbI) mb[0].add(m.c, m.flags);
        for (const auto& m : kMbP) mb[1].add(m.c, m.flags);
        for (const auto& m : kMbB) mb[2].add(m.c, m.flags);
        for (const auto& m : kMbD) mb[3].add(m.c, m.flags);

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

void idct(const s32 in[64], s16 out[64]) {
    const Tables& t = tables();
    s32 tmp[64];
    for (int y = 0; y < 8; y++) {
        const s32* row = in + y * 8;
        int last = 7;
        while (last >= 0 && !row[last]) last--;
        for (int x = 0; x < 8; x++) {
            s32 acc = 0;
            for (int u = 0; u <= last; u++) acc += row[u] * t.cosine[u][x];
            tmp[y * 8 + x] = (acc + 128) >> 8;  // keep 4 fraction bits
        }
    }
    for (int x = 0; x < 8; x++)
        for (int y = 0; y < 8; y++) {
            s32 acc = 0;
            for (int v = 0; v < 8; v++) acc += tmp[v * 8 + x] * t.cosine[v][y];
            out[y * 8 + x] = (s16)((acc + (1 << 15)) >> 16);
        }
}

// ---------------------------------------------------------------------------------------------
// Decoder: one command execution attempt
// ---------------------------------------------------------------------------------------------

// Temporary diagnostic: dump YCbCr input and RGB32 output of selected full-frame CSC commands.
FILE* g_csc_in = nullptr;
FILE* g_csc_out = nullptr;
int g_csc_dump_id = 0;
int dump_csc_begin(u32 mbc, System& s) {
    if (mbc != 0x340) return 0;
    static int idx = 0;
    idx++;
    s.ipu.csc_frames = (u64)idx;
    if (idx >= 20 && idx <= 62) {
        char name[128];
        std::snprintf(name, sizeof(name), "tests/research/csci_%03d.bin", idx);
        g_csc_in = std::fopen(name, "wb");
        if (idx == 29 || idx == 31 || idx == 51) {
            std::snprintf(name, sizeof(name), "tests/research/csco_%03d.bin", idx);
            g_csc_out = std::fopen(name, "wb");
        } else {
            g_csc_out = nullptr;
        }
        g_csc_dump_id = idx;
        std::fprintf(stderr, "[dbgipu] CSC dump #%d start\n", idx);
        return idx;
    }
    return 0;
}
void dump_csc_mb(int, u32, const u8* raw) {
    if (g_csc_in) std::fwrite(raw, 1, 384, g_csc_in);
}
void dump_csc_out_mb(int, u32, const u8* data, size_t n) {
    if (g_csc_out) std::fwrite(data, 1, n, g_csc_out);
}
void dump_csc_abort(int) {
    if (g_csc_in) { std::fclose(g_csc_in); g_csc_in = nullptr; }
    if (g_csc_out) { std::fclose(g_csc_out); g_csc_out = nullptr; }
    g_csc_dump_id = 0;
}
void dump_csc_end(int) {
    if (g_csc_in) { std::fclose(g_csc_in); g_csc_in = nullptr; }
    if (g_csc_out) { std::fclose(g_csc_out); g_csc_out = nullptr; }
    std::fprintf(stderr, "[dbgipu] CSC dump #%d end\n", g_csc_dump_id);
    if (g_csc_dump_id == 30) {
        g_watch_lo = 0x613bc0; g_watch_hi = 0x613bc0 + 0x40000; g_watch_budget = 120;
        std::fprintf(stderr, "[dbgipu] enabling watch on frame buffer\n");
    }
    g_csc_dump_id = 0;
}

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
        u64 v = 0;
        const size_t byte = ipu.pos >> 3;
        for (size_t i = 0; i < 5; i++) v = (v << 8) | (byte + i < ipu.in.size() ? ipu.in[byte + i] : 0);
        return (u32)((v >> (40 - (ipu.pos & 7u) - n)) & (n == 32 ? 0xFFFFFFFFull : ((1ull << n) - 1)));
    }
    void skip(u32 n) {
        if (avail() < (s64)n) fill(n);
        if (avail() < (s64)n) { starved = true; return; }
        ipu.pos += n;
    }
    u32 get(u32 n) {
        const u32 v = peek(n);
        skip(n);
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
        const u8* scan = (ipu.ctrl & (1u << 20)) ? kAltScan : kZigzag;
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
        std::fill(mb, mb + 384, (s16)0);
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
        {
            static int dbg_bd = 0;
            if (dbg_bd < 6) {
                dbg_bd++;
                std::fprintf(stderr, "[dbgipu] BDEC cmd=%08x intra=%d field=%d cbp=%02x mb[0..15]:", cmd, (int)intra, (int)((cmd>>25)&1), cbp);
                for (int i = 0; i < 16; i++) std::fprintf(stderr, " %d", (int)mb[i]);
                std::fprintf(stderr, " | Y8:%d Y16:%d Cb:%d Cr:%d\n", (int)mb[0], (int)mb[128], (int)mb[256], (int)mb[320]);
            }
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
            case 2:
                value = vlc(t.motion);
                if (value && get(1)) value = -value;
                break;
            case 3: value = get(1) ? (get(1) ? -1 : 1) : 0; break;
        }
        if (starved) return rollback();
        const u32 len = (u32)(ipu.pos - start);
        ipu.cmd_data = bad ? 0u : ((u32)(u16)(s16)value | (len << 16));
        if (bad) ipu.ctrl |= 1u << 14;
        return true;
    }

    // ---- tables and colour conversion ----
    bool read_bytes(u8* dst, u32 n) {
        for (u32 i = 0; i < n; i++) dst[i] = (u8)get(8);
        return !starved;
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
        const int dump_idx = dump_csc_begin(mbc, s);
        while (ipu.st.count < mbc) {
            u8 raw[384];
            if (!read_bytes(raw, 384)) { dump_csc_abort(dump_idx); return rollback(); }
            if (dump_idx) dump_csc_mb(dump_idx, ipu.st.count, raw);
            const size_t out0 = s.ipu.out.size();
            emit_rgb(raw);
            if (dump_idx)
                dump_csc_out_mb(dump_idx, ipu.st.count, s.ipu.out.data() + out0, s.ipu.out.size() - out0);
            ipu.st.count++;
            commit();
        }
        if (dump_idx) dump_csc_end(dump_idx);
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
        const bool idec_cmd = (ipu.cmd >> 28) == 1;
        const u8 sign = idec_cmd && (ipu.cmd & (1u << 25)) ? 0x80 : 0;
        const int th0 = (int)(ipu.th & 0x1FFu), th1 = (int)((ipu.th >> 16) & 0x1FFu);
        u8 out[1024];
        for (int y = 0; y < 16; y++)
            for (int x = 0; x < 16; x++) {
                // The hardware's fixed-point BT.601 studio-swing conversion.
                const int yy = raw[y * 16 + x];
                const int cb = raw[256 + (y >> 1) * 8 + (x >> 1)] - 128;
                const int cr = raw[320 + (y >> 1) * 8 + (x >> 1)] - 128;
                const int lum = (0x95 * std::max(0, yy - 16)) >> 6;
                const int rcr = (0xcc * cr) >> 6;
                const int gcr = (-0x68 * cr) >> 6;
                const int gcb = (-0x32 * cb) >> 6;
                const int bcb = (0x102 * cb) >> 6;
                const int r = std::clamp((lum + rcr + 1) >> 1, 0, 255);
                const int g = std::clamp((lum + gcr + gcb + 1) >> 1, 0, 255);
                const int b = std::clamp((lum + bcb + 1) >> 1, 0, 255);
                u8* p = out + (y * 16 + x) * 4;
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
    {
        static int dbg_cnt[16] = {};
        static int dbg_tot = 0, dbg_last_log = 0;
        dbg_tot++;
        const int t = (int)(v >> 28);
        if (t == 2 || t == 1 || t == 7 || t == 8) {
            if (dbg_cnt[t] == 0 || (dbg_cnt[t] >= 4 && dbg_cnt[t] < 10)) {
                std::fprintf(stderr, "[dbgipu] #%d type=%x cmd=%08x ctrl=%08x in_qw=%u pos=%u out=%u n=%d\n",
                             dbg_tot, t, v, ipu.ctrl, (u32)(ipu.in.size() / 16), (u32)ipu.pos,
                             (u32)(ipu.out.size() - ipu.out_pos), dbg_cnt[t]);
                if (dbg_cnt[t] == 0 || dbg_cnt[t] == 4) {
                    const u32 avail = (u32)std::min<size_t>(ipu.in.size(), ipu.pos / 8 + 16);
                    std::fprintf(stderr, "[dbgipu]   bits:");
                    for (size_t i = ipu.pos / 8; i < avail && i < ipu.pos / 8 + 16; i++)
                        std::fprintf(stderr, " %02x", ipu.in[i]);
                    std::fprintf(stderr, "\n");
                }
            }
            dbg_cnt[t]++;
        }
        (void)dbg_last_log;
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
