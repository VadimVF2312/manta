// R5900 Multimedia (MMI) instructions. Shared by the interpreter and the
// translator's slow path. Semantics follow the EE Core Instruction Set Manual
// (including the documented multiply/divide quirks reproduced by PCSX2).
#include "cpu.h"
#include "../system.h"
#if defined(_MSC_VER)
#include <intrin.h>
#endif

namespace {

static inline u32 clz32(u32 v) {
#if defined(_MSC_VER)
    unsigned long idx;
    return _BitScanReverse(&idx, v) ? (31u - (u32)idx) : 32u;
#else
    return v ? (u32)__builtin_clz(v) : 32u;
#endif
}

union R128 {
    u64 d[2];
    s64 sd[2];
    u32 w[4];
    s32 sw[4];
    u16 h[8];
    s16 sh[8];
    u8 b[16];
    s8 sb[16];
};

static inline R128 load(const EeCpu& c, u32 r) {
    R128 v;
    v.d[0] = c.gpr[r][0];
    v.d[1] = c.gpr[r][1];
    return v;
}
static inline void store(EeCpu& c, u32 r, const R128& v) {
    if (!r) return;
    c.gpr[r][0] = v.d[0];
    c.gpr[r][1] = v.d[1];
}

// LO/HI are 128-bit: the 64-bit halves lo[0]/hi[0] hold the classic (low) LO/HI
// and lo[1]/hi[1] the LO1/HI1 pair. Viewed as 128 bits: words [w0 w1 | w2 w3].
static inline R128 get_lo(const EeCpu& c) { R128 v; v.d[0] = c.lo[0]; v.d[1] = c.lo[1]; return v; }
static inline R128 get_hi(const EeCpu& c) { R128 v; v.d[0] = c.hi[0]; v.d[1] = c.hi[1]; return v; }
static inline void set_lo(EeCpu& c, const R128& v) { c.lo[0] = v.d[0]; c.lo[1] = v.d[1]; }
static inline void set_hi(EeCpu& c, const R128& v) { c.hi[0] = v.d[0]; c.hi[1] = v.d[1]; }

static inline u64 sx32(u32 v) { return (u64)(s64)(s32)v; }
static inline u32 mul_h(s16 a, s16 b) { return (u32)((s32)a * (s32)b); }  // s16*s16 always fits s32

// ---------------------------------------------------------------- MMI0 / MMI1
static R128 mmi_arith(const EeCpu& c, u32 insn, u32 sub, bool mmi1) {
    u32 rs = EE_RS(insn), rt = EE_RT(insn);
    R128 s = load(c, rs), t = load(c, rt);
    R128 r{};

    if (!mmi1) {  // MMI0
        switch (sub) {
            case 0:  // PADDW
                for (int i = 0; i < 4; i++) r.w[i] = s.w[i] + t.w[i];
                break;
            case 1:  // PSUBW
                for (int i = 0; i < 4; i++) r.w[i] = s.w[i] - t.w[i];
                break;
            case 2:  // PCGTW
                for (int i = 0; i < 4; i++) r.w[i] = s.sw[i] > t.sw[i] ? 0xFFFFFFFFu : 0;
                break;
            case 3:  // PMAXW
                for (int i = 0; i < 4; i++) r.w[i] = s.sw[i] > t.sw[i] ? s.w[i] : t.w[i];
                break;
            case 4:  // PADDH
                for (int i = 0; i < 8; i++) r.h[i] = (u16)(s.h[i] + t.h[i]);
                break;
            case 5:  // PSUBH
                for (int i = 0; i < 8; i++) r.h[i] = (u16)(s.h[i] - t.h[i]);
                break;
            case 6:  // PCGTH
                for (int i = 0; i < 8; i++) r.h[i] = s.sh[i] > t.sh[i] ? 0xFFFF : 0;
                break;
            case 7:  // PMAXH
                for (int i = 0; i < 8; i++) r.h[i] = s.sh[i] > t.sh[i] ? s.h[i] : t.h[i];
                break;
            case 8:  // PADDB
                for (int i = 0; i < 16; i++) r.b[i] = (u8)(s.b[i] + t.b[i]);
                break;
            case 9:  // PSUBB
                for (int i = 0; i < 16; i++) r.b[i] = (u8)(s.b[i] - t.b[i]);
                break;
            case 10:  // PCGTB
                for (int i = 0; i < 16; i++) r.b[i] = s.sb[i] > t.sb[i] ? 0xFF : 0;
                break;
            case 16:  // PADDSW
                for (int i = 0; i < 4; i++) {
                    s64 v = (s64)s.sw[i] + (s64)t.sw[i];
                    if (v > 0x7FFFFFFFLL) r.sw[i] = 0x7FFFFFFF;
                    else if (v < -0x80000000LL) r.sw[i] = (s32)0x80000000u;
                    else r.sw[i] = (s32)v;
                }
                break;
            case 17:  // PSUBSW
                for (int i = 0; i < 4; i++) {
                    s64 v = (s64)s.sw[i] - (s64)t.sw[i];
                    if (v >= 0x7FFFFFFFLL) r.sw[i] = 0x7FFFFFFF;
                    else if (v < -0x80000000LL) r.sw[i] = (s32)0x80000000u;
                    else r.sw[i] = (s32)v;
                }
                break;
            case 18:  // PEXTLW
                r.w[0] = t.w[0]; r.w[1] = s.w[0]; r.w[2] = t.w[1]; r.w[3] = s.w[1];
                break;
            case 19:  // PPACW
                r.w[0] = t.w[0]; r.w[1] = t.w[2]; r.w[2] = s.w[0]; r.w[3] = s.w[2];
                break;
            case 20:  // PADDSH
                for (int i = 0; i < 8; i++) {
                    s32 v = (s32)s.sh[i] + (s32)t.sh[i];
                    if (v > 0x7FFF) r.h[i] = 0x7FFF;
                    else if (v < -0x8000) r.h[i] = 0x8000;
                    else r.h[i] = (u16)(s16)v;
                }
                break;
            case 21:  // PSUBSH
                for (int i = 0; i < 8; i++) {
                    s32 v = (s32)s.sh[i] - (s32)t.sh[i];
                    if (v >= 0x7FFF) r.h[i] = 0x7FFF;
                    else if (v < -0x8000) r.h[i] = 0x8000;
                    else r.h[i] = (u16)(s16)v;
                }
                break;
            case 22:  // PEXTLH
                for (int i = 0; i < 4; i++) { r.h[i * 2] = t.h[i]; r.h[i * 2 + 1] = s.h[i]; }
                break;
            case 23:  // PPACH
                r.h[0] = t.h[0]; r.h[1] = t.h[2]; r.h[2] = t.h[4]; r.h[3] = t.h[6];
                r.h[4] = s.h[0]; r.h[5] = s.h[2]; r.h[6] = s.h[4]; r.h[7] = s.h[6];
                break;
            case 24:  // PADDSB
                for (int i = 0; i < 16; i++) {
                    s16 v = (s16)((s16)s.sb[i] + (s16)t.sb[i]);
                    if (v > 0x7F) r.b[i] = 0x7F;
                    else if (v < -128) r.b[i] = 0x80;
                    else r.b[i] = (u8)(s8)v;
                }
                break;
            case 25:  // PSUBSB
                for (int i = 0; i < 16; i++) {
                    s16 v = (s16)((s16)s.sb[i] - (s16)t.sb[i]);
                    if (v >= 0x7F) r.b[i] = 0x7F;
                    else if (v < -128) r.b[i] = 0x80;
                    else r.b[i] = (u8)(s8)v;
                }
                break;
            case 26:  // PEXTLB
                for (int i = 0; i < 8; i++) { r.b[i * 2] = t.b[i]; r.b[i * 2 + 1] = s.b[i]; }
                break;
            case 27:  // PPACB
                for (int i = 0; i < 8; i++) r.b[i] = t.b[i * 2];
                for (int i = 0; i < 8; i++) r.b[8 + i] = s.b[i * 2];
                break;
            case 30:  // PEXT5
                for (int i = 0; i < 4; i++)
                    r.w[i] = ((t.w[i] & 0x1Fu) << 3) | ((t.w[i] & 0x3E0u) << 6) |
                             ((t.w[i] & 0x7C00u) << 9) | ((t.w[i] & 0x8000u) << 16);
                break;
            case 31:  // PPAC5
                for (int i = 0; i < 4; i++)
                    r.w[i] = ((t.w[i] >> 3) & 0x1Fu) | ((t.w[i] >> 6) & 0x3E0u) |
                             ((t.w[i] >> 9) & 0x7C00u) | ((t.w[i] >> 16) & 0x8000u);
                break;
            default: break;
        }
    } else {  // MMI1
        switch (sub) {
            case 1:  // PABSW
                for (int i = 0; i < 4; i++) {
                    s32 v = t.sw[i];
                    r.sw[i] = (t.w[i] == 0x80000000u) ? 0x7FFFFFFF : (v < 0 ? -v : v);
                }
                break;
            case 2:  // PCEQW
                for (int i = 0; i < 4; i++) r.w[i] = s.w[i] == t.w[i] ? 0xFFFFFFFFu : 0;
                break;
            case 3:  // PMINW
                for (int i = 0; i < 4; i++) r.w[i] = s.sw[i] < t.sw[i] ? s.w[i] : t.w[i];
                break;
            case 4:  // PADSBH
                for (int i = 0; i < 4; i++) r.h[i] = (u16)(s.h[i] - t.h[i]);
                for (int i = 4; i < 8; i++) r.h[i] = (u16)(s.h[i] + t.h[i]);
                break;
            case 5:  // PABSH
                for (int i = 0; i < 8; i++) {
                    s32 v = t.sh[i];
                    r.sh[i] = (t.h[i] == 0x8000u) ? 0x7FFF : (s16)(v < 0 ? -v : v);
                }
                break;
            case 6:  // PCEQH
                for (int i = 0; i < 8; i++) r.h[i] = s.h[i] == t.h[i] ? 0xFFFF : 0;
                break;
            case 7:  // PMINH
                for (int i = 0; i < 8; i++) r.h[i] = s.sh[i] < t.sh[i] ? s.h[i] : t.h[i];
                break;
            case 10:  // PCEQB
                for (int i = 0; i < 16; i++) r.b[i] = s.b[i] == t.b[i] ? 0xFF : 0;
                break;
            case 16:  // PADDUW
                for (int i = 0; i < 4; i++) {
                    u64 v = (u64)s.w[i] + (u64)t.w[i];
                    r.w[i] = v > 0xFFFFFFFFull ? 0xFFFFFFFFu : (u32)v;
                }
                break;
            case 17:  // PSUBUW
                for (int i = 0; i < 4; i++) {
                    s64 v = (s64)(u64)s.w[i] - (s64)(u64)t.w[i];
                    r.w[i] = v <= 0 ? 0 : (u32)v;
                }
                break;
            case 18:  // PEXTUW
                r.w[0] = t.w[2]; r.w[1] = s.w[2]; r.w[2] = t.w[3]; r.w[3] = s.w[3];
                break;
            case 20:  // PADDUH
                for (int i = 0; i < 8; i++) {
                    u32 v = (u32)s.h[i] + (u32)t.h[i];
                    r.h[i] = v > 0xFFFF ? 0xFFFF : (u16)v;
                }
                break;
            case 21:  // PSUBUH
                for (int i = 0; i < 8; i++) {
                    s32 v = (s32)s.h[i] - (s32)t.h[i];
                    r.h[i] = v <= 0 ? 0 : (u16)v;
                }
                break;
            case 22:  // PEXTUH
                for (int i = 0; i < 4; i++) { r.h[i * 2] = t.h[i + 4]; r.h[i * 2 + 1] = s.h[i + 4]; }
                break;
            case 24:  // PADDUB
                for (int i = 0; i < 16; i++) {
                    u32 v = (u32)s.b[i] + (u32)t.b[i];
                    r.b[i] = v > 0xFF ? 0xFF : (u8)v;
                }
                break;
            case 25:  // PSUBUB
                for (int i = 0; i < 16; i++) {
                    s32 v = (s32)s.b[i] - (s32)t.b[i];
                    r.b[i] = v <= 0 ? 0 : (u8)v;
                }
                break;
            case 26:  // PEXTUB
                for (int i = 0; i < 8; i++) { r.b[i * 2] = t.b[i + 8]; r.b[i * 2 + 1] = s.b[i + 8]; }
                break;
            case 27: {  // QFSRV
                u32 amt = c.sa << 3;
                if (amt == 0) {
                    r = t;
                } else if (amt < 64) {
                    r.d[0] = (t.d[0] >> amt) | (t.d[1] << (64 - amt));
                    r.d[1] = (t.d[1] >> amt) | (s.d[0] << (64 - amt));
                } else {
                    u32 sh = amt - 64;
                    r.d[0] = t.d[1] >> sh;
                    r.d[1] = s.d[0] >> sh;
                    if (amt != 64) {
                        r.d[0] |= s.d[0] << (128 - amt);
                        r.d[1] |= s.d[1] << (128 - amt);
                    }
                }
                break;
            }
            default: break;
        }
    }
    return r;
}

// ---------------------------------------------------------------- MMI2 / MMI3
static void mmi_muldiv(EeCpu& c, u32 insn, u32 sub, bool mmi3) {
    u32 rs = EE_RS(insn), rt = EE_RT(insn), rd = EE_RD(insn);
    R128 s = load(c, rs), t = load(c, rt);
    R128 lo = get_lo(c), hi = get_hi(c);
    R128 out{};
    bool write_out = false;

    if (!mmi3) {  // MMI2
        switch (sub) {
            case 0:  // PMADDW
                for (int dd = 0; dd < 2; dd++) {
                    int ss = dd * 2;
                    s64 temp = (s64)s.sw[ss] * (s64)t.sw[ss];
                    s64 temp2 = temp + (s64)((u64)(s64)hi.sw[ss] << 32);
                    if (ss == 0) {
                        if (((t.sw[0] & 0x7FFFFFFF) == 0 || (t.sw[0] & 0x7FFFFFFF) == 0x7FFFFFFF) && s.sw[0] != t.sw[0])
                            temp2 += 0x70000000;
                    }
                    s64 q = temp2 / 4294967295LL;
                    lo.sd[dd] = (s64)sext32to64(lo.w[ss] + (u32)temp);
                    hi.sd[dd] = (s64)sext32to64((u32)q);
                    out.w[dd * 2] = (u32)lo.d[dd];
                    out.w[dd * 2 + 1] = (u32)hi.d[dd];
                }
                write_out = true;
                break;
            case 1:  // PMSUBW
                for (int dd = 0; dd < 2; dd++) {
                    int ss = dd * 2;
                    s64 temp = (s64)s.sw[ss] * (s64)t.sw[ss];
                    s64 temp2 = (s64)((u64)(s64)hi.sw[ss] << 32) - temp;
                    s64 q = temp2 / 4294967295LL;
                    lo.sd[dd] = (s64)sext32to64(lo.w[ss] - (u32)temp);
                    hi.sd[dd] = (s64)sext32to64((u32)q);
                    out.w[dd * 2] = (u32)lo.d[dd];
                    out.w[dd * 2 + 1] = (u32)hi.d[dd];
                }
                write_out = true;
                break;
            case 2:  // PSLLVW
                for (int dd = 0; dd < 2; dd++) {
                    u32 v = t.w[dd * 2] << (s.w[dd * 2] & 31);
                    out.d[dd] = sext32to64(v);
                }
                write_out = true;
                break;
            case 3:  // PSRLVW
                for (int dd = 0; dd < 2; dd++) {
                    u32 v = t.w[dd * 2] >> (s.w[dd * 2] & 31);
                    out.d[dd] = sext32to64(v);
                }
                write_out = true;
                break;
            case 8:  // PMFHI
                if (rd) { c.gpr[rd][0] = hi.d[0]; c.gpr[rd][1] = hi.d[1]; }
                return;
            case 9:  // PMFLO
                if (rd) { c.gpr[rd][0] = lo.d[0]; c.gpr[rd][1] = lo.d[1]; }
                return;
            case 10:  // PINTH
                out.h[0] = t.h[0]; out.h[1] = s.h[4]; out.h[2] = t.h[1]; out.h[3] = s.h[5];
                out.h[4] = t.h[2]; out.h[5] = s.h[6]; out.h[6] = t.h[3]; out.h[7] = s.h[7];
                write_out = true;
                break;
            case 12:  // PMULTW
                for (int dd = 0; dd < 2; dd++) {
                    int ss = dd * 2;
                    s64 p = (s64)s.sw[ss] * (s64)t.sw[ss];
                    lo.sd[dd] = (s64)sext32to64((u32)p);
                    hi.sd[dd] = (s64)sext32to64((u32)((u64)p >> 32));
                    out.sd[dd] = p;
                }
                write_out = true;
                break;
            case 13:  // PDIVW
                for (int dd = 0; dd < 2; dd++) {
                    int ss = dd * 2;
                    u32 a = s.w[ss], b = t.w[ss];
                    if (a == 0x80000000u && b == 0xFFFFFFFFu) {
                        lo.sd[dd] = sx32(0x80000000u);
                        hi.sd[dd] = 0;
                    } else if ((s32)b != 0) {
                        lo.sd[dd] = sx32((u32)((s32)a / (s32)b));
                        hi.sd[dd] = sx32((u32)((s32)a % (s32)b));
                    } else {
                        lo.sd[dd] = (s32)a < 0 ? 1 : -1;
                        hi.sd[dd] = sx32(a);
                    }
                }
                break;
            case 14:  // PCPYLD
                out.d[1] = s.d[0];
                out.d[0] = t.d[0];
                write_out = true;
                break;
            case 16:  // PMADDH
                lo.w[0] += mul_h(s.sh[0], t.sh[0]);
                lo.w[1] += mul_h(s.sh[1], t.sh[1]);
                hi.w[0] += mul_h(s.sh[2], t.sh[2]);
                hi.w[1] += mul_h(s.sh[3], t.sh[3]);
                lo.w[2] += mul_h(s.sh[4], t.sh[4]);
                lo.w[3] += mul_h(s.sh[5], t.sh[5]);
                hi.w[2] += mul_h(s.sh[6], t.sh[6]);
                hi.w[3] += mul_h(s.sh[7], t.sh[7]);
                out.w[0] = lo.w[0]; out.w[1] = hi.w[0]; out.w[2] = lo.w[2]; out.w[3] = hi.w[2];
                write_out = true;
                break;
            case 17:  // PHMADH
                // n=0 -> LO.w[0..1], n=2 -> HI.w[0..1], n=4 -> LO.w[2..3], n=6 -> HI.w[2..3]
                for (int k = 0; k < 4; k++) {
                    int n = k * 2;
                    u32 first = mul_h(s.sh[n + 1], t.sh[n + 1]);
                    u32 total = first + mul_h(s.sh[n], t.sh[n]);
                    R128& dst = (k & 1) ? hi : lo;
                    int wb = (k >> 1) * 2;
                    dst.w[wb] = total;
                    dst.w[wb + 1] = first;
                }
                out.w[0] = lo.w[0]; out.w[1] = hi.w[0]; out.w[2] = lo.w[2]; out.w[3] = hi.w[2];
                write_out = true;
                break;
            case 18:  // PAND
                for (int i = 0; i < 2; i++) out.d[i] = s.d[i] & t.d[i];
                write_out = true;
                break;
            case 19:  // PXOR
                for (int i = 0; i < 2; i++) out.d[i] = s.d[i] ^ t.d[i];
                write_out = true;
                break;
            case 20:  // PMSUBH
                lo.w[0] -= mul_h(s.sh[0], t.sh[0]);
                lo.w[1] -= mul_h(s.sh[1], t.sh[1]);
                hi.w[0] -= mul_h(s.sh[2], t.sh[2]);
                hi.w[1] -= mul_h(s.sh[3], t.sh[3]);
                lo.w[2] -= mul_h(s.sh[4], t.sh[4]);
                lo.w[3] -= mul_h(s.sh[5], t.sh[5]);
                hi.w[2] -= mul_h(s.sh[6], t.sh[6]);
                hi.w[3] -= mul_h(s.sh[7], t.sh[7]);
                out.w[0] = lo.w[0]; out.w[1] = hi.w[0]; out.w[2] = lo.w[2]; out.w[3] = hi.w[2];
                write_out = true;
                break;
            case 21:  // PHMSBH
                for (int k = 0; k < 4; k++) {
                    int n = k * 2;
                    u32 first = mul_h(s.sh[n + 1], t.sh[n + 1]);
                    u32 diff = first - mul_h(s.sh[n], t.sh[n]);
                    R128& dst = (k & 1) ? hi : lo;
                    int wb = (k >> 1) * 2;
                    dst.w[wb] = diff;
                    dst.w[wb + 1] = ~first;
                }
                out.w[0] = lo.w[0]; out.w[1] = hi.w[0]; out.w[2] = lo.w[2]; out.w[3] = hi.w[2];
                write_out = true;
                break;
            case 26:  // PEXEH
                out.h[0] = t.h[2]; out.h[1] = t.h[1]; out.h[2] = t.h[0]; out.h[3] = t.h[3];
                out.h[4] = t.h[6]; out.h[5] = t.h[5]; out.h[6] = t.h[4]; out.h[7] = t.h[7];
                write_out = true;
                break;
            case 27:  // PREVH
                out.h[0] = t.h[3]; out.h[1] = t.h[2]; out.h[2] = t.h[1]; out.h[3] = t.h[0];
                out.h[4] = t.h[7]; out.h[5] = t.h[6]; out.h[6] = t.h[5]; out.h[7] = t.h[4];
                write_out = true;
                break;
            case 28:  // PMULTH
                lo.w[0] = mul_h(s.sh[0], t.sh[0]);
                lo.w[1] = mul_h(s.sh[1], t.sh[1]);
                hi.w[0] = mul_h(s.sh[2], t.sh[2]);
                hi.w[1] = mul_h(s.sh[3], t.sh[3]);
                lo.w[2] = mul_h(s.sh[4], t.sh[4]);
                lo.w[3] = mul_h(s.sh[5], t.sh[5]);
                hi.w[2] = mul_h(s.sh[6], t.sh[6]);
                hi.w[3] = mul_h(s.sh[7], t.sh[7]);
                out.w[0] = lo.w[0]; out.w[1] = hi.w[0]; out.w[2] = lo.w[2]; out.w[3] = hi.w[2];
                write_out = true;
                break;
            case 29:  // PDIVBW
                for (int i = 0; i < 4; i++) {
                    s32 a = s.sw[i];
                    s16 b = t.sh[0];
                    if (s.w[i] == 0x80000000u && t.h[0] == 0xFFFFu) {
                        lo.sw[i] = (s32)0x80000000u;
                        hi.sw[i] = 0;
                    } else if (b != 0) {
                        lo.sw[i] = a / b;
                        hi.sw[i] = a % b;
                    } else {
                        lo.sw[i] = a < 0 ? 1 : -1;
                        hi.sw[i] = a;
                    }
                }
                break;
            case 30:  // PEXEW
                out.w[0] = t.w[2]; out.w[1] = t.w[1]; out.w[2] = t.w[0]; out.w[3] = t.w[3];
                write_out = true;
                break;
            case 31:  // PROT3W
                out.w[0] = t.w[1]; out.w[1] = t.w[2]; out.w[2] = t.w[0]; out.w[3] = t.w[3];
                write_out = true;
                break;
            default: break;
        }
    } else {  // MMI3
        switch (sub) {
            case 0:  // PMADDUW
                for (int dd = 0; dd < 2; dd++) {
                    int ss = dd * 2;
                    u64 acc = (u64)lo.w[ss] | ((u64)hi.w[ss] << 32);
                    u64 tempu = acc + (u64)s.w[ss] * (u64)t.w[ss];
                    lo.sd[dd] = (s64)sext32to64((u32)tempu);
                    hi.sd[dd] = (s64)sext32to64((u32)(tempu >> 32));
                    out.d[dd] = tempu;
                }
                write_out = true;
                break;
            case 3:  // PSRAVW
                for (int dd = 0; dd < 2; dd++) {
                    s32 v = t.sw[dd * 2] >> (s.w[dd * 2] & 31);
                    out.sd[dd] = (s64)v;
                }
                write_out = true;
                break;
            case 8:  // PMTHI
                hi = s;
                set_hi(c, hi);
                return;
            case 9:  // PMTLO
                lo = s;
                set_lo(c, lo);
                return;
            case 10:  // PINTEH
                out.h[0] = t.h[0]; out.h[1] = s.h[0]; out.h[2] = t.h[2]; out.h[3] = s.h[2];
                out.h[4] = t.h[4]; out.h[5] = s.h[4]; out.h[6] = t.h[6]; out.h[7] = s.h[6];
                write_out = true;
                break;
            case 12:  // PMULTUW
                for (int dd = 0; dd < 2; dd++) {
                    int ss = dd * 2;
                    u64 p = (u64)s.w[ss] * (u64)t.w[ss];
                    lo.sd[dd] = (s64)sext32to64((u32)p);
                    hi.sd[dd] = (s64)sext32to64((u32)(p >> 32));
                    out.d[dd] = p;
                }
                write_out = true;
                break;
            case 13:  // PDIVUW
                for (int dd = 0; dd < 2; dd++) {
                    int ss = dd * 2;
                    u32 a = s.w[ss], b = t.w[ss];
                    if (b != 0) {
                        lo.sd[dd] = sx32(a / b);
                        hi.sd[dd] = sx32(a % b);
                    } else {
                        lo.sd[dd] = -1;
                        hi.sd[dd] = sx32(a);
                    }
                }
                break;
            case 14:  // PCPYUD
                out.d[0] = s.d[1];
                out.d[1] = t.d[1];
                write_out = true;
                break;
            case 18:  // POR
                for (int i = 0; i < 2; i++) out.d[i] = s.d[i] | t.d[i];
                write_out = true;
                break;
            case 19:  // PNOR
                for (int i = 0; i < 2; i++) out.d[i] = ~(s.d[i] | t.d[i]);
                write_out = true;
                break;
            case 26:  // PEXCH
                out.h[0] = t.h[0]; out.h[1] = t.h[2]; out.h[2] = t.h[1]; out.h[3] = t.h[3];
                out.h[4] = t.h[4]; out.h[5] = t.h[6]; out.h[6] = t.h[5]; out.h[7] = t.h[7];
                write_out = true;
                break;
            case 27:  // PCPYH
                out.h[0] = out.h[1] = out.h[2] = out.h[3] = t.h[0];
                out.h[4] = out.h[5] = out.h[6] = out.h[7] = t.h[4];
                write_out = true;
                break;
            case 30:  // PEXCW
                out.w[0] = t.w[0]; out.w[1] = t.w[2]; out.w[2] = t.w[1]; out.w[3] = t.w[3];
                write_out = true;
                break;
            default: break;
        }
    }

    if (write_out) {
        set_lo(c, lo);
        set_hi(c, hi);
        store(c, rd, out);
    } else {
        set_lo(c, lo);
        set_hi(c, hi);
    }
}

// ---------------------------------------------------------------- SPECIAL2 misc
static void mmi_misc(EeCpu& c, u32 insn, u32 fn) {
    u32 rs = EE_RS(insn), rt = EE_RT(insn), rd = EE_RD(insn), sa = EE_SA(insn);
    R128 s = load(c, rs), t = load(c, rt);
    switch (fn) {
        case 0x00: {  // MADD
            u64 accu = (u64)(u32)c.lo[0] | ((u64)(u32)c.hi[0] << 32);
            s64 temp = (s64)accu + (s64)(s32)gpr32(c, rs) * (s64)(s32)gpr32(c, rt);
            c.lo[0] = sext32to64((u32)temp);
            c.hi[0] = sext32to64((u32)((u64)temp >> 32));
            if (rd) c.gpr[rd][0] = c.lo[0];
            break;
        }
        case 0x01: {  // MADDU
            u64 accu = (u64)(u32)c.lo[0] | ((u64)(u32)c.hi[0] << 32);
            u64 temp = accu + (u64)gpr32(c, rs) * (u64)gpr32(c, rt);
            c.lo[0] = sext32to64((u32)temp);
            c.hi[0] = sext32to64((u32)(temp >> 32));
            if (rd) c.gpr[rd][0] = c.lo[0];
            break;
        }
        case 0x04: {  // PLZCW: words 0 and 1 of rs -> words 0 and 1 of rd; upper 64 bits of rd untouched
            if (!rd) break;
            u32 res[2];
            for (int i = 0; i < 2; i++) {
                u32 v = s.w[i];
                u32 mag = (v & 0x80000000u) ? ~v : v;
                res[i] = clz32(mag) - 1;  // leading bits equal to the sign bit, not counting it
            }
            c.gpr[rd][0] = (u64)res[0] | ((u64)res[1] << 32);
            break;
        }
        case 0x10: if (rd) c.gpr[rd][0] = c.hi[1]; break;  // MFHI1
        case 0x11: c.hi[1] = gpr64(c, rs); break;          // MTHI1
        case 0x12: if (rd) c.gpr[rd][0] = c.lo[1]; break;  // MFLO1
        case 0x13: c.lo[1] = gpr64(c, rs); break;          // MTLO1
        case 0x18: {  // MULT1
            s64 p = (s64)(s32)gpr32(c, rs) * (s64)(s32)gpr32(c, rt);
            c.lo[1] = sext32to64((u32)p);
            c.hi[1] = sext32to64((u32)((u64)p >> 32));
            if (rd) c.gpr[rd][0] = c.lo[1];
            break;
        }
        case 0x19: {  // MULTU1
            u64 p = (u64)gpr32(c, rs) * (u64)gpr32(c, rt);
            c.lo[1] = sext32to64((u32)p);
            c.hi[1] = sext32to64((u32)(p >> 32));
            if (rd) c.gpr[rd][0] = c.lo[1];
            break;
        }
        case 0x1A: {  // DIV1
            u32 a = gpr32(c, rs), b = gpr32(c, rt);
            if (a == 0x80000000u && b == 0xFFFFFFFFu) {
                c.lo[1] = sext32to64(0x80000000u); c.hi[1] = 0;
            } else if ((s32)b != 0) {
                c.lo[1] = sext32to64((u32)((s32)a / (s32)b));
                c.hi[1] = sext32to64((u32)((s32)a % (s32)b));
            } else {
                c.lo[1] = (s32)a < 0 ? 1 : (u64)-1;
                c.hi[1] = sext32to64(a);
            }
            break;
        }
        case 0x1B: {  // DIVU1
            u32 a = gpr32(c, rs), b = gpr32(c, rt);
            if (b != 0) {
                c.lo[1] = sext32to64(a / b);
                c.hi[1] = sext32to64(a % b);
            } else {
                c.lo[1] = (u64)-1;
                c.hi[1] = sext32to64(a);
            }
            break;
        }
        case 0x20: {  // MADD1
            u64 accu = (u64)(u32)c.lo[1] | ((u64)(u32)c.hi[1] << 32);
            s64 temp = (s64)accu + (s64)(s32)gpr32(c, rs) * (s64)(s32)gpr32(c, rt);
            c.lo[1] = sext32to64((u32)temp);
            c.hi[1] = sext32to64((u32)((u64)temp >> 32));
            if (rd) c.gpr[rd][0] = c.lo[1];
            break;
        }
        case 0x21: {  // MADDU1
            u64 accu = (u64)(u32)c.lo[1] | ((u64)(u32)c.hi[1] << 32);
            u64 temp = accu + (u64)gpr32(c, rs) * (u64)gpr32(c, rt);
            c.lo[1] = sext32to64((u32)temp);
            c.hi[1] = sext32to64((u32)(temp >> 32));
            if (rd) c.gpr[rd][0] = c.lo[1];
            break;
        }
        case 0x30: {  // PMFHL
            if (!rd) break;
            R128 lo = get_lo(c), hi = get_hi(c), out{};
            switch (sa) {
                case 0:  // LW
                    out.w[0] = lo.w[0]; out.w[1] = hi.w[0]; out.w[2] = lo.w[2]; out.w[3] = hi.w[2];
                    break;
                case 1:  // UW
                    out.w[0] = lo.w[1]; out.w[1] = hi.w[1]; out.w[2] = lo.w[3]; out.w[3] = hi.w[3];
                    break;
                case 2:  // SLW: 64-bit -> saturating 32-bit, sign-extended into 64-bit lanes
                    for (int dd = 0; dd < 2; dd++) {
                        u32 lw = lo.w[dd * 2], hw = hi.w[dd * 2];
                        s64 v = (s64)(((u64)hw << 32) | (u64)lw);
                        if (v >= 0x7FFFFFFFLL) out.d[dd] = 0x7FFFFFFFULL;
                        else if (v <= -0x80000000LL) out.d[dd] = 0xFFFFFFFF80000000ULL;
                        else out.d[dd] = sext32to64(lw);
                    }
                    break;
                case 3:  // LH
                    out.h[0] = lo.h[0]; out.h[1] = lo.h[2]; out.h[2] = hi.h[0]; out.h[3] = hi.h[2];
                    out.h[4] = lo.h[4]; out.h[5] = lo.h[6]; out.h[6] = hi.h[4]; out.h[7] = hi.h[6];
                    break;
                case 4: {  // SH
                    u32 vals[8] = {lo.w[0], lo.w[1], hi.w[0], hi.w[1], lo.w[2], lo.w[3], hi.w[2], hi.w[3]};
                    for (int i = 0; i < 8; i++) {
                        s32 v = (s32)vals[i];
                        out.h[i] = v > 0x7FFF ? 0x7FFF : (v < -0x8000 ? 0x8000 : (u16)v);
                    }
                    break;
                }
                default: break;
            }
            store(c, rd, out);
            break;
        }
        case 0x31:  // PMTHL
            if (sa == 0) {
                R128 lo = get_lo(c), hi = get_hi(c);
                lo.w[0] = s.w[0]; hi.w[0] = s.w[1]; lo.w[2] = s.w[2]; hi.w[2] = s.w[3];
                set_lo(c, lo); set_hi(c, hi);
            }
            break;
        case 0x34: {  // PSLLH
            R128 out{};
            for (int i = 0; i < 8; i++) out.h[i] = (u16)(t.h[i] << (sa & 15));
            store(c, rd, out);
            break;
        }
        case 0x36: {  // PSRLH
            R128 out{};
            for (int i = 0; i < 8; i++) out.h[i] = (u16)(t.h[i] >> (sa & 15));
            store(c, rd, out);
            break;
        }
        case 0x37: {  // PSRAH
            R128 out{};
            for (int i = 0; i < 8; i++) out.sh[i] = (s16)(t.sh[i] >> (sa & 15));
            store(c, rd, out);
            break;
        }
        case 0x3C: {  // PSLLW
            R128 out{};
            for (int i = 0; i < 4; i++) out.w[i] = t.w[i] << sa;
            store(c, rd, out);
            break;
        }
        case 0x3E: {  // PSRLW
            R128 out{};
            for (int i = 0; i < 4; i++) out.w[i] = t.w[i] >> sa;
            store(c, rd, out);
            break;
        }
        case 0x3F: {  // PSRAW
            R128 out{};
            for (int i = 0; i < 4; i++) out.sw[i] = t.sw[i] >> sa;
            store(c, rd, out);
            break;
        }
        default:
            c.sys->logf("[ee] unknown MMI funct %02x (%08x) at %08x\n", fn, insn, c.pc);
            break;
    }
}

}  // namespace

void ee_mmi(EeCpu& c, u32 insn) {
    u32 fn = EE_FN(insn);
    switch (fn) {
        case 0x08:  // MMI0
            store(c, EE_RD(insn), mmi_arith(c, insn, (insn >> 6) & 31, false));
            break;
        case 0x09:  // MMI2
            mmi_muldiv(c, insn, (insn >> 6) & 31, false);
            break;
        case 0x28:  // MMI1
            store(c, EE_RD(insn), mmi_arith(c, insn, (insn >> 6) & 31, true));
            break;
        case 0x29:  // MMI3
            mmi_muldiv(c, insn, (insn >> 6) & 31, true);
            break;
        default:
            mmi_misc(c, insn, fn);
            break;
    }
}
