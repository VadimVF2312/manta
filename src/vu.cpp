// Vector Unit (VU0 / VU1) micro-mode interpreter.
//
// Clean-room implementation written from the publicly documented PS2 VU
// behaviour (ps2tek, Sony/ps2dev documentation). A micro instruction is a
// 64-bit little-endian doubleword: the low 32 bits are the lower instruction
// (integer/load-store/branch/FDIV/EFU), the high 32 bits are the upper
// instruction (FMAC / float arithmetic). One doubleword executes per cycle
// (upper and lower together). The I/E/M/D/T control bits live in the upper
// word.
//
// Execution model: synchronous. A program started through VCALLMS / CTC2 /
// VIF MSCAL runs until its E-bit delay slot (or a D/T break), with a cycle
// guard against runaway code. The pipeline is modelled as far as programs can
// observe it: both halves of a pair read their registers before either writes,
// FMAC flags appear four cycles late, Q and P change only when FDIV/EFU finish,
// and reading a pending VF/VI register stalls. XGKICK transfers its packet at
// once. Special registers (flags, Q, P, R, I) are
// stored in the Vu struct directly, shared with the COP2 macro-mode code.
//
// Memory layout:
//   VU0: code 4 KB (512 instructions), data 4 KB
//   VU1: code 16 KB (2048 instructions), data 16 KB
#include "ee/cpu.h"
#include "system.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace {

static inline f32 f_of(u32 b) { f32 f; memcpy(&f, &b, 4); return f; }
static inline u32 b_of(f32 f) { u32 b; memcpy(&b, &f, 4); return b; }

// VU operand / result clamp: denormals become signed zero, infinities and
// NaNs become +-Fmax (matching the VU "overflow" behaviour).
static inline u32 vud_bits(u32 b) {
    u32 e = b & 0x7F800000u;
    if (e == 0) return b & 0x80000000u;
    if (e == 0x7F800000u) return (b & 0x80000000u) | 0x7F7FFFFFu;
    return b;
}
static inline f32 fu(u32 b) { return f_of(vud_bits(b)); }

// --- flags ------------------------------------------------------------------
// mac flag nibble layout: bit0 = zero, bit1 = sign, bit2 = underflow,
// bit3 = overflow, per lane (lane shift: x=3, y=2, z=1, w=0).
static inline u32 mac_upd(Vu& v, int shift, f32 f) {
    u32 b = b_of(f);
    u32 exp = (b >> 23) & 0xFF;
    u32 s = b & 0x80000000u;
    if (s) v.mac |= 0x0010u << shift; else v.mac &= ~(0x0010u << shift);
    if (f == 0.0f) {
        v.mac = (v.mac & ~(0x1100u << shift)) | (0x0001u << shift);
        return b;
    }
    if (exp == 0) {
        v.mac = (v.mac & ~(0x1000u << shift)) | (0x0101u << shift);
        return s;
    }
    if (exp == 0xFF) {
        v.mac = (v.mac & ~(0x0101u << shift)) | (0x1000u << shift);
        return s | 0x7F7FFFFFu;
    }
    v.mac &= ~(0x1101u << shift);
    return b;
}
static inline void mac_clr(Vu& v, int shift) { v.mac &= ~(0x1111u << shift); }

static inline void stat_upd(Vu& v) {
    u32 low = 0;
    if (v.mac & 0x000Fu) low |= 1u;
    if (v.mac & 0x00F0u) low |= 2u;
    if (v.mac & 0x0F00u) low |= 4u;
    if (v.mac & 0xF000u) low |= 8u;
    u32 old = v.status;
    // Keep I/D (bits 4-5), accumulate sticky flags (bits 6-9 for Z/S/U/O).
    v.status = (old & 0x30u) | low | ((old & 0xFC0u) | (low << 6));
}

// FDIV unit: update I/D (bits 4-5) and OR them into the sticky IS/DS bits.
static inline void fdiv_set(Vu& v, bool set_i, bool set_d) {
    u32 bits = (set_i ? 0x10u : 0u) | (set_d ? 0x20u : 0u);
    v.status = (v.status & ~0x30u) | bits;
    v.status |= (bits << 6) & 0xC00u;
}

// Float comparisons on the raw bit pattern (used by MAX/MINI).
static inline u32 fp_max_bits(u32 a, u32 b) {
    s32 sa = (s32)a, sb = (s32)b;
    s32 r = (sa < 0 && sb < 0) ? (sa < sb ? sa : sb) : (sa > sb ? sa : sb);
    return (u32)r;
}
static inline u32 fp_min_bits(u32 a, u32 b) {
    s32 sa = (s32)a, sb = (s32)b;
    s32 r = (sa < 0 && sb < 0) ? (sa > sb ? sa : sb) : (sa < sb ? sa : sb);
    return (u32)r;
}

template <u32 Offset>
static inline u32 float_to_int_bits(u32 uvalue) {
    f32 f = f_of(uvalue);
    if (Offset) f *= f_of(0x3F800000u + (Offset << 23));
    u32 u = b_of(f);
    if ((u & 0x7F800000u) >= 0x4F000000u)
        return (u & 0x80000000u) ? 0x80000000u : 0x7FFFFFFFu;
    return (u32)(s32)f;
}
template <u32 Offset>
static inline u32 int_to_float_bits(u32 uvalue) {
    f32 f = (f32)(s32)uvalue;
    if (Offset) f *= f_of(0x3F800000u - (Offset << 23));
    return b_of(f);
}

// --- EFU helper functions ---------------------------------------------------
static inline f32 calc_eatan(f32 input) {
    static const f32 c[9] = {
        0.999999344348907f, -0.333298563957214f, 0.199465364217758f, -0.139085337519646f,
        0.096420042216778f, -0.055909886956215f, 0.021861229091883f, -0.004054057877511f,
        0.785398185253143f
    };
    f32 result = (c[0] * input) + (c[1] * std::pow(input, 3.0f)) + (c[2] * std::pow(input, 5.0f))
               + (c[3] * std::pow(input, 7.0f)) + (c[4] * std::pow(input, 9.0f))
               + (c[5] * std::pow(input, 11.0f)) + (c[6] * std::pow(input, 13.0f))
               + (c[7] * std::pow(input, 15.0f));
    result += c[8];
    return fu(b_of(result));
}

static inline u32 clamp_result(f32 f) { return vud_bits(b_of(f)); }

// Advance the 23-bit pseudo-random LFSR (R register, low 23 bits; exponent = 1.0).
static inline void advance_lfsr(u32& r) {
    int x = (r >> 4) & 1;
    int y = (r >> 22) & 1;
    r <<= 1;
    r ^= (u32)(x ^ y);
    r = (r & 0x7FFFFFu) | 0x3F800000u;
}

// Address/view helpers for VU data memory accesses.
struct VuMem {
    u8* data;
    u32 mask;   // 0xFFF (VU0) / 0x3FFF (VU1)
    inline u32 rd32(u32 off) const { u32 r; memcpy(&r, data + (off & mask), 4); return r; }
    inline void wr32(u32 off, u32 v) const { memcpy(data + (off & mask), &v, 4); }
    inline u16 rd16(u32 off) const { u16 r; memcpy(&r, data + (off & mask), 2); return r; }
    inline void wr16(u32 off, u16 v) const { memcpy(data + (off & mask), &v, 2); }
};

class VuMicro {
public:
    VuMicro(System& sys, int u)
        : s(sys), unit(u), v(u ? sys.cpu.vu1 : sys.cpu.vu0),
          code(u ? sys.vu1_code : sys.vu0_code),
          mem{u ? sys.vu1_data : sys.vu0_data, u ? 0x3FFFu : 0xFFFu},
          progmask(u ? 0x7FFu : 0x1FFu) {}

    // Run until the E-bit (or D/T) stops the VU, or until the cycle guard is
    // hit. start_pc == 0xFFFFFFFF resumes a previously paused program.
    bool run(u32 start_pc, u32 max_cycles);

    // Shared VPU_STAT lives in vu0.vpu_stat for both units.
    Vu& vpu() { return s.cpu.vu0; }

private:
    System& s;
    int unit;
    Vu& v;
    const u8* code;
    VuMem mem;
    u32 progmask;

    // current instruction and decoded fields
    u32 lo = 0, hi = 0;
    u32 cur = 0;

    // Pipeline state of the current run; everything has settled when a program ends.
    struct Flags { u64 ready; u32 mac, status, clip; };
    struct Unit { u64 ready = 0; u32 value = 0, status = 0; bool busy = false; };
    u64 now = 0;
    u64 vf_ready[32][4]{};
    u64 vi_ready[16]{};
    Flags queue[8]{};           // results on their way to the visible flags, oldest first
    u32 queued = 0;
    u32 vis_mac = 0, vis_status = 0, vis_clip = 0;
    Unit fdiv, efu;
    u32 old_vi_reg = 0, old_vi = 0;   // integer register changed by the previous instruction
    u64 old_vi_cycle = 0;

    void commit();
    void settle();
    void stall_vf(u32 reg, u32 mask) {
        if (!reg) return;
        for (int k = 0; k < 4; k++)
            if (mask & (8u >> k)) now = std::max(now, vf_ready[reg][k]);
    }
    void stall_vi(u32 reg) { now = std::max(now, vi_ready[reg & 15]); }
    void pend_vf(u32 reg, u32 mask) {
        for (int k = 0; k < 4; k++)
            if (mask & (8u >> k)) vf_ready[reg][k] = now + 4;
    }
    void stall_sources(bool lower);
    void exec_pair(bool lower);
    // Integer operand of a conditional branch: a change made by the instruction right before
    // the branch is not visible to it yet.
    s16 branch_vi(u32 reg) const {
        return (s16)(reg && reg == old_vi_reg && old_vi_cycle + 1 == now ? old_vi : v.vi[reg]);
    }

    void exec_upper();
    void exec_lower();

    // upper helpers
    enum class BOp { Add, Sub, Mul };
    enum class TOp { Madd, Msub };
    static inline f32 calc2(BOp op, u32 a, u32 b) {
        f32 fa = fu(a), fb = fu(b);
        switch (op) {
            case BOp::Add: return fa + fb;
            case BOp::Sub: return fa - fb;
            default: return fa * fb;
        }
    }
    static inline f32 calc3(TOp op, u32 acc, u32 a, u32 b) {
        f32 fa = fu(acc), fb = fu(a), fc = fu(b);
        return op == TOp::Madd ? (fa + fb * fc) : (fa - fb * fc);
    }
    static constexpr u32 kAcc = 0xFFu;
    void bin_vec(BOp op, u32 fs, u32 ft, u32 mask, u32 dst);
    void bin_bc(BOp op, u32 fs, u32 bc, u32 mask, u32 dst);
    void ter_vec(TOp op, u32 fs, u32 ft, u32 mask, u32 dst);
    void ter_bc(TOp op, u32 fs, u32 bc, u32 mask, u32 dst);
    void minmax_vec(bool is_max, u32 fs, u32 ft, u32 mask, u32 fd);
    void minmax_bc(bool is_max, u32 fs, u32 bc, u32 mask, u32 fd);
    enum class UnOp { Abs, Itof0, Itof4, Itof12, Itof15, Ftoi0, Ftoi4, Ftoi12, Ftoi15 };
    void unary(UnOp op, u32 fs, u32 ft, u32 mask);
    void do_clip(u32 fs, u32 ft);
    void do_opmula(u32 fs, u32 ft);
    void do_opmsub(u32 fs, u32 ft, u32 fd);

    // lower helpers
    void do_lq(u32 ft, u32 is, u32 mask);
    void do_sq(u32 fs, u32 it, u32 mask);
    void do_lqi(u32 ft, u32 is, u32 mask);
    void do_sqi(u32 fs, u32 it, u32 mask);
    void do_lqd(u32 ft, u32 is, u32 mask);
    void do_sqd(u32 fs, u32 it, u32 mask);
    void do_ilw(u32 it, u32 is, u32 mask);
    void do_isw(u32 it, u32 is, u32 mask);
    void do_ilwr(u32 it, u32 is, u32 mask);
    void do_iswr(u32 it, u32 is, u32 mask);
    void do_div(u32 fs, u32 ft, u32 fsf, u32 ftf);
    void do_sqrt(u32 ft, u32 ftf);
    void do_rsqrt(u32 fs, u32 ft, u32 fsf, u32 ftf);
    void do_xgkick(u32 is);
    void set_branch(u32 target);
    u32 branch_addr(s32 imm11) const {
        return ((cur + 1) + (u32)imm11) & progmask;
    }
    void branch_link(u32& reg) const {
        u32 target;
        if (v.branch == 1) target = v.branch_pc + 1;  // (branchpc + 8) / 8 in byte units
        else target = cur + 2;
        reg = target & 0xFFFFu;
    }

    // data-memory helpers for XGKICK
    u64 rd64_wrap(u32 off) const {
        u8 tmp[8];
        for (int i = 0; i < 8; i++) tmp[i] = s.vu1_data[(off + i) & 0x3FFFu];
        u64 r; memcpy(&r, tmp, 8); return r;
    }
};

// ---------------------------------------------------------------------------
// Upper pipeline
// ---------------------------------------------------------------------------

void VuMicro::bin_vec(BOp op, u32 fs, u32 ft, u32 mask, u32 dst) {
    u32* d = (dst == kAcc) ? v.acc : (dst ? v.vf[dst] : nullptr);
    for (int k = 0; k < 4; k++) {
        if (mask & (8u >> k)) {
            u32 r = mac_upd(v, 3 - k, calc2(op, v.vf[fs][k], v.vf[ft][k]));
            if (d) d[k] = r;
        } else {
            mac_clr(v, 3 - k);
        }
    }
    stat_upd(v);
}

void VuMicro::bin_bc(BOp op, u32 fs, u32 bc, u32 mask, u32 dst) {
    u32* d = (dst == kAcc) ? v.acc : (dst ? v.vf[dst] : nullptr);
    for (int k = 0; k < 4; k++) {
        if (mask & (8u >> k)) {
            u32 r = mac_upd(v, 3 - k, calc2(op, v.vf[fs][k], bc));
            if (d) d[k] = r;
        } else {
            mac_clr(v, 3 - k);
        }
    }
    stat_upd(v);
}

void VuMicro::ter_vec(TOp op, u32 fs, u32 ft, u32 mask, u32 dst) {
    u32* d = (dst == kAcc) ? v.acc : (dst ? v.vf[dst] : nullptr);
    for (int k = 0; k < 4; k++) {
        if (mask & (8u >> k)) {
            u32 r = mac_upd(v, 3 - k, calc3(op, v.acc[k], v.vf[fs][k], v.vf[ft][k]));
            if (d) d[k] = r;
        } else {
            mac_clr(v, 3 - k);
        }
    }
    stat_upd(v);
}

void VuMicro::ter_bc(TOp op, u32 fs, u32 bc, u32 mask, u32 dst) {
    u32* d = (dst == kAcc) ? v.acc : (dst ? v.vf[dst] : nullptr);
    for (int k = 0; k < 4; k++) {
        if (mask & (8u >> k)) {
            u32 r = mac_upd(v, 3 - k, calc3(op, v.acc[k], v.vf[fs][k], bc));
            if (d) d[k] = r;
        } else {
            mac_clr(v, 3 - k);
        }
    }
    stat_upd(v);
}

void VuMicro::minmax_vec(bool is_max, u32 fs, u32 ft, u32 mask, u32 fd) {
    if (!fd) return;
    for (int k = 0; k < 4; k++)
        if (mask & (8u >> k))
            v.vf[fd][k] = is_max ? fp_max_bits(v.vf[fs][k], v.vf[ft][k])
                                 : fp_min_bits(v.vf[fs][k], v.vf[ft][k]);
}

void VuMicro::minmax_bc(bool is_max, u32 fs, u32 bc, u32 mask, u32 fd) {
    if (!fd) return;
    for (int k = 0; k < 4; k++)
        if (mask & (8u >> k))
            v.vf[fd][k] = is_max ? fp_max_bits(v.vf[fs][k], bc)
                                 : fp_min_bits(v.vf[fs][k], bc);
}

void VuMicro::unary(UnOp op, u32 fs, u32 ft, u32 mask) {
    if (!ft) return;
    for (int k = 0; k < 4; k++) {
        if (!(mask & (8u >> k))) continue;
        u32 a = v.vf[fs][k];
        u32 r;
        switch (op) {
            case UnOp::Abs:    r = a & 0x7FFFFFFFu; break;
            case UnOp::Itof0:  r = int_to_float_bits<0>(a); break;
            case UnOp::Itof4:  r = int_to_float_bits<4>(a); break;
            case UnOp::Itof12: r = int_to_float_bits<12>(a); break;
            case UnOp::Itof15: r = int_to_float_bits<15>(a); break;
            case UnOp::Ftoi0:  r = float_to_int_bits<0>(a); break;
            case UnOp::Ftoi4:  r = float_to_int_bits<4>(a); break;
            case UnOp::Ftoi12: r = float_to_int_bits<12>(a); break;
            default:           r = float_to_int_bits<15>(a); break;
        }
        v.vf[ft][k] = r;
    }
}

void VuMicro::do_clip(u32 fs, u32 ft) {
    // PCSX2: the clip threshold is |w| of ft as a bit pattern; a denormal w is
    // treated as the largest denormal so only non-denormals compare higher.
    u32 value = v.vf[ft][3];
    value = (value & 0x7F800000u) ? (value & 0x7FFFFFFFu) : 0x007FFFFFu;
    u32 c = (v.clip << 6) & 0xFFFFFFu;
    if ((s32)(v.vf[fs][0] ^ 0x00000000u) > (s32)value) c |= 0x01;
    if ((s32)(v.vf[fs][0] ^ 0x80000000u) > (s32)value) c |= 0x02;
    if ((s32)(v.vf[fs][1] ^ 0x00000000u) > (s32)value) c |= 0x04;
    if ((s32)(v.vf[fs][1] ^ 0x80000000u) > (s32)value) c |= 0x08;
    if ((s32)(v.vf[fs][2] ^ 0x00000000u) > (s32)value) c |= 0x10;
    if ((s32)(v.vf[fs][2] ^ 0x80000000u) > (s32)value) c |= 0x20;
    v.clip = c & 0xFFFFFFu;
}

void VuMicro::do_opmula(u32 fs, u32 ft) {
    f32 fsx = fu(v.vf[fs][0]), fsy = fu(v.vf[fs][1]), fsz = fu(v.vf[fs][2]);
    f32 ftx = fu(v.vf[ft][0]), fty = fu(v.vf[ft][1]), ftz = fu(v.vf[ft][2]);
    u32 rx = mac_upd(v, 3, fsy * ftz);
    u32 ry = mac_upd(v, 2, fsz * ftx);
    u32 rz = mac_upd(v, 1, fsx * fty);
    v.acc[0] = rx; v.acc[1] = ry; v.acc[2] = rz;
    stat_upd(v);
}

void VuMicro::do_opmsub(u32 fs, u32 ft, u32 fd) {
    f32 fsx = fu(v.vf[fs][0]), fsy = fu(v.vf[fs][1]), fsz = fu(v.vf[fs][2]);
    f32 ftx = fu(v.vf[ft][0]), fty = fu(v.vf[ft][1]), ftz = fu(v.vf[ft][2]);
    f32 ax = fu(v.acc[0]), ay = fu(v.acc[1]), az = fu(v.acc[2]);
    u32 rx = mac_upd(v, 3, ax - fsy * ftz);
    u32 ry = mac_upd(v, 2, ay - fsz * ftx);
    u32 rz = mac_upd(v, 1, az - fsx * fty);
    if (fd) { v.vf[fd][0] = rx; v.vf[fd][1] = ry; v.vf[fd][2] = rz; }
    stat_upd(v);
}

void VuMicro::exec_upper() {
    const u32 fs = (hi >> 11) & 31;
    const u32 ft = (hi >> 16) & 31;
    const u32 fd = (hi >> 6) & 31;
    const u32 mask = (hi >> 21) & 0xF;
    const u32 op = hi & 0x3F;

    if (op >= 0x3C) {
        // FD-class instructions: bits 0-1 select the sub-table, bits 6-10 the
        // sub-opcode. VF-writing unary ops use bits 16-20 (_Ft_) as dest.
        const u32 bank = hi & 3;
        const u32 sub = fd;
        switch (bank) {
            case 0:
                switch (sub) {
                    case 0:  bin_bc(BOp::Add, fs, v.vf[ft][0], mask, kAcc); break;   // ADDAx
                    case 1:  bin_bc(BOp::Sub, fs, v.vf[ft][0], mask, kAcc); break;   // SUBAx
                    case 2:  ter_bc(TOp::Madd, fs, v.vf[ft][0], mask, kAcc); break;  // MADDAx
                    case 3:  ter_bc(TOp::Msub, fs, v.vf[ft][0], mask, kAcc); break;  // MSUBAx
                    case 4:  unary(UnOp::Itof0, fs, ft, mask); break;
                    case 5:  unary(UnOp::Ftoi0, fs, ft, mask); break;
                    case 6:  bin_bc(BOp::Mul, fs, v.vf[ft][0], mask, kAcc); break;   // MULAx
                    case 7:  bin_bc(BOp::Mul, fs, v.q, mask, kAcc); break;           // MULAq
                    case 8:  bin_bc(BOp::Add, fs, v.q, mask, kAcc); break;           // ADDAq
                    case 9:  bin_bc(BOp::Sub, fs, v.q, mask, kAcc); break;           // SUBAq
                    case 10: bin_vec(BOp::Add, fs, ft, mask, kAcc); break;           // ADDA
                    case 11: bin_vec(BOp::Sub, fs, ft, mask, kAcc); break;           // SUBA
                    default: break;
                }
                break;
            case 1:
                switch (sub) {
                    case 0:  bin_bc(BOp::Add, fs, v.vf[ft][1], mask, kAcc); break;   // ADDAy
                    case 1:  bin_bc(BOp::Sub, fs, v.vf[ft][1], mask, kAcc); break;   // SUBAy
                    case 2:  ter_bc(TOp::Madd, fs, v.vf[ft][1], mask, kAcc); break;  // MADDAy
                    case 3:  ter_bc(TOp::Msub, fs, v.vf[ft][1], mask, kAcc); break;  // MSUBAy
                    case 4:  unary(UnOp::Itof4, fs, ft, mask); break;
                    case 5:  unary(UnOp::Ftoi4, fs, ft, mask); break;
                    case 6:  bin_bc(BOp::Mul, fs, v.vf[ft][1], mask, kAcc); break;   // MULAy
                    case 7:  unary(UnOp::Abs, fs, ft, mask); break;
                    case 8:  ter_bc(TOp::Madd, fs, v.q, mask, kAcc); break;          // MADDAq
                    case 9:  ter_bc(TOp::Msub, fs, v.q, mask, kAcc); break;          // MSUBAq
                    case 10: ter_vec(TOp::Madd, fs, ft, mask, kAcc); break;          // MADDA
                    case 11: ter_vec(TOp::Msub, fs, ft, mask, kAcc); break;          // MSUBA
                    default: break;
                }
                break;
            case 2:
                switch (sub) {
                    case 0:  bin_bc(BOp::Add, fs, v.vf[ft][2], mask, kAcc); break;   // ADDAz
                    case 1:  bin_bc(BOp::Sub, fs, v.vf[ft][2], mask, kAcc); break;   // SUBAz
                    case 2:  ter_bc(TOp::Madd, fs, v.vf[ft][2], mask, kAcc); break;  // MADDAz
                    case 3:  ter_bc(TOp::Msub, fs, v.vf[ft][2], mask, kAcc); break;  // MSUBAz
                    case 4:  unary(UnOp::Itof12, fs, ft, mask); break;
                    case 5:  unary(UnOp::Ftoi12, fs, ft, mask); break;
                    case 6:  bin_bc(BOp::Mul, fs, v.vf[ft][2], mask, kAcc); break;   // MULAz
                    case 7:  bin_bc(BOp::Mul, fs, v.i, mask, kAcc); break;           // MULAi
                    case 8:  bin_bc(BOp::Add, fs, v.i, mask, kAcc); break;           // ADDAi
                    case 9:  bin_bc(BOp::Sub, fs, v.i, mask, kAcc); break;           // SUBAi
                    case 10: bin_vec(BOp::Mul, fs, ft, mask, kAcc); break;           // MULA
                    case 11: do_opmula(fs, ft); break;
                    default: break;
                }
                break;
            default:
                switch (sub) {
                    case 0:  bin_bc(BOp::Add, fs, v.vf[ft][3], mask, kAcc); break;   // ADDAw
                    case 1:  bin_bc(BOp::Sub, fs, v.vf[ft][3], mask, kAcc); break;   // SUBAw
                    case 2:  ter_bc(TOp::Madd, fs, v.vf[ft][3], mask, kAcc); break;  // MADDAw
                    case 3:  ter_bc(TOp::Msub, fs, v.vf[ft][3], mask, kAcc); break;  // MSUBAw
                    case 4:  unary(UnOp::Itof15, fs, ft, mask); break;
                    case 5:  unary(UnOp::Ftoi15, fs, ft, mask); break;
                    case 6:  bin_bc(BOp::Mul, fs, v.vf[ft][3], mask, kAcc); break;   // MULAw
                    case 7:  do_clip(fs, ft); break;
                    case 8:  ter_bc(TOp::Madd, fs, v.i, mask, kAcc); break;          // MADDAi
                    case 9:  ter_bc(TOp::Msub, fs, v.i, mask, kAcc); break;          // MSUBAi
                    case 10: break;
                    case 11: break;                                                  // NOP
                    default: break;
                }
                break;
        }
        return;
    }

    if (op < 0x1C) {
        // Vector ops: 0x00..0x0B broadcast binary / ternary, 0x0C..0x17 minmax/mul, etc.
        if (op >= 0x18) {
            // MULx..w, MULq, MAXi, MULi, MINIi handled below
        }
        if (op < 0x04) { bin_bc(BOp::Add, fs, v.vf[ft][op], mask, fd); return; }
        if (op < 0x08) { bin_bc(BOp::Sub, fs, v.vf[ft][op - 4], mask, fd); return; }
        if (op < 0x0C) { ter_bc(TOp::Madd, fs, v.vf[ft][op - 8], mask, fd); return; }
        if (op < 0x10) { ter_bc(TOp::Msub, fs, v.vf[ft][op - 12], mask, fd); return; }
        if (op < 0x14) { minmax_bc(true, fs, v.vf[ft][op - 16], mask, fd); return; }
        if (op < 0x18) { minmax_bc(false, fs, v.vf[ft][op - 20], mask, fd); return; }
        bin_bc(BOp::Mul, fs, v.vf[ft][op - 24], mask, fd);
        return;
    }

    switch (op) {
        case 0x1C: bin_bc(BOp::Mul, fs, v.q, mask, fd); return;             // MULq
        case 0x1D: minmax_bc(true, fs, v.i, mask, fd); return;              // MAXi
        case 0x1E: bin_bc(BOp::Mul, fs, v.i, mask, fd); return;             // MULi
        case 0x1F: minmax_bc(false, fs, v.i, mask, fd); return;             // MINIi
        case 0x20: bin_bc(BOp::Add, fs, v.q, mask, fd); return;             // ADDq
        case 0x21: ter_bc(TOp::Madd, fs, v.q, mask, fd); return;            // MADDq
        case 0x22: bin_bc(BOp::Add, fs, v.i, mask, fd); return;             // ADDi
        case 0x23: ter_bc(TOp::Madd, fs, v.i, mask, fd); return;            // MADDi
        case 0x24: bin_bc(BOp::Sub, fs, v.q, mask, fd); return;             // SUBq
        case 0x25: ter_bc(TOp::Msub, fs, v.q, mask, fd); return;            // MSUBq
        case 0x26: bin_bc(BOp::Sub, fs, v.i, mask, fd); return;             // SUBi
        case 0x27: ter_bc(TOp::Msub, fs, v.i, mask, fd); return;            // MSUBi
        case 0x28: bin_vec(BOp::Add, fs, ft, mask, fd); return;             // ADD
        case 0x29: ter_vec(TOp::Madd, fs, ft, mask, fd); return;            // MADD
        case 0x2A: bin_vec(BOp::Mul, fs, ft, mask, fd); return;             // MUL
        case 0x2B: minmax_vec(true, fs, ft, mask, fd); return;              // MAX
        case 0x2C: bin_vec(BOp::Sub, fs, ft, mask, fd); return;             // SUB
        case 0x2D: ter_vec(TOp::Msub, fs, ft, mask, fd); return;            // MSUB
        case 0x2E: do_opmsub(fs, ft, fd); return;                           // OPMSUB
        case 0x2F: minmax_vec(false, fs, ft, mask, fd); return;             // MINI
        default: return;                                                    // 0x30..0x3B undefined
    }
}

// ---------------------------------------------------------------------------
// Lower pipeline
// ---------------------------------------------------------------------------

static inline s32 imm11_of(u32 lo) {
    return (lo & 0x400u) ? (s32)((lo & 0x3FFu) | 0xFFFFFC00u) : (s32)(lo & 0x3FFu);
}

void VuMicro::do_lq(u32 ft, u32 is, u32 mask) {
    if (!ft) return;
    u16 addr = (u16)((imm11_of(lo) + (s32)(s16)v.vi[is]) * 16);
    for (int k = 0; k < 4; k++)
        if (mask & (8u >> k)) v.vf[ft][k] = mem.rd32((u32)addr + 4 * k);
}
void VuMicro::do_sq(u32 fs, u32 it, u32 mask) {
    u16 addr = (u16)((imm11_of(lo) + (s32)(s16)v.vi[it]) * 16);
    for (int k = 0; k < 4; k++)
        if (mask & (8u >> k)) mem.wr32((u32)addr + 4 * k, v.vf[fs][k]);
}
void VuMicro::do_lqi(u32 ft, u32 is, u32 mask) {
    u16 addr = (u16)((u32)v.vi[is] * 16u);
    if (ft)
        for (int k = 0; k < 4; k++)
            if (mask & (8u >> k)) v.vf[ft][k] = mem.rd32((u32)addr + 4 * k);
    if (is) v.vi[is] = (u16)(v.vi[is] + 1);
}
void VuMicro::do_sqi(u32 fs, u32 it, u32 mask) {
    u16 addr = (u16)((u32)v.vi[it] * 16u);
    for (int k = 0; k < 4; k++)
        if (mask & (8u >> k)) mem.wr32((u32)addr + 4 * k, v.vf[fs][k]);
    if (it) v.vi[it] = (u16)(v.vi[it] + 1);
}
void VuMicro::do_lqd(u32 ft, u32 is, u32 mask) {
    if (is) v.vi[is] = (u16)(v.vi[is] - 1);
    if (!ft) return;
    u16 addr = (u16)((u32)v.vi[is] * 16u);
    for (int k = 0; k < 4; k++)
        if (mask & (8u >> k)) v.vf[ft][k] = mem.rd32((u32)addr + 4 * k);
}
void VuMicro::do_sqd(u32 fs, u32 it, u32 mask) {
    if (it) v.vi[it] = (u16)(v.vi[it] - 1);
    u16 addr = (u16)((u32)v.vi[it] * 16u);
    for (int k = 0; k < 4; k++)
        if (mask & (8u >> k)) mem.wr32((u32)addr + 4 * k, v.vf[fs][k]);
}
void VuMicro::do_ilw(u32 it, u32 is, u32 mask) {
    if (!it) return;
    u16 addr = (u16)((imm11_of(lo) + (s32)(s16)v.vi[is]) * 16);
    for (int k = 0; k < 4; k++)
        if (mask & (8u >> k)) v.vi[it] = mem.rd16((u32)addr + 4 * k);
}
void VuMicro::do_isw(u32 it, u32 is, u32 mask) {
    u16 addr = (u16)((imm11_of(lo) + (s32)(s16)v.vi[is]) * 16);
    for (int k = 0; k < 4; k++)
        if (mask & (8u >> k)) {
            mem.wr16((u32)addr + 4 * k, v.vi[it]);
            mem.wr16((u32)addr + 4 * k + 2, 0);
        }
}
void VuMicro::do_ilwr(u32 it, u32 is, u32 mask) {
    if (!it) return;
    u16 addr = (u16)((u32)v.vi[is] * 16u);
    for (int k = 0; k < 4; k++)
        if (mask & (8u >> k)) v.vi[it] = mem.rd16((u32)addr + 4 * k);
}
void VuMicro::do_iswr(u32 it, u32 is, u32 mask) {
    u16 addr = (u16)((u32)v.vi[is] * 16u);
    for (int k = 0; k < 4; k++)
        if (mask & (8u >> k)) {
            mem.wr16((u32)addr + 4 * k, v.vi[it]);
            mem.wr16((u32)addr + 4 * k + 2, 0);
        }
}

void VuMicro::do_div(u32 fs, u32 ft, u32 fsf, u32 ftf) {
    u32 fsb = v.vf[fs][fsf], ftb = v.vf[ft][ftf];
    f32 fsv = fu(fsb), ftv = fu(ftb);
    if (ftv == 0.0f) {
        bool i = (fsv == 0.0f);
        bool d = !i;
        v.q = ((ftb ^ fsb) & 0x80000000u) ? 0xFF7FFFFFu : 0x7F7FFFFFu;
        fdiv_set(v, i, d);
    } else {
        v.q = clamp_result(fsv / ftv);
        fdiv_set(v, false, false);
    }
}
void VuMicro::do_sqrt(u32 ft, u32 ftf) {
    u32 ftb = v.vf[ft][ftf];
    f32 ftv = fu(ftb);
    v.q = clamp_result(std::sqrt(std::fabs(ftv)));
    fdiv_set(v, (ftb & 0x80000000u) != 0, false);
}
void VuMicro::do_rsqrt(u32 fs, u32 ft, u32 fsf, u32 ftf) {
    u32 fsb = v.vf[fs][fsf], ftb = v.vf[ft][ftf];
    f32 fsv = fu(fsb), ftv = fu(ftb);
    bool i = (ftb & 0x80000000u) != 0, d = false;
    if (ftv == 0.0f) {
        if (fsv != 0.0f) d = true; else i = true;
        v.q = (fsb & 0x80000000u) | 0x7F7FFFFFu;
    } else {
        if (ftv < 0.0f) i = true;
        v.q = clamp_result(fsv / std::sqrt(std::fabs(ftv)));
    }
    fdiv_set(v, i, d);
}

void VuMicro::do_xgkick(u32 is) {
    u32 addr = (v.vi[is] & 0x3FFu) * 16u;
    if (unit == 1) v.vpu_stat |= (1u << 12);
    // Primitives follow each other until one has EOP set. The packet cannot be longer than the
    // 16 KB data memory, which also bounds a corrupt tag.
    u32 left = 0x4000u / 8u;
    for (bool eop = false; !eop && left >= 2;) {
        const u64 tag = rd64_wrap(addr);
        const u32 nloop = (u32)(tag & 0x7FFFu);
        const u32 flg = (u32)((tag >> 58) & 3u);
        u32 nreg = (u32)((tag >> 60) & 15u);
        if (nreg == 0) nreg = 16;
        eop = ((tag >> 15) & 1u) != 0;
        u32 dwords = nloop * 2u;                             // IMAGE: nloop quadwords
        if (flg == 0) dwords = nloop * nreg * 2u;            // PACKED: a quadword per register
        else if (flg == 1) dwords = (nloop * nreg + 1u) & ~1u;  // REGLIST: a doubleword each
        dwords = std::min(dwords + 2u, left);
        left -= dwords;
        for (u32 i = 0; i < dwords; i++) {
            s.gif_push_qword(rd64_wrap(addr));
            addr = (addr + 8) & 0x3FFFu;
        }
    }
    if (unit == 1) v.vpu_stat &= ~(1u << 12);
}

void VuMicro::set_branch(u32 target) {
    if (v.branch == 1) {
        v.delay_branch_pc = target;
        v.take_delay_branch = 1;
    } else {
        v.branch = 2;
        v.branch_pc = target;
    }
}

void VuMicro::exec_lower() {
    const u32 fs = (lo >> 11) & 31;
    const u32 ft = (lo >> 16) & 31;
    const u32 fd = (lo >> 6) & 31;
    const u32 is = fs & 15;
    const u32 it = ft & 15;
    const u32 id = fd & 15;
    const u32 mask = (lo >> 21) & 0xF;
    const u32 fsf = (lo >> 21) & 3;
    const u32 ftf = (lo >> 23) & 3;
    const u32 op = lo >> 25;

    switch (op) {
        case 0x00: do_lq(ft, is, mask); return;
        case 0x01: do_sq(fs, it, mask); return;
        case 0x04: do_ilw(it, is, mask); return;
        case 0x05: do_isw(it, is, mask); return;
        case 0x08: {  // IADDIU
            if (!it) return;
            u32 imm15 = (lo & 0x7FFu) | ((lo >> 10) & 0x7800u);
            v.vi[it] = (u16)((s32)(s16)v.vi[is] + (s32)imm15);
            return;
        }
        case 0x09: {  // ISUBIU
            if (!it) return;
            u32 imm15 = (lo & 0x7FFu) | ((lo >> 10) & 0x7800u);
            v.vi[it] = (u16)((s32)(s16)v.vi[is] - (s32)imm15);
            return;
        }
        // ---- flag transfer / logic
        case 0x10:  // FCEQ
            v.vi[1] = (((vis_clip & 0xFFFFFFu) == (lo & 0xFFFFFFu)) ? 1 : 0);
            return;
        case 0x11:  // FCSET
            v.clip = lo & 0xFFFFFFu;
            return;
        case 0x12:  // FCAND
            v.vi[1] = ((((vis_clip & 0xFFFFFFu) & (lo & 0xFFFFFFu)) != 0) ? 1 : 0);
            return;
        case 0x13:  // FCOR
            v.vi[1] = (((((vis_clip & 0xFFFFFFu) | (lo & 0xFFFFFFu)) & 0xFFFFFFu) == 0xFFFFFFu) ? 1 : 0);
            return;
        case 0x14: {  // FSEQ
            if (!it) return;
            u32 imm12 = (((lo >> 21) & 1u) << 11) | (lo & 0x7FFu);
            v.vi[it] = (((vis_status & 0xFFFu) == imm12) ? 1 : 0);
            return;
        }
        case 0x15: {  // FSSET
            u32 imm12 = (((lo >> 21) & 1u) << 11) | (lo & 0x7FFu);
            v.status = (imm12 & 0xFC0u) | (v.status & 0x3Fu);
            return;
        }
        case 0x16: {  // FSAND
            if (!it) return;
            u32 imm12 = (((lo >> 21) & 1u) << 11) | (lo & 0x7FFu);
            v.vi[it] = (u16)((vis_status & 0xFFFu) & imm12);
            return;
        }
        case 0x17: {  // FSOR
            if (!it) return;
            u32 imm12 = (((lo >> 21) & 1u) << 11) | (lo & 0x7FFu);
            v.vi[it] = (u16)((vis_status & 0xFFFu) | imm12);
            return;
        }
        case 0x18:  // FMEQ
            if (!it) return;
            v.vi[it] = (((vis_mac & 0xFFFFu) == (u32)v.vi[is]) ? 1 : 0);
            return;
        case 0x1A:  // FMAND
            if (!it) return;
            v.vi[it] = (u16)((u32)v.vi[is] & (vis_mac & 0xFFFFu));
            return;
        case 0x1B:  // FMOR
            if (!it) return;
            v.vi[it] = (u16)((vis_mac & 0xFFFFu) | (u32)v.vi[is]);
            return;
        case 0x1C:  // FCGET
            if (!it) return;
            v.vi[it] = (u16)(vis_clip & 0xFFFu);
            return;

        // ---- branches
        case 0x20:  // B
            set_branch(branch_addr(imm11_of(lo)));
            return;
        case 0x21:  // BAL
            if (it) { u32 link; branch_link(link); v.vi[it] = (u16)link; }
            set_branch(branch_addr(imm11_of(lo)));
            return;
        case 0x24:  // JR
            set_branch((u32)v.vi[is] & progmask);
            return;
        case 0x25:  // JALR
            if (it) { u32 link; branch_link(link); v.vi[it] = (u16)link; }
            set_branch((u32)v.vi[is] & progmask);
            return;
        case 0x28:  // IBEQ
            if (branch_vi(it) == branch_vi(is)) set_branch(branch_addr(imm11_of(lo)));
            return;
        case 0x29:  // IBNE
            if (branch_vi(it) != branch_vi(is)) set_branch(branch_addr(imm11_of(lo)));
            return;
        case 0x2C:  // IBLTZ
            if (branch_vi(is) < 0) set_branch(branch_addr(imm11_of(lo)));
            return;
        case 0x2D:  // IBGTZ
            if (branch_vi(is) > 0) set_branch(branch_addr(imm11_of(lo)));
            return;
        case 0x2E:  // IBLEZ
            if (branch_vi(is) <= 0) set_branch(branch_addr(imm11_of(lo)));
            return;
        case 0x2F:  // IBGEZ
            if (branch_vi(is) >= 0) set_branch(branch_addr(imm11_of(lo)));
            return;

        case 0x40: {  // LowerOP
            const u32 sub = lo & 0x3F;
            switch (sub) {
                case 0x30:  // IADD
                    if (id) v.vi[id] = (u16)((s32)(s16)v.vi[is] + (s32)(s16)v.vi[it]);
                    return;
                case 0x31:  // ISUB
                    if (id) v.vi[id] = (u16)((s32)(s16)v.vi[is] - (s32)(s16)v.vi[it]);
                    return;
                case 0x32: {  // IADDI (5-bit signed immediate in bits 6-10)
                    if (!it) return;
                    s32 imm = (s32)((lo >> 6) & 0x1F);
                    if (imm & 0x10) imm |= ~0x1F;
                    v.vi[it] = (u16)((s32)(s16)v.vi[is] + imm);
                    return;
                }
                case 0x34:  // IAND
                    if (id) v.vi[id] = (u16)(v.vi[is] & v.vi[it]);
                    return;
                case 0x35:  // IOR
                    if (id) v.vi[id] = (u16)(v.vi[is] | v.vi[it]);
                    return;
                default: break;
            }
            const u32 t3 = (lo >> 6) & 0x1F;
            switch (sub) {
                case 0x3C:  // T3_00
                    switch (t3) {
                        case 12:  // MOVE
                            if (!ft) return;
                            for (int k = 0; k < 4; k++)
                                if (mask & (8u >> k)) v.vf[ft][k] = v.vf[fs][k];
                            return;
                        case 13: do_lqi(ft, is, mask); return;
                        case 14: do_div(fs, ft, fsf, ftf); return;
                        case 15:  // MTIR
                            if (it) v.vi[it] = (u16)(v.vf[fs][fsf] & 0xFFFFu);
                            return;
                        case 16:  // RNEXT
                            advance_lfsr(v.r);
                            if (ft)
                                for (int k = 0; k < 4; k++)
                                    if (mask & (8u >> k)) v.vf[ft][k] = v.r;
                            return;
                        case 25:  // MFP
                            if (ft)
                                for (int k = 0; k < 4; k++)
                                    if (mask & (8u >> k)) v.vf[ft][k] = v.p;
                            return;
                        case 26:  // XTOP (VU1 only)
                            if (unit == 1 && it) v.vi[it] = (u16)(s.vif[1].top & 0xFFFFu);
                            return;
                        case 27: do_xgkick(is); return;
                        case 28: {  // ESADD
                            f32 x = fu(v.vf[fs][0]), y = fu(v.vf[fs][1]), z = fu(v.vf[fs][2]);
                            v.p = b_of(x * x + y * y + z * z);
                            return;
                        }
                        case 29: {  // EATANxy
                            f32 x = fu(v.vf[fs][0]), y = fu(v.vf[fs][1]);
                            f32 p = 0.0f;
                            if (x != 0.0f) p = calc_eatan(y / x);
                            v.p = b_of(p);
                            return;
                        }
                        case 30: {  // ESQRT
                            f32 x = fu(v.vf[fs][fsf]);
                            if (x >= 0.0f) x = std::sqrt(x);
                            v.p = b_of(x);
                            return;
                        }
                        case 31: {  // ESIN
                            static const f32 sc[5] = {1.0f, -0.166666567325592f, 0.008333025500178f,
                                                      -0.000198074136279f, 0.000002601886990f};
                            f32 x = fu(v.vf[fs][fsf]);
                            f32 p = (sc[0] * x) + (sc[1] * std::pow(x, 3.0f)) + (sc[2] * std::pow(x, 5.0f))
                                  + (sc[3] * std::pow(x, 7.0f)) + (sc[4] * std::pow(x, 9.0f));
                            v.p = clamp_result(p);
                            return;
                        }
                        default: return;
                    }
                case 0x3D:  // T3_01
                    switch (t3) {
                        case 12: {  // MR32
                            if (!ft) return;
                            u32 tx = v.vf[fs][0];
                            if (mask & 8) v.vf[ft][0] = v.vf[fs][1];
                            if (mask & 4) v.vf[ft][1] = v.vf[fs][2];
                            if (mask & 2) v.vf[ft][2] = v.vf[fs][3];
                            if (mask & 1) v.vf[ft][3] = tx;
                            return;
                        }
                        case 13: do_sqi(fs, it, mask); return;
                        case 14: do_sqrt(ft, ftf); return;
                        case 15:  // MFIR
                            if (ft) {
                                u32 val = (u32)(s32)(s16)v.vi[is];
                                for (int k = 0; k < 4; k++)
                                    if (mask & (8u >> k)) v.vf[ft][k] = val;
                            }
                            return;
                        case 16:  // RGET
                            if (ft)
                                for (int k = 0; k < 4; k++)
                                    if (mask & (8u >> k)) v.vf[ft][k] = v.r;
                            return;
                        case 26:  // XITOP
                            if (it) v.vi[it] = (u16)(s.vif[unit].itop & (unit ? 0x3FFu : 0xFFu));
                            return;
                        case 28: {  // ERSADD
                            f32 x = fu(v.vf[fs][0]), y = fu(v.vf[fs][1]), z = fu(v.vf[fs][2]);
                            f32 p = x * x + y * y + z * z;
                            if (p != 0.0f) p = 1.0f / p;
                            v.p = b_of(p);
                            return;
                        }
                        case 29: {  // EATANxz
                            f32 x = fu(v.vf[fs][0]), z = fu(v.vf[fs][2]);
                            f32 p = 0.0f;
                            if (x != 0.0f) p = calc_eatan(z / x);
                            v.p = b_of(p);
                            return;
                        }
                        case 30: {  // ERSQRT
                            f32 x = fu(v.vf[fs][fsf]);
                            if (x >= 0.0f) {
                                x = std::sqrt(x);
                                if (x != 0.0f) x = 1.0f / x;
                            }
                            v.p = b_of(x);
                            return;
                        }
                        case 31: {  // EATAN
                            f32 x = fu(v.vf[fs][fsf]);
                            v.p = b_of(calc_eatan(x));
                            return;
                        }
                        default: return;
                    }
                case 0x3E:  // T3_10
                    switch (t3) {
                        case 13: do_lqd(ft, is, mask); return;
                        case 14: do_rsqrt(fs, ft, fsf, ftf); return;
                        case 15: do_ilwr(it, is, mask); return;
                        case 16:  // RINIT
                            v.r = 0x3F800000u | (v.vf[fs][fsf] & 0x007FFFFFu);
                            return;
                        case 28: {  // ELENG
                            f32 x = fu(v.vf[fs][0]), y = fu(v.vf[fs][1]), z = fu(v.vf[fs][2]);
                            f32 p = x * x + y * y + z * z;
                            if (p >= 0.0f) p = std::sqrt(p);
                            v.p = b_of(p);
                            return;
                        }
                        case 29: {  // ESUM
                            f32 p = fu(v.vf[fs][0]) + fu(v.vf[fs][1]) + fu(v.vf[fs][2]) + fu(v.vf[fs][3]);
                            v.p = b_of(p);
                            return;
                        }
                        case 30: {  // ERCPR
                            f32 x = fu(v.vf[fs][fsf]);
                            if (x != 0.0f) x = 1.0f / x;
                            v.p = b_of(x);
                            return;
                        }
                        case 31: {  // EEXP
                            static const f32 ec[6] = {0.249998688697815f, 0.031257584691048f, 0.002591371303424f,
                                                      0.000171562001924f, 0.000005430199963f, 0.000000690600018f};
                            f32 x = fu(v.vf[fs][fsf]);
                            f32 p = 1.0f + (ec[0] * x) + (ec[1] * std::pow(x, 2.0f)) + (ec[2] * std::pow(x, 3.0f))
                                  + (ec[3] * std::pow(x, 4.0f)) + (ec[4] * std::pow(x, 5.0f))
                                  + (ec[5] * std::pow(x, 6.0f));
                            p = std::pow(p, 4.0f);
                            p = f_of(clamp_result(p));
                            p = 1.0f / p;
                            v.p = b_of(p);
                            return;
                        }
                        default: return;
                    }
                case 0x3F:  // T3_11
                    switch (t3) {
                        case 13: do_sqd(fs, it, mask); return;
                        case 14: return;  // WAITQ (nop)
                        case 15: do_iswr(it, is, mask); return;
                        case 16:  // RXOR
                            v.r = 0x3F800000u | ((v.r ^ v.vf[fs][fsf]) & 0x007FFFFFu);
                            return;
                        case 28: {  // ERLENG
                            f32 x = fu(v.vf[fs][0]), y = fu(v.vf[fs][1]), z = fu(v.vf[fs][2]);
                            f32 p = x * x + y * y + z * z;
                            if (p >= 0.0f) {
                                p = std::sqrt(p);
                                if (p != 0.0f) p = 1.0f / p;
                            }
                            v.p = b_of(p);
                            return;
                        }
                        case 30: return;  // WAITP (nop)
                        default: return;
                    }
                default: return;
            }
        }
        default: return;
    }
}

// ---------------------------------------------------------------------------
// Pipeline
// ---------------------------------------------------------------------------

// Make every result that is ready by `now` visible.
void VuMicro::commit() {
    u32 done = 0;
    while (done < queued && queue[done].ready <= now) {
        vis_mac = queue[done].mac;
        vis_status = queue[done].status;
        vis_clip = queue[done].clip;
        done++;
    }
    if (done) {
        queued -= done;
        for (u32 i = 0; i < queued; i++) queue[i] = queue[i + done];
    }
    if (fdiv.busy && fdiv.ready <= now) {
        fdiv.busy = false;
        v.q = fdiv.value;
        // I/D and their sticky copies join the status flags that are already on their way.
        auto merge = [&](u32& st) { st = (st & ~0x30u) | fdiv.status | (fdiv.status << 6); };
        merge(v.status);
        merge(vis_status);
        for (u32 i = 0; i < queued; i++) merge(queue[i].status);
    }
    if (efu.busy && efu.ready <= now) {
        efu.busy = false;
        v.p = efu.value;
    }
}

void VuMicro::settle() {
    now += 64;  // longer than any latency
    commit();
}

// Wait for the registers that the instruction pair reads.
void VuMicro::stall_sources(bool lower) {
    {
        const u32 fs = (hi >> 11) & 31, ft = (hi >> 16) & 31, op = hi & 0x3Fu;
        const u32 mask = (hi >> 21) & 15u, sub = (hi >> 6) & 31, bank = hi & 3u;
        if (op < 0x1C) {
            stall_vf(fs, mask);
            stall_vf(ft, 8u >> (op & 3u));
        } else if (op < 0x28) {
            stall_vf(fs, mask);
        } else if (op < 0x30) {
            const u32 m = op == 0x2E ? 0xEu : mask;
            stall_vf(fs, m);
            stall_vf(ft, m);
        } else if (op >= 0x3C && sub < 12 && !(bank == 3 && sub >= 10)) {
            if (bank == 3 && sub == 7) {  // CLIP
                stall_vf(fs, 0xEu);
                stall_vf(ft, 1u);
            } else {
                const u32 m = bank == 2 && sub == 11 ? 0xEu : mask;
                stall_vf(fs, m);
                if (sub < 4 || sub == 6) stall_vf(ft, 8u >> bank);
                else if (sub >= 10) stall_vf(ft, m);
            }
        }
    }
    if (!lower) return;
    const u32 fs = (lo >> 11) & 31, ft = (lo >> 16) & 31, mask = (lo >> 21) & 15u;
    const u32 fsf = 8u >> ((lo >> 21) & 3u), ftf = 8u >> ((lo >> 23) & 3u);
    const u32 op = lo >> 25, sub = lo & 0x3Fu, t3 = (lo >> 6) & 31;
    if (op == 0x01) {  // SQ
        stall_vf(fs, mask);
        stall_vi(ft);
        return;
    }
    if (op != 0x40) {
        if (op == 0x05 || op == 0x28 || op == 0x29) stall_vi(ft);
        if (op < 0x10 || op == 0x18 || op == 0x1A || op == 0x1B || op >= 0x24) stall_vi(fs);
        return;
    }
    if (sub < 0x3C) {
        stall_vi(fs);
        if (sub != 0x32) stall_vi(ft);
        return;
    }
    switch (((sub & 3u) << 5) | t3) {
        case 12: stall_vf(fs, mask); break;                                   // MOVE
        case 14: case 64 + 14: stall_vf(fs, fsf); stall_vf(ft, ftf); break;   // DIV, RSQRT
        case 15: case 30: case 31: case 32 + 30: case 32 + 31:                // MTIR, ESQRT, ESIN, ERSQRT, EATAN
        case 64 + 16: case 64 + 30: case 64 + 31: case 96 + 16:               // RINIT, ERCPR, EEXP, RXOR
            stall_vf(fs, fsf); break;
        case 28: case 29: case 32 + 28: case 32 + 29: case 64 + 28: case 96 + 28:
            stall_vf(fs, 0xEu); break;                                        // three-component EFU
        case 64 + 29: stall_vf(fs, 0xFu); break;                              // ESUM
        case 32 + 12: stall_vf(fs, ((mask >> 1) | (mask << 3)) & 15u); break; // MR32
        case 32 + 13: case 96 + 13: stall_vf(fs, mask); stall_vi(ft); break;  // SQI, SQD
        case 32 + 14: stall_vf(ft, ftf); break;                               // SQRT
        case 96 + 15: stall_vi(fs); stall_vi(ft); break;                      // ISWR
        case 13: case 27: case 32 + 15: case 64 + 13: case 64 + 15: stall_vi(fs); break;
        default: break;
    }
}

void VuMicro::exec_pair(bool lower) {
    now++;
    stall_sources(lower);

    // FDIV and EFU operations: cycles until the result is visible.
    u32 fdiv_time = 0, efu_time = 0;
    if (lower && (lo >> 25) == 0x40 && (lo & 0x3Fu) >= 0x3C) {
        static const u8 kEfu[4][4] = {{11, 54, 12, 29}, {18, 54, 18, 54}, {18, 12, 12, 44}, {24, 0, 0, 0}};
        const u32 bank = lo & 3u, t3 = (lo >> 6) & 31;
        if (t3 == 14 && bank < 3) fdiv_time = bank == 2 ? 13 : 7;
        if (t3 >= 28) efu_time = kEfu[bank][t3 - 28];
        const bool waitq = bank == 3 && t3 == 14, waitp = bank == 3 && t3 == 30;
        if ((fdiv_time || waitq) && fdiv.busy) now = std::max(now, fdiv.ready);
        if ((efu_time || waitp) && efu.busy) now = std::max(now, efu.ready);
    }
    commit();

    // Upper half. Its destination keeps the old value while the lower half runs.
    const u32 op = hi & 0x3Fu, sub = (hi >> 6) & 31, bank = hi & 3u;
    const bool unary_op = op >= 0x3C && (sub == 4 || sub == 5 || (sub == 7 && bank == 1));
    const u32 dst = op < 0x30 ? sub : unary_op ? (hi >> 16) & 31 : 0;
    const u32 dst_mask = op == 0x2E ? 0xEu : (hi >> 21) & 15u;
    const u32 mac = v.mac, status = v.status, clip = v.clip;
    u32 before[4], after[4];
    if (dst) memcpy(before, v.vf[dst], sizeof(before));
    exec_upper();
    if (dst && lower) {
        memcpy(after, v.vf[dst], sizeof(after));
        memcpy(v.vf[dst], before, sizeof(before));
    }

    if (lower) {
        u16 vi[16];
        memcpy(vi, v.vi, sizeof(vi));
        const u32 q = v.q, p = v.p, st = v.status;
        exec_lower();
        v.vi[0] = 0;
        if (fdiv_time) {
            fdiv.busy = true;
            fdiv.ready = now + fdiv_time;
            fdiv.value = v.q;
            fdiv.status = v.status & 0x30u;
            v.q = q;
            v.status = st;
        }
        if (efu_time) {
            efu.busy = true;
            efu.ready = now + efu_time;
            efu.value = v.p;
            v.p = p;
        }
        const u32 lop = lo >> 25, t3 = (lo >> 6) & 31, ft = (lo >> 16) & 31;
        const bool t3_op = lop == 0x40 && (lo & 0x3Fu) >= 0x3C;
        const u32 lbank = lo & 3u;
        const bool ilw = lop == 0x04 || (t3_op && lbank == 2 && t3 == 15);
        if (ilw) {
            vi_ready[ft & 15] = now + 4;
        } else {
            // PCSX2 _vuBackupVI: a branch in the next instruction still sees
            // the old value of a VI register written by an IALU/LQI/SQI/MTIR
            // op. Flag ops (FMAND/FCGET/...), BAL/JALR links and the rest
            // write through immediately, so they must not be tracked here.
            u32 backup_reg = 0;
            if (lop == 0x08 || lop == 0x09) backup_reg = ft & 15;                       // IADDIU/ISUBIU
            else if (lop == 0x40 && (lo & 0x3Fu) < 0x3C) {
                const u32 sub = lo & 0x3Fu;
                if (sub == 0x30 || sub == 0x31 || sub == 0x34 || sub == 0x35) backup_reg = (lo >> 6) & 15;  // IADD/ISUB/IAND/IOR
                else if (sub == 0x32) backup_reg = ft & 15;                              // IADDI
            } else if (t3_op && t3 == 15 && lbank == 0) backup_reg = ft & 15;            // MTIR
            else if (t3_op && t3 == 13) {
                if (lbank == 0 || lbank == 2) backup_reg = ((lo >> 11) & 15);            // LQI/LQD (is)
                else backup_reg = ft & 15;                                               // SQI/SQD (it)
            }
            if (backup_reg && vi[backup_reg] != v.vi[backup_reg]) {
                // Repeat writes keep the value from before the chain (PCSX2).
                if (!(backup_reg == old_vi_reg && now - old_vi_cycle <= 1)) old_vi = vi[backup_reg];
                old_vi_reg = backup_reg;
                old_vi_cycle = now;
            }
        }
        const bool writes_vf = lop == 0x00 || (t3_op && ((t3 == 12 && lbank < 2) || (t3 == 13 && !(lbank & 1u)) ||
                               (t3 == 15 && lbank == 1) || (t3 == 16 && lbank < 2) || (t3 == 25 && lbank == 0)));
        if (writes_vf && ft) pend_vf(ft, (lo >> 21) & 15u);
    }
    if (dst) {
        if (lower)
            for (int k = 0; k < 4; k++)
                if (dst_mask & (8u >> k)) v.vf[dst][k] = after[k];
        pend_vf(dst, dst_mask);
    }
    if (v.mac != mac || v.status != status || v.clip != clip) {
        if (queued == 8) {  // cannot happen: one entry per cycle, four cycles of latency
            for (u32 i = 1; i < queued; i++) queue[i - 1] = queue[i];
            queued--;
        }
        queue[queued++] = {now + 4, v.mac, v.status, v.clip};
    }
}

bool VuMicro::run(u32 start_pc, u32 max_cycles) {
    // VF0/VI0 are hardwired.
    v.vf[0][0] = v.vf[0][1] = v.vf[0][2] = 0;
    v.vf[0][3] = 0x3F800000u;
    v.vi[0] = 0;

    Vu& v0 = vpu();
    if (start_pc != 0xFFFFFFFFu) {
        v.tpc = start_pc & progmask;
        v.branch = 0;
        v.branch_pc = 0;
        v.delay_branch_pc = 0;
        v.take_delay_branch = 0;
        v.ebit = 0;
    }
    const u32 run_bit = unit ? 0x100u : 0x01u;
    if (unit == 0) v0.vpu_stat = (v0.vpu_stat & ~0xFFu) | run_bit;
    else v0.vpu_stat = (v0.vpu_stat & ~0xFF00u) | run_bit;
    v.running = 1;

    vis_mac = v.mac;
    vis_status = v.status;
    vis_clip = v.clip;

    const u64 limit = max_cycles ? (u64)max_cycles : 2000000ull;
    u64 executed = 0;
    bool stopped = false;

    while (executed < limit) {
        if (!(v0.vpu_stat & run_bit)) { stopped = true; break; }
        const u32 pc = v.tpc & progmask;
        cur = pc;
        const u8* p = code + (size_t)pc * 8;
        memcpy(&lo, p, 4);
        memcpy(&hi, p + 4, 4);
        v.tpc = (pc + 1) & progmask;   // TPC during execution points past this insn

        // Control bits.
        if (hi & 0x40000000u) v.ebit = 2;   // E-bit (one delay slot)
        // M-bit (VU0): EE interlock; our VU0 runs to completion, so it is a no-op.
        if (hi & 0x10000000u) {             // D-bit
            if (v0.fbrst & (unit ? 0x400u : 0x004u)) {
                v0.vpu_stat |= (unit ? 0x200u : 0x002u);
                s.intc_raise(unit ? 7u : 6u);
                v.ebit = 1;
            }
        }
        if (hi & 0x08000000u) {             // T-bit
            if (v0.fbrst & (unit ? 0x800u : 0x008u)) {
                v0.vpu_stat |= (unit ? 0x400u : 0x004u);
                s.intc_raise(unit ? 7u : 6u);
                v.ebit = 1;
            }
        }

        exec_pair(!(hi & 0x80000000u));
        if (hi & 0x80000000u) v.i = lo;     // I-bit: the lower word is a constant for I
        v.cycle++;
        executed++;

        // End-of-cycle branch bookkeeping.
        if (v.branch) {
            if (v.branch == 1) {
                v.branch = 0;
                v.tpc = v.branch_pc & progmask;
                if (v.take_delay_branch) {
                    v.branch = 1;
                    v.branch_pc = v.delay_branch_pc;
                    v.take_delay_branch = 0;
                }
            } else {
                v.branch--;
            }
        }
        if (v.ebit) {
            if (--v.ebit == 0) {
                v0.vpu_stat &= ~run_bit;
                s.vif[unit].stat &= ~0x4u;  // VEW (VU executing microprogram)
                stopped = true;
                break;
            }
        }
    }

    settle();
    if (stopped) {
        // A branch in the E-bit delay slot takes effect as execution stops.
        if (v.branch) {
            v.tpc = v.branch_pc & progmask;
            v.branch = 0;
            v.take_delay_branch = 0;
        }
        v.running = 0;
        v.tpc &= progmask;
    } else {
        // Cycle guard reached without E-bit: keep state so a later call can resume.
        s.logf("[vu%d] microprogram paused at pc=%x after %llu instructions (no E-bit)\n",
               unit, (v.tpc & progmask) * 8, (unsigned long long)executed);
    }
    return stopped;
}

}  // namespace

void vu_exec_micro(System& s, int unit, u32 start_pc, u32 max_cycles) {
    VuMicro m(s, unit ? 1 : 0);
    m.run(start_pc, max_cycles);
}

// ---------------------------------------------------------------------------
// System helpers (data memory access for VIF / diagnostics)
// ---------------------------------------------------------------------------

void System::vu_exec_micro(int unit, u32 start_pc, u32 max_cycles) {
    ::vu_exec_micro(*this, unit, start_pc, max_cycles);
}

u32 System::vu_mem_read32(int unit, u32 addr) {
    u8* mem = unit ? vu1_data : vu0_data;
    u32 off = (addr & (unit ? 0x3FFFu : 0xFFFu)) & ~3u;
    u32 r; memcpy(&r, mem + off, 4);
    return r;
}

void System::vu_mem_write32(int unit, u32 addr, u32 v) {
    u8* mem = unit ? vu1_data : vu0_data;
    u32 off = (addr & (unit ? 0x3FFFu : 0xFFFu)) & ~3u;
    memcpy(mem + off, &v, 4);
}
