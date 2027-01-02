// COP2: VU0 macro-mode instructions (R5900 COP2, opcode 0x12).
//
// Clean-room implementation written from the publicly documented R5900 / VU0
// behaviour (ps2tek and the sony/ps2dev docs). The VU0 flag model:
//   MAC flag: 16 bits, nibble 0 = zero (Z), 1 = sign (S), 2 = underflow (U),
//             3 = overflow (O); within a nibble bit0 = w, bit1 = z, bit2 = y,
//             bit3 = x (so VU_MAC_UPDATE shifts 0..3 for w..x).
//   STATUS flag: bit0 Z, 1 S, 2 U, 3 O, 4 I, 5 D, 6 ZS, 7 SS, 8 US, 9 OS,
//             10 DS, 11 IS. Bits 6..11 are sticky.
//   CLIP flag: 24 bits (6 bits per VF lane, shifted in by VCLIP).
//
// Arithmetic operands and results pass through the VU clamp (denormals
// become signed zero, infinities/NaN become +-Fmax) like on the hardware.
#include "cpu.h"
#include "../system.h"
#include <cmath>

namespace {

// Special register indices in the VI / CFC2 / CTC2 number space.
enum : u32 {
    REG_STATUS_FLAG = 16,
    REG_MAC_FLAG = 17,
    REG_CLIP_FLAG = 18,
    REG_ACC_FLAG = 19,  // dummy, no storage
    REG_R = 20,
    REG_I = 21,
    REG_Q = 22,
    REG_P = 23,
    REG_TPC = 26,
    REG_CMSAR0 = 27,
    REG_FBRST = 28,
    REG_VPU_STAT = 29,
    REG_CMSAR1 = 31,
};

static inline f32 f_of(u32 b) { f32 f; memcpy(&f, &b, 4); return f; }
static inline u32 b_of(f32 f) { u32 b; memcpy(&b, &f, 4); return b; }

// VU operand/result clamp: denormals -> signed zero, inf/NaN -> +-max finite.
static inline f32 vud(u32 b) {
    u32 e = b & 0x7F800000u;
    if (e == 0) return f_of(b & 0x80000000u);
    if (e == 0x7F800000u) return f_of((b & 0x80000000u) | 0x7F7FFFFFu);
    return f_of(b);
}

// --- VU flag helpers --------------------------------------------------------
// shift: x = 3, y = 2, z = 1, w = 0.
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
    u32 sticky = (old & 0xFC0u) | (low << 6);
    v.status = (old & 0x30u) | low | sticky;
}

// FDIV unit status sync: I/D (bits 4-5) and the sticky IS/DS bits (10-11) are
// rewritten by every FDIV operation, everything else is preserved.
static inline void fdiv_flags(Vu& v, bool set_i, bool set_d) {
    u32 bits = (set_i ? 0x10u : 0u) | (set_d ? 0x20u : 0u);
    v.status = (v.status & ~0xC30u) | bits | (bits << 6);
}

// Float comparisons on the raw 32-bit representation, used by MAX/MINI.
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

// VF0 is hardwired to (0, 0, 0, 1.0). Keep the invariant even if the VU state
// was loaded from a snapshot that did not maintain it.
static inline void ensure_vf0(Vu& v) {
    if (v.vf[0][0] || v.vf[0][1] || v.vf[0][2] || v.vf[0][3] != 0x3F800000u) {
        v.vf[0][0] = v.vf[0][1] = v.vf[0][2] = 0;
        v.vf[0][3] = 0x3F800000u;
    }
}

class Cop2 {
public:
    EeCpu& c;
    Vu& v;
    u32 insn;
    u32 xyzw;      // dest mask, bit3=x bit2=y bit1=z bit0=w
    u32 fs, ft, fd;
    u32 is, it, id;
    u32 fsf, ftf;

    Cop2(EeCpu& cpu, u32 i)
        : c(cpu), v(cpu.vu0), insn(i) {
        ensure_vf0(v);
        xyzw = (i >> 21) & 0xF;
        fs = (i >> 11) & 31;
        ft = (i >> 16) & 31;
        fd = (i >> 6) & 31;
        is = fs & 15;
        it = ft & 15;
        id = fd & 15;
        fsf = (i >> 21) & 3;
        ftf = (i >> 23) & 3;
    }

    inline bool on(int k) const { return (xyzw & (8u >> k)) != 0; }

    // ------------------------------------------------------------ transfers
    void qmfc2() {
        if (!ft) return;
        c.gpr[ft][0] = (u64)v.vf[fs][0] | ((u64)v.vf[fs][1] << 32);
        c.gpr[ft][1] = (u64)v.vf[fs][2] | ((u64)v.vf[fs][3] << 32);
    }

    void qmtc2() {
        if (!fs || fs == 0) return;  // VF0 is read-only
        u32 r = ft;
        v.vf[fs][0] = (u32)c.gpr[r][0];
        v.vf[fs][1] = (u32)(c.gpr[r][0] >> 32);
        v.vf[fs][2] = (u32)c.gpr[r][1];
        v.vf[fs][3] = (u32)(c.gpr[r][1] >> 32);
    }

    u32 read_vi(u32 idx) const {
        switch (idx) {
            case REG_STATUS_FLAG: return v.status;
            case REG_MAC_FLAG: return v.mac;
            case REG_CLIP_FLAG: return v.clip;
            case REG_ACC_FLAG: return v.acc_flag;
            case REG_R: return v.r;
            case REG_I: return v.i;
            case REG_Q: return v.q;
            case REG_P: return v.p;
            case REG_TPC: return v.tpc;
            case REG_CMSAR0: return v.cmsar[0];
            case REG_FBRST: return v.fbrst;
            case REG_VPU_STAT: return v.vpu_stat;
            case REG_CMSAR1: return v.cmsar[1];
            default:
                if (idx < 16) return (u32)(s32)(s16)v.vi[idx];
                return 0;
        }
    }

    void write_vi(u32 idx, u32 val) {
        if (idx < 16) { v.vi[idx] = (u16)val; return; }
        switch (idx) {
            case REG_STATUS_FLAG: v.status = (v.status & 0x3Fu) | (val & 0xFC0u); break;
            case REG_CLIP_FLAG: v.clip = val; break;
            case REG_ACC_FLAG: v.acc_flag = val; break;
            case REG_R: v.r = (val & 0x7FFFFFu) | 0x3F800000u; break;
            case REG_I: v.i = val; break;
            case REG_Q: v.q = val; break;
            case REG_P: v.p = val; break;
            case REG_FBRST: set_fbrst(val); break;
            case REG_CMSAR0: v.cmsar[0] = val; break;
            default: break;  // read-only / unimplemented special registers
        }
    }

    // FBRST does not reset the register files; it stops/resets the execution
    // state of VU0 (bits 0-7) or VU1 (bits 8-15) inside the shared VPU_STAT.
    void set_fbrst(u32 val) {
        v.fbrst = val & 0x0C0Cu;
        if (val & 0x2) {        // VU0 reset (and clear force break)
            c.vu0.vpu_stat &= ~0xFFu;
            v.fbrst &= ~0xFFu;
        }
        if (val & 0x200) {      // VU1 reset
            c.vu0.vpu_stat &= ~0xFF00u;
            v.fbrst &= ~0xFF00u;
        }
    }

    void cfc2() {
        if (!ft) return;
        u32 val = (fs == REG_R) ? (v.r & 0x7FFFFFu) : read_vi(fs);
        c.gpr[ft][0] = sext32to64(val);
    }

    void ctc2() {
        if (!fs) return;
        u32 val = (u32)c.gpr[ft][0];
        switch (fs) {
            case REG_MAC_FLAG:
            case REG_TPC:
            case REG_VPU_STAT:
                return;  // read-only
            case REG_CMSAR1:
                // Starts a VU1 micro subroutine; CMSAR1 itself is not written.
                if (c.sys) vu_exec_micro(*c.sys, 1, val & 0xFFFFu, 0);
                return;
            default:
                write_vi(fs, val);
                return;
        }
    }

    // ------------------------------------------------------------ upper ops
    enum class BOp { Add, Sub, Mul };

    template <BOp Op>
    static inline f32 calc2(u32 a, u32 b) {
        f32 fa = vud(a), fb = vud(b);
        if constexpr (Op == BOp::Add) return fa + fb;
        else if constexpr (Op == BOp::Sub) return fa - fb;
        else return fa * fb;
    }

    template <BOp Op, bool AccDst>
    void binary_mac() {
        u32* d = AccDst ? v.acc : (fd ? v.vf[fd] : nullptr);
        for (int k = 0; k < 4; k++) {
            if (on(k)) {
                u32 r = mac_upd(v, 3 - k, calc2<Op>(v.vf[fs][k], v.vf[ft][k]));
                if (d) d[k] = r;
            } else {
                mac_clr(v, 3 - k);
            }
        }
        stat_upd(v);
    }

    template <BOp Op, bool AccDst>
    void binary_mac_bc(u32 bc) {
        u32* d = AccDst ? v.acc : (fd ? v.vf[fd] : nullptr);
        for (int k = 0; k < 4; k++) {
            if (on(k)) {
                u32 r = mac_upd(v, 3 - k, calc2<Op>(v.vf[fs][k], bc));
                if (d) d[k] = r;
            } else {
                mac_clr(v, 3 - k);
            }
        }
        stat_upd(v);
    }

    enum class TOp { Madd, Msub };

    template <TOp Op>
    static inline f32 calc3(u32 acc, u32 a, u32 b) {
        f32 fa = vud(acc), fb = vud(a), fc = vud(b);
        if constexpr (Op == TOp::Madd) return fa + fb * fc;
        else return fa - fb * fc;
    }

    template <TOp Op, bool AccDst>
    void ternary_mac() {
        u32* d = AccDst ? v.acc : (fd ? v.vf[fd] : nullptr);
        for (int k = 0; k < 4; k++) {
            if (on(k)) {
                u32 r = mac_upd(v, 3 - k, calc3<Op>(v.acc[k], v.vf[fs][k], v.vf[ft][k]));
                if (d) d[k] = r;
            } else {
                mac_clr(v, 3 - k);
            }
        }
        stat_upd(v);
    }

    template <TOp Op, bool AccDst>
    void ternary_mac_bc(u32 bc) {
        u32* d = AccDst ? v.acc : (fd ? v.vf[fd] : nullptr);
        for (int k = 0; k < 4; k++) {
            if (on(k)) {
                u32 r = mac_upd(v, 3 - k, calc3<Op>(v.acc[k], v.vf[fs][k], bc));
                if (d) d[k] = r;
            } else {
                mac_clr(v, 3 - k);
            }
        }
        stat_upd(v);
    }

    inline u32 bc_ft(int lane) const { return v.vf[ft][lane]; }
    inline u32 bc_i() const { return v.i; }
    inline u32 bc_q() const { return v.q; }

    template <bool IsMax>
    void minmax_vec() {
        if (!fd) return;
        for (int k = 0; k < 4; k++)
            if (on(k))
                v.vf[fd][k] = IsMax ? fp_max_bits(v.vf[fs][k], v.vf[ft][k])
                                    : fp_min_bits(v.vf[fs][k], v.vf[ft][k]);
    }

    template <bool IsMax>
    void minmax_bc(u32 bc) {
        if (!fd) return;
        for (int k = 0; k < 4; k++)
            if (on(k))
                v.vf[fd][k] = IsMax ? fp_max_bits(v.vf[fs][k], bc)
                                    : fp_min_bits(v.vf[fs][k], bc);
    }

    enum class UnOp { Abs, Itof0, Itof4, Itof12, Itof15, Ftoi0, Ftoi4, Ftoi12, Ftoi15 };

    template <UnOp Op>
    void unary() {
        if (!ft) return;
        for (int k = 0; k < 4; k++) {
            if (!on(k)) continue;
            u32 x = v.vf[fs][k], y;
            if constexpr (Op == UnOp::Abs) y = x & 0x7FFFFFFFu;
            else if constexpr (Op == UnOp::Itof0) y = int_to_float_bits<0>(x);
            else if constexpr (Op == UnOp::Itof4) y = int_to_float_bits<4>(x);
            else if constexpr (Op == UnOp::Itof12) y = int_to_float_bits<12>(x);
            else if constexpr (Op == UnOp::Itof15) y = int_to_float_bits<15>(x);
            else if constexpr (Op == UnOp::Ftoi0) y = float_to_int_bits<0>(x);
            else if constexpr (Op == UnOp::Ftoi4) y = float_to_int_bits<4>(x);
            else if constexpr (Op == UnOp::Ftoi12) y = float_to_int_bits<12>(x);
            else y = float_to_int_bits<15>(x);
            v.vf[ft][k] = y;
        }
    }

    void v_clip() {
        s32 value = (s32)v.vf[ft][3];
        value = (value & 0x7F800000) ? (value & 0x7FFFFFFF) : 0x007FFFFF;
        u32 clip = (v.clip << 6) & 0xFFFFFFu;
        if ((s32)(v.vf[fs][0] ^ 0x00000000u) > value) clip |= 0x01;
        if ((s32)(v.vf[fs][0] ^ 0x80000000u) > value) clip |= 0x02;
        if ((s32)(v.vf[fs][1] ^ 0x00000000u) > value) clip |= 0x04;
        if ((s32)(v.vf[fs][1] ^ 0x80000000u) > value) clip |= 0x08;
        if ((s32)(v.vf[fs][2] ^ 0x00000000u) > value) clip |= 0x10;
        if ((s32)(v.vf[fs][2] ^ 0x80000000u) > value) clip |= 0x20;
        v.clip = clip;
    }

    void v_opmula() {
        const u32* s = v.vf[fs];
        const u32* t = v.vf[ft];
        f32 r0 = vud(s[1]) * vud(t[2]);  // fs.y * ft.z
        f32 r1 = vud(s[2]) * vud(t[0]);  // fs.z * ft.x
        f32 r2 = vud(s[0]) * vud(t[1]);  // fs.x * ft.y
        v.acc[0] = mac_upd(v, 3, r0);
        v.acc[1] = mac_upd(v, 2, r1);
        v.acc[2] = mac_upd(v, 1, r2);
        stat_upd(v);
    }

    void v_opmsub() {
        const u32* s = v.vf[fs];
        const u32* t = v.vf[ft];
        f32 r0 = vud(v.acc[0]) - vud(s[1]) * vud(t[2]);
        f32 r1 = vud(v.acc[1]) - vud(s[2]) * vud(t[0]);
        f32 r2 = vud(v.acc[2]) - vud(s[0]) * vud(t[1]);
        u32 o0 = mac_upd(v, 3, r0);
        u32 o1 = mac_upd(v, 2, r1);
        u32 o2 = mac_upd(v, 1, r2);
        if (fd) {
            v.vf[fd][0] = o0;
            v.vf[fd][1] = o1;
            v.vf[fd][2] = o2;
        }
        stat_upd(v);
    }

    // ------------------------------------------------------------ FDIV unit
    void v_div();
    void v_sqrt();
    void v_rsqrt();

    // ------------------------------------------------------------ integer ops
    void v_iadd() { if (id) v.vi[id] = (u16)(v.vi[is] + v.vi[it]); }
    void v_isub() { if (id) v.vi[id] = (u16)(v.vi[is] - v.vi[it]); }
    void v_iand() { if (id) v.vi[id] = (u16)(v.vi[is] & v.vi[it]); }
    void v_ior() { if (id) v.vi[id] = (u16)(v.vi[is] | v.vi[it]); }
    void v_iaddi() {
        if (!it) return;
        s32 imm = (s32)((insn >> 6) & 0x1F);
        if (imm & 0x10) imm -= 0x20;
        v.vi[it] = (u16)((s16)v.vi[is] + imm);
    }

    // ------------------------------------------------------------ random unit
    void lfsr_advance() {
        u32 x = (v.r >> 4) & 1u;
        u32 y = (v.r >> 22) & 1u;
        v.r <<= 1;
        v.r ^= x ^ y;
        v.r = (v.r & 0x7FFFFFu) | 0x3F800000u;
    }

    void v_rinit() { v.r = 0x3F800000u | (v.vf[fs][fsf] & 0x7FFFFFu); }
    void v_rxor() { v.r = 0x3F800000u | ((v.r ^ v.vf[fs][fsf]) & 0x7FFFFFu); }
    void v_rget() {
        if (!ft) return;
        for (int k = 0; k < 4; k++) if (on(k)) v.vf[ft][k] = v.r;
    }
    void v_rnext() {
        lfsr_advance();
        if (!ft) return;
        for (int k = 0; k < 4; k++) if (on(k)) v.vf[ft][k] = v.r;
    }

    // ------------------------------------------------------------ transfers (VU)
    void v_move() {
        if (!ft) return;
        for (int k = 0; k < 4; k++) if (on(k)) v.vf[ft][k] = v.vf[fs][k];
    }

    void v_mr32() {
        if (!ft) return;
        u32 tx = v.vf[fs][0];
        if (on(0)) v.vf[ft][0] = v.vf[fs][1];
        if (on(1)) v.vf[ft][1] = v.vf[fs][2];
        if (on(2)) v.vf[ft][2] = v.vf[fs][3];
        if (on(3)) v.vf[ft][3] = tx;
    }

    void v_mtir() {
        if (!it) return;
        v.vi[it] = (u16)(v.vf[fs][fsf] & 0xFFFFu);
    }

    void v_mfir() {
        if (!ft) return;
        u32 val = (u32)(s32)(s16)v.vi[is];
        for (int k = 0; k < 4; k++) if (on(k)) v.vf[ft][k] = val;
    }

    // ------------------------------------------------------------ memory
    u8* vmem() const { return c.sys ? c.sys->vu0_data : nullptr; }

    void v_lqi() {
        if (ft && c.sys) {
            const u8* p = c.sys->vu0_data + (((u32)v.vi[is] * 16u) & (kVu0DataSize - 1));
            for (int k = 0; k < 4; k++) if (on(k)) v.vf[ft][k] = rd32(p + k * 4);
        }
        if (is) v.vi[is] = (u16)(v.vi[is] + 1);
    }

    void v_sqi() {
        if (c.sys) {
            u8* p = c.sys->vu0_data + (((u32)v.vi[it] * 16u) & (kVu0DataSize - 1));
            for (int k = 0; k < 4; k++) if (on(k)) wr32(p + k * 4, v.vf[fs][k]);
        }
        if (it) v.vi[it] = (u16)(v.vi[it] + 1);
    }

    void v_lqd() {
        if (is) v.vi[is] = (u16)(v.vi[is] - 1);
        if (!ft || !c.sys) return;
        const u8* p = c.sys->vu0_data + (((u32)v.vi[is] * 16u) & (kVu0DataSize - 1));
        for (int k = 0; k < 4; k++) if (on(k)) v.vf[ft][k] = rd32(p + k * 4);
    }

    void v_sqd() {
        if (it) v.vi[it] = (u16)(v.vi[it] - 1);
        if (!c.sys) return;
        u8* p = c.sys->vu0_data + (((u32)v.vi[it] * 16u) & (kVu0DataSize - 1));
        for (int k = 0; k < 4; k++) if (on(k)) wr32(p + k * 4, v.vf[fs][k]);
    }

    void v_ilwr() {
        if (!it || !c.sys) return;
        const u8* p = c.sys->vu0_data + (((u32)v.vi[is] * 16u) & (kVu0DataSize - 1));
        for (int k = 0; k < 4; k++)
            if (on(k)) v.vi[it] = rd16(p + k * 4);
    }

    void v_iswr() {
        if (!c.sys) return;
        u8* p = c.sys->vu0_data + (((u32)v.vi[is] * 16u) & (kVu0DataSize - 1));
        for (int k = 0; k < 4; k++)
            if (on(k)) { wr16(p + k * 4, v.vi[it]); wr16(p + k * 4 + 2, 0); }
    }

    void v_waitq() {}

    // ------------------------------------------------------------ dispatch
    void special1();
    void special2();
};

void Cop2::v_div() {
    u32 ftb = v.vf[ft][ftf], fsb = v.vf[fs][fsf];
    f32 ftt = vud(ftb), fst = vud(fsb);
    bool fi = false, fd_ = false;
    if (ftt == 0.0f) {
        if (fst == 0.0f) fi = true; else fd_ = true;
        v.q = ((ftb ^ fsb) & 0x80000000u) | 0x7F7FFFFFu;
    } else {
        v.q = b_of(vud(b_of(fst / ftt)));
    }
    fdiv_flags(v, fi, fd_);
}

void Cop2::v_sqrt() {
    u32 ftb = v.vf[ft][ftf];
    f32 ftt = vud(ftb);
    bool fi = (ftb & 0x80000000u) != 0;
    v.q = b_of(vud(b_of(std::sqrt(std::fabs(ftt)))));
    fdiv_flags(v, fi, false);
}

void Cop2::v_rsqrt() {
    u32 ftb = v.vf[ft][ftf], fsb = v.vf[fs][fsf];
    f32 ftt = vud(ftb), fst = vud(fsb);
    bool fi = (ftb & 0x80000000u) != 0, fd_ = false;
    if (ftt == 0.0f) {
        if (fst != 0.0f) fd_ = true; else fi = true;
        v.q = (fsb & 0x80000000u) | 0x7F7FFFFFu;
    } else {
        if (ftt < 0.0f) fi = true;
        v.q = b_of(vud(b_of(fst / std::sqrt(std::fabs(ftt)))));
    }
    fdiv_flags(v, fi, fd_);
}

void Cop2::special1() {
    u32 fn = insn & 63;
    switch (fn) {
        // ---- binary vector ops
        case 0x28: binary_mac<BOp::Add, false>(); break;                    // VADD
        case 0x2C: binary_mac<BOp::Sub, false>(); break;                    // VSUB
        case 0x2A: binary_mac<BOp::Mul, false>(); break;                    // VMUL
        // broadcast forms using VF[ft].x/y/z/w
        case 0x00: binary_mac_bc<BOp::Add, false>(bc_ft(0)); break;         // VADDx
        case 0x01: binary_mac_bc<BOp::Add, false>(bc_ft(1)); break;         // VADDy
        case 0x02: binary_mac_bc<BOp::Add, false>(bc_ft(2)); break;         // VADDz
        case 0x03: binary_mac_bc<BOp::Add, false>(bc_ft(3)); break;         // VADDw
        case 0x04: binary_mac_bc<BOp::Sub, false>(bc_ft(0)); break;         // VSUBx
        case 0x05: binary_mac_bc<BOp::Sub, false>(bc_ft(1)); break;         // VSUBy
        case 0x06: binary_mac_bc<BOp::Sub, false>(bc_ft(2)); break;         // VSUBz
        case 0x07: binary_mac_bc<BOp::Sub, false>(bc_ft(3)); break;         // VSUBw
        case 0x18: binary_mac_bc<BOp::Mul, false>(bc_ft(0)); break;         // VMULx
        case 0x19: binary_mac_bc<BOp::Mul, false>(bc_ft(1)); break;         // VMULy
        case 0x1A: binary_mac_bc<BOp::Mul, false>(bc_ft(2)); break;         // VMULz
        case 0x1B: binary_mac_bc<BOp::Mul, false>(bc_ft(3)); break;         // VMULw
        case 0x1C: binary_mac_bc<BOp::Mul, false>(bc_q()); break;           // VMULq
        case 0x1E: binary_mac_bc<BOp::Mul, false>(bc_i()); break;           // VMULi
        // broadcast forms using Q / I
        case 0x20: binary_mac_bc<BOp::Add, false>(bc_q()); break;           // VADDq
        case 0x22: binary_mac_bc<BOp::Add, false>(bc_i()); break;           // VADDi
        case 0x24: binary_mac_bc<BOp::Sub, false>(bc_q()); break;           // VSUBq
        case 0x26: binary_mac_bc<BOp::Sub, false>(bc_i()); break;           // VSUBi
        // ---- ternary ops
        case 0x29: ternary_mac<TOp::Madd, false>(); break;                  // VMADD
        case 0x2D: ternary_mac<TOp::Msub, false>(); break;                  // VMSUB
        case 0x08: ternary_mac_bc<TOp::Madd, false>(bc_ft(0)); break;       // VMADDx
        case 0x09: ternary_mac_bc<TOp::Madd, false>(bc_ft(1)); break;       // VMADDy
        case 0x0A: ternary_mac_bc<TOp::Madd, false>(bc_ft(2)); break;       // VMADDz
        case 0x0B: ternary_mac_bc<TOp::Madd, false>(bc_ft(3)); break;       // VMADDw
        case 0x0C: ternary_mac_bc<TOp::Msub, false>(bc_ft(0)); break;       // VMSUBx
        case 0x0D: ternary_mac_bc<TOp::Msub, false>(bc_ft(1)); break;       // VMSUBy
        case 0x0E: ternary_mac_bc<TOp::Msub, false>(bc_ft(2)); break;       // VMSUBz
        case 0x0F: ternary_mac_bc<TOp::Msub, false>(bc_ft(3)); break;       // VMSUBw
        case 0x21: ternary_mac_bc<TOp::Madd, false>(bc_q()); break;         // VMADDq
        case 0x23: ternary_mac_bc<TOp::Madd, false>(bc_i()); break;         // VMADDi
        case 0x25: ternary_mac_bc<TOp::Msub, false>(bc_q()); break;         // VMSUBq
        case 0x27: ternary_mac_bc<TOp::Msub, false>(bc_i()); break;         // VMSUBi
        // ---- min / max
        case 0x2B: minmax_vec<true>(); break;                               // VMAX
        case 0x2F: minmax_vec<false>(); break;                              // VMINI
        case 0x10: minmax_bc<true>(bc_ft(0)); break;                        // VMAXx
        case 0x11: minmax_bc<true>(bc_ft(1)); break;                        // VMAXy
        case 0x12: minmax_bc<true>(bc_ft(2)); break;                        // VMAXz
        case 0x13: minmax_bc<true>(bc_ft(3)); break;                        // VMAXw
        case 0x1D: minmax_bc<true>(bc_i()); break;                          // VMAXi
        case 0x14: minmax_bc<false>(bc_ft(0)); break;                       // VMINIx
        case 0x15: minmax_bc<false>(bc_ft(1)); break;                       // VMINIy
        case 0x16: minmax_bc<false>(bc_ft(2)); break;                       // VMINIz
        case 0x17: minmax_bc<false>(bc_ft(3)); break;                       // VMINIw
        case 0x1F: minmax_bc<false>(bc_i()); break;                         // VMINIi
        // ---- outer product
        case 0x2E: v_opmsub(); break;                                       // VOPMSUB
        // ---- integer ops
        case 0x30: v_iadd(); break;                                         // VIADD
        case 0x31: v_isub(); break;                                         // VISUB
        case 0x32: v_iaddi(); break;                                        // VIADDI
        case 0x34: v_iand(); break;                                         // VIAND
        case 0x35: v_ior(); break;                                          // VIOR
        // ---- micro program calls
        case 0x38:                                                          // VCALLMS
            if (c.sys) vu_exec_micro(*c.sys, 0, (insn >> 6) & 0x7FFF, 0);
            break;
        case 0x39:                                                          // VCALLMSR
            if (c.sys) vu_exec_micro(*c.sys, 0, v.cmsar[0], 0);
            break;
        case 0x3C: case 0x3D: case 0x3E: case 0x3F:
            special2();
            break;
        default:
            if (c.sys) c.sys->logf("[ee] unknown COP2 special1 fn %02x (%08x) at %08x\n", fn, insn, c.pc);
            break;
    }
}

void Cop2::special2() {
    // Macro-mode Special2 opcode = flo | (fhi << 2), fhi = bits 10..6, flo = bits 1..0.
    u32 op = (insn & 3u) | ((fd) << 2);
    switch (op) {
        // ---- broadcast ACC ops
        case 0:  binary_mac_bc<BOp::Add, true>(bc_ft(0)); break;    // VADDAx
        case 1:  binary_mac_bc<BOp::Add, true>(bc_ft(1)); break;    // VADDAy
        case 2:  binary_mac_bc<BOp::Add, true>(bc_ft(2)); break;    // VADDAz
        case 3:  binary_mac_bc<BOp::Add, true>(bc_ft(3)); break;    // VADDAw
        case 4:  binary_mac_bc<BOp::Sub, true>(bc_ft(0)); break;    // VSUBAx
        case 5:  binary_mac_bc<BOp::Sub, true>(bc_ft(1)); break;    // VSUBAy
        case 6:  binary_mac_bc<BOp::Sub, true>(bc_ft(2)); break;    // VSUBAz
        case 7:  binary_mac_bc<BOp::Sub, true>(bc_ft(3)); break;    // VSUBAw
        case 8:  ternary_mac_bc<TOp::Madd, true>(bc_ft(0)); break;  // VMADDAx
        case 9:  ternary_mac_bc<TOp::Madd, true>(bc_ft(1)); break;  // VMADDAy
        case 10: ternary_mac_bc<TOp::Madd, true>(bc_ft(2)); break;  // VMADDAz
        case 11: ternary_mac_bc<TOp::Madd, true>(bc_ft(3)); break;  // VMADDAw
        case 12: ternary_mac_bc<TOp::Msub, true>(bc_ft(0)); break;  // VMSUBAx
        case 13: ternary_mac_bc<TOp::Msub, true>(bc_ft(1)); break;  // VMSUBAy
        case 14: ternary_mac_bc<TOp::Msub, true>(bc_ft(2)); break;  // VMSUBAz
        case 15: ternary_mac_bc<TOp::Msub, true>(bc_ft(3)); break;  // VMSUBAw
        // ---- convert
        case 16: unary<UnOp::Itof0>(); break;
        case 17: unary<UnOp::Itof4>(); break;
        case 18: unary<UnOp::Itof12>(); break;
        case 19: unary<UnOp::Itof15>(); break;
        case 20: unary<UnOp::Ftoi0>(); break;
        case 21: unary<UnOp::Ftoi4>(); break;
        case 22: unary<UnOp::Ftoi12>(); break;
        case 23: unary<UnOp::Ftoi15>(); break;
        // ---- more broadcast (MULA family)
        case 24: binary_mac_bc<BOp::Mul, true>(bc_ft(0)); break;    // VMULAx
        case 25: binary_mac_bc<BOp::Mul, true>(bc_ft(1)); break;    // VMULAy
        case 26: binary_mac_bc<BOp::Mul, true>(bc_ft(2)); break;    // VMULAz
        case 27: binary_mac_bc<BOp::Mul, true>(bc_ft(3)); break;    // VMULAw
        case 28: binary_mac_bc<BOp::Mul, true>(bc_q()); break;      // VMULAq
        case 29: unary<UnOp::Abs>(); break;                         // VABS
        case 30: binary_mac_bc<BOp::Mul, true>(bc_i()); break;      // VMULAi
        case 31: v_clip(); break;                                   // VCLIPw
        case 32: binary_mac_bc<BOp::Add, true>(bc_q()); break;      // VADDAq
        case 33: ternary_mac_bc<TOp::Madd, true>(bc_q()); break;    // VMADDAq
        case 34: binary_mac_bc<BOp::Add, true>(bc_i()); break;      // VADDAi
        case 35: ternary_mac_bc<TOp::Madd, true>(bc_i()); break;    // VMADDAi
        case 36: binary_mac_bc<BOp::Sub, true>(bc_q()); break;      // VSUBAq
        case 37: ternary_mac_bc<TOp::Msub, true>(bc_q()); break;    // VMSUBAq
        case 38: binary_mac_bc<BOp::Sub, true>(bc_i()); break;      // VSUBAi
        case 39: ternary_mac_bc<TOp::Msub, true>(bc_i()); break;    // VMSUBAi
        // ---- vector forms writing ACC
        case 40: binary_mac<BOp::Add, true>(); break;               // VADDA
        case 41: ternary_mac<TOp::Madd, true>(); break;             // VMADDA
        case 42: binary_mac<BOp::Mul, true>(); break;               // VMULA
        case 44: binary_mac<BOp::Sub, true>(); break;               // VSUBA
        case 45: ternary_mac<TOp::Msub, true>(); break;             // VMSUBA
        case 46: v_opmula(); break;                                 // VOPMULA
        case 47: break;                                             // VNOP
        // ---- register moves
        case 48: v_move(); break;                                   // VMOVE
        case 49: v_mr32(); break;                                   // VMR32
        // ---- load/store
        case 52: v_lqi(); break;                                    // VLQI
        case 53: v_sqi(); break;                                    // VSQI
        case 54: v_lqd(); break;                                    // VLQD
        case 55: v_sqd(); break;                                    // VSQD
        // ---- FDIV unit / transfer
        case 56: v_div(); break;                                    // VDIV
        case 57: v_sqrt(); break;                                   // VSQRT
        case 58: v_rsqrt(); break;                                  // VRSQRT
        case 59: v_waitq(); break;                                  // VWAITQ
        case 60: v_mtir(); break;                                   // VMTIR
        case 61: v_mfir(); break;                                   // VMFIR
        case 62: v_ilwr(); break;                                   // VILWR
        case 63: v_iswr(); break;                                   // VISWR
        // ---- random number unit
        case 64: v_rnext(); break;                                  // VRNEXT
        case 65: v_rget(); break;                                   // VRGET
        case 66: v_rinit(); break;                                  // VRINIT
        case 67: v_rxor(); break;                                   // VRXOR
        default:
            if (c.sys) c.sys->logf("[ee] unknown COP2 special2 op %02x (%08x) at %08x\n", op, insn, c.pc);
            break;
    }
}

}  // namespace

void ee_cop2(EeCpu& c, u32 insn) {
    Cop2 o(c, insn);
    u32 rs = (insn >> 21) & 31;
    switch (rs) {
        case 0x01: o.qmfc2(); return;
        case 0x02: o.cfc2(); return;
        case 0x05: o.qmtc2(); return;
        case 0x06: o.ctc2(); return;
        case 0x08: return;  // BC2x handled in step.cpp / the translator
        default: break;
    }
    if (rs >= 0x10) {
        o.special1();
        return;
    }
    if (c.sys) c.sys->logf("[ee] unknown COP2 rs %02x (%08x) at %08x\n", rs, insn, c.pc);
}
