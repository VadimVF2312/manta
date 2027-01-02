// R5900 (EE) interpreter. This is the reference implementation of the instruction set:
// the static translator must produce the same architectural state as this code.
#include "cpu.h"
#include "../system.h"
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <limits>
#if defined(_MSC_VER) && (defined(_M_X64) || defined(_M_IX86))
#include <intrin.h>
#endif

namespace {

struct Flow {
    u32 next_pc;
    bool branch_taken;  // branch/jump with delay slot taken
    u32 target;
    bool jump_now;      // ERET-style immediate jump, no delay slot
    u32 jump_target;
};

static inline void reset_flow(Flow& f, u32 cur) {
    f.next_pc = cur + 4;
    f.branch_taken = false;
    f.target = 0;
    f.jump_now = false;
    f.jump_target = 0;
}

static inline void branch_cond(Flow& f, u32 cur, u32 simm, bool taken, bool likely) {
    u32 target = cur + 4 + (simm << 2);
    if (likely) {
        if (taken) { f.branch_taken = true; f.target = target; }
        else f.next_pc = cur + 8;  // likely: nullify the delay slot
    } else if (taken) {
        f.branch_taken = true;
        f.target = target;
    }
}

// ---------------------------------------------------------------- memory helpers
static inline u32 r32(EeCpu& c, u32 a) { return c.sys->bus.read32(a); }
static inline void w32(EeCpu& c, u32 a, u32 v) { c.sys->bus.write32(a, v); }
static inline u64 r64(EeCpu& c, u32 a) { return c.sys->bus.read64(a); }
static inline void w64(EeCpu& c, u32 a, u64 v) { c.sys->bus.write64(a, v); }
static inline u16 r16(EeCpu& c, u32 a) { return c.sys->bus.read16(a); }
static inline u8 r8(EeCpu& c, u32 a) { return c.sys->bus.read8(a); }
static inline void w8(EeCpu& c, u32 a, u8 v) { c.sys->bus.write8(a, v); }

// ---------------------------------------------------------------- unaligned load/store tables
static const u32 kLwlMask[4] = {0xffffff, 0x0000ffff, 0x000000ff, 0x00000000};
static const u32 kLwrMask[4] = {0x000000, 0xff000000, 0xffff0000, 0xffffff00};
static const u8 kLwlShift[4] = {24, 16, 8, 0};
static const u8 kLwrShift[4] = {0, 8, 16, 24};
static const u64 kLdlMask[8] = {
    0x00ffffffffffffffULL, 0x0000ffffffffffffULL, 0x000000ffffffffffULL, 0x00000000ffffffffULL,
    0x0000000000ffffffULL, 0x000000000000ffffULL, 0x00000000000000ffULL, 0x0000000000000000ULL};
static const u64 kLdrMask[8] = {
    0x0000000000000000ULL, 0xff00000000000000ULL, 0xffff000000000000ULL, 0xffffff0000000000ULL,
    0xffffffff00000000ULL, 0xffffffffff000000ULL, 0xffffffffffff0000ULL, 0xffffffffffffff00ULL};
static const u8 kLdrShift[8] = {0, 8, 16, 24, 32, 40, 48, 56};
static const u8 kLdlShift[8] = {56, 48, 40, 32, 24, 16, 8, 0};
static const u32 kSwlMask[4] = {0xffffff00, 0xffff0000, 0xff000000, 0x00000000};
static const u32 kSwrMask[4] = {0x00000000, 0x000000ff, 0x0000ffff, 0x00ffffff};
static const u64 kSdlMask[8] = {
    0xffffffffffffff00ULL, 0xffffffffffff0000ULL, 0xffffffffff000000ULL, 0xffffffff00000000ULL,
    0xffffff0000000000ULL, 0xffff000000000000ULL, 0xff00000000000000ULL, 0x0000000000000000ULL};
static const u64 kSdrMask[8] = {
    0x0000000000000000ULL, 0x00000000000000ffULL, 0x000000000000ffffULL, 0x0000000000ffffffULL,
    0x00000000ffffffffULL, 0x000000ffffffffffULL, 0x0000ffffffffffffULL, 0x00ffffffffffffffULL};

// ---------------------------------------------------------------- FPU helpers (single precision)
constexpr u32 kFpuI = 0x00020000, kFpuD = 0x00010000, kFpuO = 0x00008000, kFpuU = 0x00004000;
constexpr u32 kFltMax = 0x7F7FFFFF;

// PS2 R5900 FPU flushes denormal inputs to signed zero and clamps exp=255 to +-Fmax.
static inline f32 fp_in(u32 b) {
    u32 e = b & 0x7F800000u;
    if (e == 0) return fp_bits(b & 0x80000000u);
    if (e == 0x7F800000u) return fp_bits((b & 0x80000000u) | kFltMax);
    return fp_bits(b);
}
static inline u32 fp_fix(EeCpu& c, u32 r, u32 flags) {
    if ((r & 0x7F800000u) == 0x7F800000u) {  // overflow / Inf / NaN -> +-Fmax
        r = (r & 0x80000000u) | kFltMax;
        c.fcr31 |= (flags & kFpuO) ? kFpuO : 0;
    } else if ((r & 0x7F800000u) == 0 && (r & 0x007FFFFFu) != 0) {  // denormal -> signed zero
        r &= 0x80000000u;
        c.fcr31 |= kFpuU;
    }
    return r;
}
static u32 fp_add(EeCpu& c, u32 a, u32 b) {
    return fp_fix(c, fp_to_bits(fp_in(a) + fp_in(b)), kFpuO);
}
static u32 fp_sub(EeCpu& c, u32 a, u32 b) {
    return fp_fix(c, fp_to_bits(fp_in(a) - fp_in(b)), kFpuO);
}
static u32 fp_mul(EeCpu& c, u32 a, u32 b) {
    return fp_fix(c, fp_to_bits(fp_in(a) * fp_in(b)), kFpuO);
}
static u32 fp_div(EeCpu& c, u32 a, u32 b) {
    if ((b & 0x7F800000u) == 0) {  // divide by zero / denormal
        c.fcr31 |= ((a & 0x7F800000u) == 0) ? kFpuI : kFpuD;
        return ((a ^ b) & 0x80000000u) | kFltMax;
    }
    return fp_fix(c, fp_to_bits(fp_in(a) / fp_in(b)), kFpuO);
}
static u32 fp_sqrt(EeCpu& c, u32 b) {
    if ((b & 0x7F800000u) == 0) return 0u;  // zero / denormal -> +0.0
    if (b & 0x80000000u) c.fcr31 |= kFpuI;  // R5900 sets I and computes sqrt(|ft|)
    return fp_fix(c, fp_to_bits(std::sqrt(std::fabs(fp_in(b)))), kFpuO);
}
static u32 fp_rsqrt(EeCpu& c, u32 a, u32 b) {
    if ((b & 0x7F800000u) == 0) {  // denominator is zero / denormal
        c.fcr31 |= ((a & 0x7F800000u) == 0) ? kFpuI : kFpuD;
        return (a & 0x80000000u) | kFltMax;
    }
    if (b & 0x80000000u) c.fcr31 |= kFpuI;  // R5900 sets I and computes fs / sqrt(|ft|)
    return fp_fix(c, fp_to_bits(fp_in(a) / std::sqrt(std::fabs(fp_in(b)))), kFpuO);
}
static inline f32 fmax_arg(f32 a, f32 b) {
    // PS2 MAX.S/MIN.S returns the second operand when either is NaN.
    if (std::isnan(a) || std::isnan(b)) return b;
    return a > b ? a : b;
}
static inline f32 fmin_arg(f32 a, f32 b) {
    if (std::isnan(a) || std::isnan(b)) return b;
    return a < b ? a : b;
}
static u32 fp_max(EeCpu& c, u32 a, u32 b) { (void)c; return fp_to_bits(fmax_arg(fp_in(a), fp_in(b))); }
static u32 fp_min(EeCpu& c, u32 a, u32 b) { (void)c; return fp_to_bits(fmin_arg(fp_in(a), fp_in(b))); }

static u32 cvt_w_s(EeCpu& c, u32 a) {
    // R5900 EE FPU only supports round-toward-zero (truncation) and saturates at +-2^31.
    (void)c;
    if ((a & 0x7F800000u) >= 0x4F000000u)
        return (a & 0x80000000u) ? 0x80000000u : 0x7FFFFFFFu;
    return (u32)(s32)fp_in(a);
}

static void do_lwc1(EeCpu& c, u32 insn, u32 cur) {
    u32 addr = gpr32(c, EE_RS(insn)) + EE_SIMM(insn);
    c.fpr[EE_FT(insn)] = r32(c, addr);
}
static void do_swc1(EeCpu& c, u32 insn, u32 cur) {
    u32 addr = gpr32(c, EE_RS(insn)) + EE_SIMM(insn);
    w32(c, addr, c.fpr[EE_FT(insn)]);
}

static void cop1_s(EeCpu& c, u32 insn) {
    u32 fs = EE_FS(insn), ft = EE_FT(insn), fd = EE_FD(insn), fn = EE_FN(insn);
    u32 a = c.fpr[fs], b = c.fpr[ft];
    switch (fn) {
        case 0x00: c.fpr[fd] = fp_add(c, a, b); break;                       // ADD.S
        case 0x01: c.fpr[fd] = fp_sub(c, a, b); break;                       // SUB.S
        case 0x02: c.fpr[fd] = fp_mul(c, a, b); break;                       // MUL.S
        case 0x03: c.fpr[fd] = fp_div(c, a, b); break;                       // DIV.S
        case 0x04: c.fpr[fd] = fp_sqrt(c, b); break;                         // SQRT.S fd, ft
        case 0x05: c.fpr[fd] = a & 0x7FFFFFFF; break;                        // ABS.S
        case 0x06: c.fpr[fd] = a; break;                                     // MOV.S
        case 0x07: c.fpr[fd] = a ^ 0x80000000; break;                        // NEG.S
        case 0x16: c.fpr[fd] = fp_rsqrt(c, a, b); break;                     // RSQRT.S fd, fs, ft
        case 0x18: c.fpu_acc = fp_add(c, a, b); break;                       // ADDA.S
        case 0x19: c.fpu_acc = fp_sub(c, a, b); break;                       // SUBA.S
        case 0x1A: c.fpu_acc = fp_mul(c, a, b); break;                       // MULA.S
        case 0x1C: c.fpr[fd] = fp_add(c, c.fpu_acc, fp_mul(c, a, b)); break; // MADD.S
        case 0x1D: c.fpr[fd] = fp_sub(c, c.fpu_acc, fp_mul(c, a, b)); break; // MSUB.S: ACC - fs*ft
        case 0x1E: c.fpu_acc = fp_add(c, c.fpu_acc, fp_mul(c, a, b)); break; // MADDA.S
        case 0x1F: c.fpu_acc = fp_sub(c, c.fpu_acc, fp_mul(c, a, b)); break; // MSUBA.S: ACC - fs*ft
        case 0x24: c.fpr[fd] = cvt_w_s(c, a); break;                         // CVT.W.S
        case 0x28: c.fpr[fd] = fp_max(c, a, b); break;                       // MAX.S
        case 0x29: c.fpr[fd] = fp_min(c, a, b); break;                       // MIN.S
        case 0x30: fp_set_cond(c, false); break;                             // C.F.S
        case 0x32: fp_set_cond(c, fp_in(a) == fp_in(b)); break;              // C.EQ.S
        case 0x34: fp_set_cond(c, fp_in(a) < fp_in(b)); break;               // C.LT.S
        case 0x36: fp_set_cond(c, fp_in(a) <= fp_in(b)); break;              // C.LE.S
        default: c.sys->logf("[ee] unknown COP1.S funct %02x at %08x\n", fn, c.pc); break;
    }
}

static void cop1_w(EeCpu& c, u32 insn) {
    u32 fs = EE_FS(insn), fd = EE_FD(insn), fn = EE_FN(insn);
    if (fn == 0x20) {  // CVT.S.W
        c.fpr[fd] = fp_to_bits((f32)(s32)c.fpr[fs]);
    } else {
        c.sys->logf("[ee] unknown COP1.W funct %02x at %08x\n", fn, c.pc);
    }
}

static void do_cop0(EeCpu& c, u32 insn, u32 cur, Flow& f) {
    u32 rs = EE_RS(insn), rt = EE_RT(insn), rd = EE_RD(insn);
    switch (rs) {
        case 0x00:  // MFC0
            set_gpr32(c, rt, (rd == 9 && c.sys) ? c.sys->cop0_count_read() : c.cop0[rd]);
            break;
        case 0x04:  // MTC0
            c.cop0[rd] = gpr32(c, rt);
            if (rd == 9 && c.sys) c.sys->cop0_count_write(c.cop0[rd]);
            break;
        case 0x10: {  // CO=1
            u32 fn = EE_FN(insn);
            switch (fn) {
                case 0x18: {  // ERET
                    u32 status = c.cop0[12];
                    u32 epc;
                    if (status & 4) { epc = c.cop0[30]; c.cop0[12] &= ~4u; }  // ErrorEPC, clear ERL
                    else { epc = c.cop0[14]; c.cop0[12] &= ~2u; }             // EPC, clear EXL
                    f.jump_now = true;
                    f.jump_target = epc;
                    break;
                }
                case 0x38: c.cop0[12] |= 0x10000u; break;   // EI: EIE = 1
                case 0x39: c.cop0[12] &= ~0x10000u; break;  // DI: EIE = 0
                case 0x01: case 0x02: case 0x06: case 0x08:
                    // TLB operations: the machine uses a flat memory map, keep registers coherent.
                    if (c.sys) c.sys->logf("[ee] COP0 TLB op %02x at %08x\n", fn, cur);
                    break;
                default: break;
            }
            break;
        }
        default:
            break;
    }
}

static void do_cop1(EeCpu& c, u32 insn, u32 cur, Flow& f) {
    u32 fmt = EE_RS(insn);
    switch (fmt) {
        case 0x00:  // MFC1
            set_gpr32(c, EE_RT(insn), c.fpr[EE_FS(insn)]);
            break;
        case 0x02: {  // CFC1
            u32 fs = EE_FS(insn);
            u32 v = fs == 31 ? c.fcr31 : (fs == 0 ? c.fcr0 : 0);
            set_gpr32(c, EE_RT(insn), v);
            break;
        }
        case 0x04:  // MTC1
            c.fpr[EE_FS(insn)] = gpr32(c, EE_RT(insn));
            break;
        case 0x06: {  // CTC1
            u32 fs = EE_FS(insn);
            if (fs == 31) c.fcr31 = gpr32(c, EE_RT(insn)) & 0x0183FFFFu;
            break;
        }
        case 0x08: {  // BC1F/T/FL/TL
            u32 rt = EE_RT(insn);
            bool cond = fp_cond(c);
            bool taken = (rt & 1) ? cond : !cond;
            bool likely = (rt & 2) != 0;
            branch_cond(f, cur, EE_SIMM(insn), taken, likely);
            break;
        }
        case 0x10: cop1_s(c, insn); break;
        case 0x14: cop1_w(c, insn); break;
        default: c.sys->logf("[ee] unknown COP1 fmt %02x at %08x\n", fmt, cur); break;
    }
}

static void do_special(EeCpu& c, u32 insn, u32 cur, Flow& f) {
    u32 rs = EE_RS(insn), rt = EE_RT(insn), rd = EE_RD(insn), sa = EE_SA(insn), fn = EE_FN(insn);
    switch (fn) {
        case 0x00: set_gpr32(c, rd, (u32)(gpr32(c, rt) << sa)); break;                    // SLL
        case 0x02: set_gpr32(c, rd, (u32)(gpr32(c, rt) >> sa)); break;                    // SRL
        case 0x03: set_gpr32(c, rd, (u32)((s32)gpr32(c, rt) >> sa)); break;               // SRA
        case 0x04: set_gpr32(c, rd, (u32)(gpr32(c, rt) << (gpr32(c, rs) & 31))); break;   // SLLV
        case 0x06: set_gpr32(c, rd, (u32)(gpr32(c, rt) >> (gpr32(c, rs) & 31))); break;   // SRLV
        case 0x07: set_gpr32(c, rd, (u32)((s32)gpr32(c, rt) >> (gpr32(c, rs) & 31))); break; // SRAV
        case 0x08:  // JR
            f.branch_taken = true; f.target = gpr32(c, rs); break;
        case 0x09: {  // JALR
            u32 t = gpr32(c, rs);
            set_gpr32(c, rd, cur + 8);
            f.branch_taken = true; f.target = t;
            break;
        }
        case 0x0A: if (gpr64(c, rt) == 0) set_gpr64(c, rd, gpr64(c, rs)); break;  // MOVZ
        case 0x0B: if (gpr64(c, rt) != 0) set_gpr64(c, rd, gpr64(c, rs)); break;  // MOVN
        case 0x0C: ee_syscall(c, cur); break;                                      // SYSCALL
        case 0x0D: ee_break(c, cur); break;                                        // BREAK
        case 0x0F: break;                                                          // SYNC
        case 0x10: set_gpr64(c, rd, c.hi[0]); break;                               // MFHI
        case 0x11: c.hi[0] = gpr64(c, rs); break;                                  // MTHI
        case 0x12: set_gpr64(c, rd, c.lo[0]); break;                               // MFLO
        case 0x13: c.lo[0] = gpr64(c, rs); break;                                  // MTLO
        case 0x14: set_gpr64(c, rd, gpr64(c, rt) << (gpr32(c, rs) & 63)); break;   // DSLLV
        case 0x16: set_gpr64(c, rd, gpr64(c, rt) >> (gpr32(c, rs) & 63)); break;   // DSRLV
        case 0x17: set_gpr64(c, rd, (u64)((s64)gpr64(c, rt) >> (gpr32(c, rs) & 63))); break;  // DSRAV
        case 0x18: {  // MULT
            s64 res = (s64)(s32)gpr32(c, rs) * (s64)(s32)gpr32(c, rt);
            c.lo[0] = sext32to64((u32)res);
            c.hi[0] = sext32to64((u32)((u64)res >> 32));
            if (rd) set_gpr64(c, rd, c.lo[0]);
            break;
        }
        case 0x19: {  // MULTU
            u64 res = (u64)gpr32(c, rs) * (u64)gpr32(c, rt);
            c.lo[0] = sext32to64((u32)res);
            c.hi[0] = sext32to64((u32)(res >> 32));
            if (rd) set_gpr64(c, rd, c.lo[0]);
            break;
        }
        case 0x1A: {  // DIV
            s32 a = (s32)gpr32(c, rs), b = (s32)gpr32(c, rt);
            if ((u32)a == 0x80000000u && (u32)b == 0xFFFFFFFFu) {
                c.lo[0] = sext32to64(0x80000000u); c.hi[0] = 0;
            } else if (b != 0) {
                c.lo[0] = sext32to64((u32)(a / b)); c.hi[0] = sext32to64((u32)(a % b));
            } else {
                c.lo[0] = sext32to64(a < 0 ? 1u : 0xFFFFFFFFu); c.hi[0] = sext32to64((u32)a);
            }
            // Note: DIV/DIVU on the R5900 do not write rd (unlike MULT/MULTU).
            break;
        }
        case 0x1B: {  // DIVU
            u32 a = gpr32(c, rs), b = gpr32(c, rt);
            if (b != 0) {
                c.lo[0] = sext32to64(a / b); c.hi[0] = sext32to64(a % b);
            } else {
                c.lo[0] = sext32to64(0xFFFFFFFFu); c.hi[0] = sext32to64(a);
            }
            break;
        }
        case 0x20: set_gpr32(c, rd, gpr32(c, rs) + gpr32(c, rt)); break;              // ADD
        case 0x21: set_gpr32(c, rd, gpr32(c, rs) + gpr32(c, rt)); break;              // ADDU
        case 0x22: set_gpr32(c, rd, gpr32(c, rs) - gpr32(c, rt)); break;              // SUB
        case 0x23: set_gpr32(c, rd, gpr32(c, rs) - gpr32(c, rt)); break;              // SUBU
        case 0x24: set_gpr64(c, rd, gpr64(c, rs) & gpr64(c, rt)); break;              // AND (64-bit)
        case 0x25: set_gpr64(c, rd, gpr64(c, rs) | gpr64(c, rt)); break;              // OR
        case 0x26: set_gpr64(c, rd, gpr64(c, rs) ^ gpr64(c, rt)); break;              // XOR
        case 0x27: set_gpr64(c, rd, ~(gpr64(c, rs) | gpr64(c, rt))); break;           // NOR
        case 0x28: set_gpr64(c, rd, c.sa); break;                                     // MFSA
        case 0x29: c.sa = gpr32(c, rs) & 0xF; break;                                  // MTSA
        case 0x2A: set_gpr64(c, rd, (s64)gpr64(c, rs) < (s64)gpr64(c, rt) ? 1 : 0); break;   // SLT
        case 0x2B: set_gpr64(c, rd, gpr64(c, rs) < gpr64(c, rt) ? 1 : 0); break;             // SLTU
        case 0x2C: set_gpr64(c, rd, gpr64(c, rs) + gpr64(c, rt)); break;              // DADD
        case 0x2D: set_gpr64(c, rd, gpr64(c, rs) + gpr64(c, rt)); break;              // DADDU
        case 0x2E: set_gpr64(c, rd, gpr64(c, rs) - gpr64(c, rt)); break;              // DSUB
        case 0x2F: set_gpr64(c, rd, gpr64(c, rs) - gpr64(c, rt)); break;              // DSUBU
        case 0x30: if ((s64)gpr64(c, rs) >= (s64)gpr64(c, rt)) { c.stop |= kStopTrap; c.stop_pc = cur; } break;   // TGE
        case 0x31: if (gpr64(c, rs) >= gpr64(c, rt)) { c.stop |= kStopTrap; c.stop_pc = cur; } break;            // TGEU
        case 0x32: if ((s64)gpr64(c, rs) < (s64)gpr64(c, rt)) { c.stop |= kStopTrap; c.stop_pc = cur; } break;    // TLT
        case 0x33: if (gpr64(c, rs) < gpr64(c, rt)) { c.stop |= kStopTrap; c.stop_pc = cur; } break;             // TLTU
        case 0x34: if (gpr64(c, rs) == gpr64(c, rt)) { c.stop |= kStopTrap; c.stop_pc = cur; } break;            // TEQ
        case 0x36: if (gpr64(c, rs) != gpr64(c, rt)) { c.stop |= kStopTrap; c.stop_pc = cur; } break;            // TNE
        case 0x38: set_gpr64(c, rd, gpr64(c, rt) << sa); break;                       // DSLL
        case 0x3A: set_gpr64(c, rd, gpr64(c, rt) >> sa); break;                       // DSRL
        case 0x3B: set_gpr64(c, rd, (u64)((s64)gpr64(c, rt) >> sa)); break;           // DSRA
        case 0x3C: set_gpr64(c, rd, gpr64(c, rt) << (sa + 32)); break;                // DSLL32
        case 0x3E: set_gpr64(c, rd, gpr64(c, rt) >> (sa + 32)); break;                // DSRL32
        case 0x3F: set_gpr64(c, rd, (u64)((s64)gpr64(c, rt) >> (sa + 32))); break;    // DSRA32
        default: c.sys->logf("[ee] unknown SPECIAL funct %02x at %08x\n", fn, cur); break;
    }
}

static void do_regimm(EeCpu& c, u32 insn, u32 cur, Flow& f) {
    u32 rs = EE_RS(insn), rt = EE_RT(insn);
    s64 v = (s64)gpr64(c, rs);
    u64 uv = gpr64(c, rs);
    switch (rt) {
        case 0x00: case 0x02: case 0x10: case 0x12: {  // BLTZ / BLTZL / BLTZAL / BLTZALL
            bool link = (rt & 0x10) != 0, likely = (rt & 0x02) != 0;
            if (link) set_gpr32(c, 31, cur + 8);
            branch_cond(f, cur, EE_SIMM(insn), v < 0, likely);
            break;
        }
        case 0x01: case 0x03: case 0x11: case 0x13: {  // BGEZ variants
            bool link = (rt & 0x10) != 0, likely = (rt & 0x02) != 0;
            if (link) set_gpr32(c, 31, cur + 8);
            branch_cond(f, cur, EE_SIMM(insn), v >= 0, likely);
            break;
        }
        case 0x08: if (v >= (s64)(s32)EE_SIMM(insn)) { c.stop |= kStopTrap; c.stop_pc = cur; } break;   // TGEI
        case 0x09: if (uv >= (u64)(s64)(s32)EE_SIMM(insn)) { c.stop |= kStopTrap; c.stop_pc = cur; } break;  // TGEIU
        case 0x0A: if (v < (s64)(s32)EE_SIMM(insn)) { c.stop |= kStopTrap; c.stop_pc = cur; } break;    // TLTI
        case 0x0B: if (uv < (u64)(s64)(s32)EE_SIMM(insn)) { c.stop |= kStopTrap; c.stop_pc = cur; } break;   // TLTIU
        case 0x0C: if (v == (s64)(s32)EE_SIMM(insn)) { c.stop |= kStopTrap; c.stop_pc = cur; } break;   // TEQI
        case 0x0E: if (v != (s64)(s32)EE_SIMM(insn)) { c.stop |= kStopTrap; c.stop_pc = cur; } break;   // TNEI
        case 0x18: c.sa = ((gpr32(c, rs) & 0xF) ^ (EE_IMM(insn) & 0xF)); break;                         // MTSAB
        case 0x19: c.sa = (((gpr32(c, rs) & 0x7) ^ (EE_IMM(insn) & 0x7)) << 1); break;                  // MTSAH
        default: c.sys->logf("[ee] unknown REGIMM rt %02x at %08x\n", rt, cur); break;
    }
}

static void exec_one(EeCpu& c, u32 insn, u32 cur, Flow& f) {
    reset_flow(f, cur);
    u32 op = EE_OP(insn);
    u32 rs = EE_RS(insn), rt = EE_RT(insn);
    switch (op) {
        case 0x00: do_special(c, insn, cur, f); break;
        case 0x01: do_regimm(c, insn, cur, f); break;
        case 0x02:  // J
            f.branch_taken = true;
            f.target = ((cur + 4) & 0xF0000000u) | (EE_JIMM(insn) << 2);
            break;
        case 0x03:  // JAL
            set_gpr32(c, 31, cur + 8);
            f.branch_taken = true;
            f.target = ((cur + 4) & 0xF0000000u) | (EE_JIMM(insn) << 2);
            break;
        case 0x04: branch_cond(f, cur, EE_SIMM(insn), gpr64(c, rs) == gpr64(c, rt), false); break;  // BEQ
        case 0x05: branch_cond(f, cur, EE_SIMM(insn), gpr64(c, rs) != gpr64(c, rt), false); break;  // BNE
        case 0x06: branch_cond(f, cur, EE_SIMM(insn), (s64)gpr64(c, rs) <= 0, false); break;        // BLEZ
        case 0x07: branch_cond(f, cur, EE_SIMM(insn), (s64)gpr64(c, rs) > 0, false); break;         // BGTZ
        case 0x08: set_gpr32(c, rt, gpr32(c, rs) + EE_SIMM(insn)); break;                           // ADDI
        case 0x09: set_gpr32(c, rt, gpr32(c, rs) + EE_SIMM(insn)); break;                           // ADDIU
        case 0x0A: set_gpr64(c, rt, (s64)gpr64(c, rs) < (s64)(s32)EE_SIMM(insn) ? 1 : 0); break;     // SLTI
        case 0x0B: set_gpr64(c, rt, gpr64(c, rs) < (u64)(s64)(s32)EE_SIMM(insn) ? 1 : 0); break;     // SLTIU
        case 0x0C: if (rt) c.gpr[rt][0] = gpr64(c, rs) & (u64)EE_IMM(insn); break;                  // ANDI
        case 0x0D: if (rt) c.gpr[rt][0] = gpr64(c, rs) | (u64)EE_IMM(insn); break;                  // ORI
        case 0x0E: if (rt) c.gpr[rt][0] = gpr64(c, rs) ^ (u64)EE_IMM(insn); break;                  // XORI
        case 0x0F: set_gpr32(c, rt, EE_IMM(insn) << 16); break;                                     // LUI
        case 0x10: do_cop0(c, insn, cur, f); break;
        case 0x11: do_cop1(c, insn, cur, f); break;
        case 0x12: {  // COP2: VU0 macro mode
            if (EE_RS(insn) == 0x08) {  // BC2F / BC2T / BC2FL / BC2TL
                u32 brt = EE_RT(insn);
                bool cond = ((c.vu0.vpu_stat >> 8) & 1) != 0;
                bool taken = (brt & 1) ? cond : !cond;
                branch_cond(f, cur, EE_SIMM(insn), taken, (brt & 2) != 0);
            } else {
                ee_cop2(c, insn);
            }
            break;
        }
        case 0x14: branch_cond(f, cur, EE_SIMM(insn), gpr64(c, rs) == gpr64(c, rt), true); break;   // BEQL
        case 0x15: branch_cond(f, cur, EE_SIMM(insn), gpr64(c, rs) != gpr64(c, rt), true); break;   // BNEL
        case 0x16: branch_cond(f, cur, EE_SIMM(insn), (s64)gpr64(c, rs) <= 0, true); break;         // BLEZL
        case 0x17: branch_cond(f, cur, EE_SIMM(insn), (s64)gpr64(c, rs) > 0, true); break;          // BGTZL
        case 0x18: set_gpr64(c, rt, gpr64(c, rs) + (s64)(s32)EE_SIMM(insn)); break;                 // DADDI
        case 0x19: set_gpr64(c, rt, gpr64(c, rs) + (s64)(s32)EE_SIMM(insn)); break;                 // DADDIU
        case 0x1A: {  // LDL
            u32 addr = gpr32(c, rs) + EE_SIMM(insn);
            u32 sh = addr & 7;
            u64 mem = r64(c, addr & ~7u);
            if (rt) c.gpr[rt][0] = (gpr64(c, rt) & kLdlMask[sh]) | (mem << kLdlShift[sh]);
            break;
        }
        case 0x1B: {  // LDR
            u32 addr = gpr32(c, rs) + EE_SIMM(insn);
            u32 sh = addr & 7;
            u64 mem = r64(c, addr & ~7u);
            if (rt) c.gpr[rt][0] = (gpr64(c, rt) & kLdrMask[sh]) | (mem >> kLdrShift[sh]);
            break;
        }
        case 0x1C: ee_mmi(c, insn); break;
        case 0x1E: {  // LQ
            u32 addr = gpr32(c, rs) + EE_SIMM(insn);
            u64 lo, hi;
            c.sys->bus.read128(addr, lo, hi);
            set_gpr128(c, rt, lo, hi);
            break;
        }
        case 0x1F: {  // SQ
            u32 addr = gpr32(c, rs) + EE_SIMM(insn);
            c.sys->bus.write128(addr, c.gpr[rt][0], c.gpr[rt][1]);
            break;
        }
        case 0x20: set_gpr64(c, rt, (u64)(s64)(s8)r8(c, gpr32(c, rs) + EE_SIMM(insn))); break;      // LB
        case 0x21: set_gpr64(c, rt, (u64)(s64)(s16)r16(c, gpr32(c, rs) + EE_SIMM(insn))); break;    // LH
        case 0x22: {  // LWL
            u32 addr = gpr32(c, rs) + EE_SIMM(insn);
            u32 sh = addr & 3;
            u32 mem = r32(c, addr & ~3u);
            if (rt) c.gpr[rt][0] = sext32to64((gpr32(c, rt) & kLwlMask[sh]) | (mem << kLwlShift[sh]));
            break;
        }
        case 0x23: set_gpr64(c, rt, (u64)(s64)(s32)r32(c, gpr32(c, rs) + EE_SIMM(insn))); break;    // LW
        case 0x24: set_gpr64(c, rt, (u64)r8(c, gpr32(c, rs) + EE_SIMM(insn))); break;               // LBU
        case 0x25: set_gpr64(c, rt, (u64)r16(c, gpr32(c, rs) + EE_SIMM(insn))); break;              // LHU
        case 0x26: {  // LWR
            u32 addr = gpr32(c, rs) + EE_SIMM(insn);
            u32 sh = addr & 3;
            u32 mem = r32(c, addr & ~3u);
            mem = (gpr32(c, rt) & kLwrMask[sh]) | (mem >> kLwrShift[sh]);
            if (rt) {
                if (sh == 0) c.gpr[rt][0] = sext32to64(mem);
                else c.gpr[rt][0] = (gpr64(c, rt) & 0xFFFFFFFF00000000ULL) | mem;
            }
            break;
        }
        case 0x27: set_gpr64(c, rt, (u64)r32(c, gpr32(c, rs) + EE_SIMM(insn))); break;              // LWU
        case 0x28: w8(c, gpr32(c, rs) + EE_SIMM(insn), (u8)gpr32(c, rt)); break;                    // SB
        case 0x29: c.sys->bus.write16(gpr32(c, rs) + EE_SIMM(insn), (u16)gpr32(c, rt)); break;      // SH
        case 0x2A: {  // SWL
            u32 addr = gpr32(c, rs) + EE_SIMM(insn);
            u32 sh = addr & 3;
            u32 mem = r32(c, addr & ~3u);
            w32(c, addr & ~3u, (gpr32(c, rt) >> kLwlShift[sh]) | (mem & kSwlMask[sh]));
            break;
        }
        case 0x2B: w32(c, gpr32(c, rs) + EE_SIMM(insn), gpr32(c, rt)); break;                       // SW
        case 0x2C: {  // SDL
            u32 addr = gpr32(c, rs) + EE_SIMM(insn);
            u32 sh = addr & 7;
            u64 mem = r64(c, addr & ~7u);
            mem = (gpr64(c, rt) >> kLdlShift[sh]) | (mem & kSdlMask[sh]);
            w64(c, addr & ~7u, mem);
            break;
        }
        case 0x2D: {  // SDR
            u32 addr = gpr32(c, rs) + EE_SIMM(insn);
            u32 sh = addr & 7;
            u64 mem = r64(c, addr & ~7u);
            mem = (gpr64(c, rt) << kLdrShift[sh]) | (mem & kSdrMask[sh]);
            w64(c, addr & ~7u, mem);
            break;
        }
        case 0x2E: {  // SWR
            u32 addr = gpr32(c, rs) + EE_SIMM(insn);
            u32 sh = addr & 3;
            u32 mem = r32(c, addr & ~3u);
            w32(c, addr & ~3u, (gpr32(c, rt) << kLwrShift[sh]) | (mem & kSwrMask[sh]));
            break;
        }
        case 0x2F: break;  // CACHE
        case 0x31: do_lwc1(c, insn, cur); break;
        case 0x33: break;  // PREF
        case 0x36: {  // LQC2
            u32 addr = gpr32(c, rs) + EE_SIMM(insn);
            u64 lo, hi;
            c.sys->bus.read128(addr, lo, hi);
            // LQC2 loads 128 bits into a VF register: 4 x 32-bit lanes, little-endian.
            // VF0 is hardwired to (0, 0, 0, 1.0): the read happens, the write does not.
            u32 ft = EE_FT(insn);
            if (ft) {
                c.vu0.vf[ft][0] = (u32)lo; c.vu0.vf[ft][1] = (u32)(lo >> 32);
                c.vu0.vf[ft][2] = (u32)hi; c.vu0.vf[ft][3] = (u32)(hi >> 32);
            }
            break;
        }
        case 0x37: set_gpr64(c, rt, r64(c, gpr32(c, rs) + EE_SIMM(insn))); break;                   // LD
        case 0x39: do_swc1(c, insn, cur); break;
        case 0x3E: {  // SQC2
            u32 addr = gpr32(c, rs) + EE_SIMM(insn);
            u32 ft = EE_FT(insn);
            u64 lo = (u64)c.vu0.vf[ft][0] | ((u64)c.vu0.vf[ft][1] << 32);
            u64 hi = (u64)c.vu0.vf[ft][2] | ((u64)c.vu0.vf[ft][3] << 32);
            c.sys->bus.write128(addr, lo, hi);
            break;
        }
        case 0x3F: w64(c, gpr32(c, rs) + EE_SIMM(insn), gpr64(c, rt)); break;                       // SD
        default:
            c.sys->logf("[ee] unknown opcode %02x (%08x) at %08x\n", op, insn, cur);
            c.stop |= kStopError; c.stop_pc = cur;
            break;
    }
}

}  // namespace

// Small PC history ring for diagnosing guest jumps to bogus addresses.
// Enabled only by diagnostic tools (manta_autotest), so normal runs pay nothing.
static const int kPcHistSize = 256;
static u32 g_pc_hist[kPcHistSize];
static u32 g_pc_hist_meta[kPcHistSize];
static u32 g_pc_hist_pos = 0;
static u32 g_pc_hist_count = 0;
static bool g_pc_hist_on = false;

void ee_pc_hist_enable(bool on) {
    g_pc_hist_on = on;
    g_pc_hist_pos = 0;
    g_pc_hist_count = 0;
}

bool ee_pc_hist_active() { return g_pc_hist_on; }

int ee_pc_hist_get(u32* pcs, u32* meta, int max) {
    if (!pcs || max <= 0) return 0;
    const u32 n = g_pc_hist_count < (u32)kPcHistSize ? g_pc_hist_count : (u32)kPcHistSize;
    const int out = ((u32)max < n) ? max : (int)n;
    const u32 first = (g_pc_hist_pos + (u32)kPcHistSize - n) % (u32)kPcHistSize;
    for (int i = 0; i < out; i++) {
        const u32 idx = (first + (u32)(n - (u32)out) + (u32)i) % (u32)kPcHistSize;
        pcs[i] = g_pc_hist[idx];
        if (meta) meta[i] = g_pc_hist_meta[idx];
    }
    return out;
}

static bool opmix_enabled() {
    static const bool on = [] {
        const char* e = std::getenv("MANTA_OPMIX");
        return e && e[0] == '1';
    }();
    return on;
}
static u64 g_opmix[64];
static u64 g_opmix_fn[64];
static u64 g_opmix_cop1[2048];
static u64 g_opmix_cop2[64];
static u64 g_opmix_mmi[64];
static u64 g_hot_pc_cnt[1 << 16];
static u32 g_hot_pc_addr[1 << 16];
static u32 g_hot_pc_insn[1 << 16];
static void opmix_note(u32 insn, u32 cur) {
    u32 op = EE_OP(insn);
    g_opmix[op]++;
    if (op == 0x00) g_opmix_fn[EE_FN(insn)]++;
    else if (op == 0x11) g_opmix_cop1[(EE_RS(insn) << 6) | EE_FN(insn)]++;
    else if (op == 0x12) g_opmix_cop2[EE_FN(insn) & 63]++;
    else if (op == 0x1C) g_opmix_mmi[EE_RS(insn)]++;
    u32 h = ((cur >> 2) * 2654435761u) >> 16;
    if (g_hot_pc_cnt[h] == 0) { g_hot_pc_addr[h] = cur; g_hot_pc_insn[h] = insn; }
    g_hot_pc_cnt[h]++;
}

// Sampling time profiler by guest PC (`MANTA_PROF_PC=1`): every 256 interpreter steps the
// host TSC delta is charged to the previous sampled PC. Dumped together with the opcode mix.
static bool profpc_enabled() {
    static const bool on = [] {
        const char* e = std::getenv("MANTA_PROF_PC");
        return e && e[0] == '1';
    }();
    return on;
}
static inline u64 profpc_tsc() {
#if defined(_MSC_VER) && (defined(_M_X64) || defined(_M_IX86))
    return __rdtsc();
#elif (defined(__GNUC__) || defined(__clang__)) && (defined(__x86_64__) || defined(__i386__))
    return __builtin_ia32_rdtsc();
#else
    return (u64)std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
#endif
}
static u64 g_profpc_cycles[1 << 16];
static u32 g_profpc_addr[1 << 16];
static u64 g_profpc_op[64];
static u64 g_profpc_fn[64];
static u32 g_profpc_last_pc = 0;
static u32 g_profpc_last_op = 0, g_profpc_last_fn = 0;
static u64 g_profpc_last_tsc = 0;
static u32 g_profpc_countdown = 0;
static u64 g_profpc_total = 0;
static inline void profpc_sample(u32 cur, u32 insn) {
    if (g_profpc_countdown == 0) {
        u64 t = profpc_tsc();
        if (g_profpc_last_tsc) {
            u64 dt = t - g_profpc_last_tsc;
            u32 h = ((g_profpc_last_pc >> 2) * 2654435761u) >> 16;
            if (g_profpc_cycles[h] == 0) g_profpc_addr[h] = g_profpc_last_pc;
            g_profpc_cycles[h] += dt;
            g_profpc_op[g_profpc_last_op & 63] += dt;
            if (g_profpc_last_op == 0x00) g_profpc_fn[g_profpc_last_fn & 63] += dt;
            g_profpc_total += dt;
        }
        g_profpc_last_tsc = t;
        g_profpc_last_pc = cur;
        g_profpc_last_op = EE_OP(insn);
        g_profpc_last_fn = EE_FN(insn);
        g_profpc_countdown = 255;
    } else {
        g_profpc_countdown--;
    }
}
void ee_opmix_dump() {
    ee_jit_prof_dump();
    if (!opmix_enabled() && !profpc_enabled()) return;
    static const char* kOp[0x40] = {
        "SP", "REGIMM", "J", "JAL", "BEQ", "BNE", "BLEZ", "BGTZ", "ADDI", "ADDIU", "SLTI", "SLTIU",
        "ANDI", "ORI", "XORI", "LUI", "COP0", "COP1", "COP2", "?13", "BEQL", "BNEL", "BLEZL", "BGTZL",
        "DADDI", "DADDIU", "LDL", "LDR", "MMI", "?1D", "LQ", "SQ", "LB", "LH", "LWL", "LW", "LBU", "LHU",
        "LWR", "LWU", "SB", "SH", "SWL", "SW", "SDL", "SDR", "SWR", "CACHE", "?30", "LWC1", "?32", "PREF",
        "?34", "?35", "LQC2", "LD", "?38", "SWC1", "?3A", "?3B", "?3C", "?3D", "SQC2", "SD"};
    if (opmix_enabled()) {
    std::fprintf(stderr, "[opmix] opcodes:");
    for (int i = 0; i < 64; i++)
        if (g_opmix[i]) std::fprintf(stderr, " %s=%llu", kOp[i], (unsigned long long)g_opmix[i]);
    std::fprintf(stderr, "\n[opmix] SPECIAL:");
    for (int i = 0; i < 64; i++)
        if (g_opmix_fn[i]) std::fprintf(stderr, " %02x=%llu", i, (unsigned long long)g_opmix_fn[i]);
    std::fprintf(stderr, "\n[opmix] COP1:");
    for (int i = 0; i < 2048; i++)
        if (g_opmix_cop1[i]) std::fprintf(stderr, " %03x=%llu", i, (unsigned long long)g_opmix_cop1[i]);
    std::fprintf(stderr, "\n[opmix] COP2(fn/rs):");
    for (int i = 0; i < 64; i++)
        if (g_opmix_cop2[i]) std::fprintf(stderr, " %02x=%llu", i, (unsigned long long)g_opmix_cop2[i]);
    std::fprintf(stderr, "\n[opmix] MMI(rs):");
    for (int i = 0; i < 64; i++)
        if (g_opmix_mmi[i]) std::fprintf(stderr, " %02x=%llu", i, (unsigned long long)g_opmix_mmi[i]);
    std::fprintf(stderr, "\n[opmix] hot PCs:");
    for (int n = 0; n < 16; n++) {
        u64 best = 0; u32 bi = 0;
        for (u32 i = 0; i < (1u << 16); i++)
            if (g_hot_pc_cnt[i] > best) { best = g_hot_pc_cnt[i]; bi = i; }
        if (!best) break;
        std::fprintf(stderr, " %08x:%08x=%llu", g_hot_pc_addr[bi], g_hot_pc_insn[bi], (unsigned long long)best);
        g_hot_pc_cnt[bi] = 0;
    }
    std::fprintf(stderr, "\n[opmix] mem: slow_rd(ram=%llu scr=%llu vu=%llu bios=%llu io=%llu) slow_wr(ram=%llu scr=%llu vu=%llu io=%llu) slow128(rd=%llu wr=%llu)\n",
                 (unsigned long long)g_diag_slow_rd_ram, (unsigned long long)g_diag_slow_rd_scratch,
                 (unsigned long long)g_diag_slow_rd_vu, (unsigned long long)g_diag_slow_rd_bios,
                 (unsigned long long)g_diag_slow_rd_io, (unsigned long long)g_diag_slow_wr_ram,
                 (unsigned long long)g_diag_slow_wr_scratch, (unsigned long long)g_diag_slow_wr_vu,
                 (unsigned long long)g_diag_slow_wr_io, (unsigned long long)g_diag_slow128_rd,
                 (unsigned long long)g_diag_slow128_wr);
    std::fprintf(stderr, "[opmix] io_rd_pages:");
    for (int i = 0; i < 256; i++)
        if (g_diag_io_rd_pages[i]) std::fprintf(stderr, " %03x000=%u", i, g_diag_io_rd_pages[i]);
    std::fprintf(stderr, "\n[opmix] io_wr_pages:");
    for (int i = 0; i < 256; i++)
        if (g_diag_io_wr_pages[i]) std::fprintf(stderr, " %03x000=%u", i, g_diag_io_wr_pages[i]);
    std::fprintf(stderr, "\n");
    }
    if (profpc_enabled() && g_profpc_total) {
        std::fprintf(stderr, "[profpc] total_cycles=%llu top:", (unsigned long long)g_profpc_total);
        for (int n = 0; n < 16; n++) {
            u64 best = 0; u32 bi = 0;
            for (u32 i = 0; i < (1u << 16); i++)
                if (g_profpc_cycles[i] > best) { best = g_profpc_cycles[i]; bi = i; }
            if (!best) break;
            std::fprintf(stderr, " %08x=%.1f%%", g_profpc_addr[bi],
                         100.0 * (double)best / (double)g_profpc_total);
            g_profpc_cycles[bi] = 0;
        }
        std::fprintf(stderr, "\n[profpc] by opcode:");
        for (int n = 0; n < 10; n++) {
            u64 best = 0; u32 bi = 0;
            for (u32 i = 0; i < 64; i++)
                if (g_profpc_op[i] > best) { best = g_profpc_op[i]; bi = i; }
            if (!best) break;
            std::fprintf(stderr, " %s=%.1f%%", kOp[bi], 100.0 * (double)best / (double)g_profpc_total);
            g_profpc_op[bi] = 0;
        }
        std::fprintf(stderr, "\n[profpc] SPECIAL by fn:");
        for (int n = 0; n < 10; n++) {
            u64 best = 0; u32 bi = 0;
            for (u32 i = 0; i < 64; i++)
                if (g_profpc_fn[i] > best) { best = g_profpc_fn[i]; bi = i; }
            if (!best) break;
            std::fprintf(stderr, " %02x=%.1f%%", bi, 100.0 * (double)best / (double)g_profpc_total);
            g_profpc_fn[bi] = 0;
        }
        std::fprintf(stderr, "\n");
        memset(g_profpc_cycles, 0, sizeof(g_profpc_cycles));
        memset(g_profpc_op, 0, sizeof(g_profpc_op));
        memset(g_profpc_fn, 0, sizeof(g_profpc_fn));
        g_profpc_total = 0;
        g_profpc_last_tsc = 0;
    }
    memset(g_opmix, 0, sizeof(g_opmix));
    memset(g_opmix_fn, 0, sizeof(g_opmix_fn));
    memset(g_opmix_cop1, 0, sizeof(g_opmix_cop1));
    memset(g_opmix_cop2, 0, sizeof(g_opmix_cop2));
    memset(g_opmix_mmi, 0, sizeof(g_opmix_mmi));
    memset(g_hot_pc_cnt, 0, sizeof(g_hot_pc_cnt));
    g_diag_slow_rd_ram = g_diag_slow_rd_scratch = g_diag_slow_rd_vu = g_diag_slow_rd_bios = g_diag_slow_rd_io = 0;
    g_diag_slow_wr_ram = g_diag_slow_wr_scratch = g_diag_slow_wr_vu = g_diag_slow_wr_io = 0;
    g_diag_slow128_rd = g_diag_slow128_wr = 0;
    memset(g_diag_io_rd_pages, 0, sizeof(g_diag_io_rd_pages));
    memset(g_diag_io_wr_pages, 0, sizeof(g_diag_io_wr_pages));
}

void ee_step(EeCpu& c) {
    u32 cur = c.pc;
    g_dbg_pc = cur;
    if (g_pc_hist_on) {
        g_pc_hist[g_pc_hist_pos] = cur;
        g_pc_hist_meta[g_pc_hist_pos] = (c.sys->current_thread << 8) | (c.sys->in_irq ? 1u : 0u);
        g_pc_hist_pos = (g_pc_hist_pos + 1u) % (u32)kPcHistSize;
        if (g_pc_hist_count < (u32)kPcHistSize) g_pc_hist_count++;
    }
    if (c.sys->pc_hook) c.sys->pc_hook(c, cur);
    u32 insn = c.sys->bus.read32(cur);
    if (profpc_enabled()) profpc_sample(cur, insn);
    if (opmix_enabled()) opmix_note(insn, cur);
    ee_exec(c, insn, cur);
}

void ee_exec(EeCpu& c, u32 insn, u32 cur) {
    Flow f;
    bool in_delay = c.branch_pending != 0;
    if (in_delay) c.branch_pending = 0;
    u32 old_target = c.branch_target;
    exec_one(c, insn, cur, f);
    if (in_delay) {
        if (f.jump_now) { c.pc = f.jump_target; }
        else {
            if (f.branch_taken) { c.branch_pending = 1; c.branch_target = f.target; }
            c.pc = old_target;
        }
    } else if (f.jump_now) {
        c.pc = f.jump_target;
    } else {
        if (f.branch_taken) { c.branch_pending = 1; c.branch_target = f.target; }
        c.pc = f.next_pc;
    }
}

u32 ee_jit_slow(EeCpu& c, u32 insn, u32 cur) {
    Flow f;
    reset_flow(f, cur);
    exec_one(c, insn, cur, f);
    // Slow-path instructions are never control flow; COP1/COP2 branches are handled
    // separately by ee_jit_cop_branch. If one slipped through, ignore the flow.
    return c.stop;
}

bool ee_jit_cop_branch(EeCpu& c, u32 insn, u32 cur) {
    (void)cur;
    u32 op = EE_OP(insn);
    if (op == 0x11) {  // COP1 BC1x
        bool cond = fp_cond(c);
        return (EE_RT(insn) & 1) ? cond : !cond;
    }
    if (op == 0x12) {  // COP2 BC2x: VU0 macro condition flag
        bool cond = ((c.vu0.vpu_stat >> 8) & 1) != 0;
        return (EE_RT(insn) & 1) ? cond : !cond;
    }
    if (op == 0x10) {  // COP0 BC0x (rare)
        bool cond = false;
        return (EE_RT(insn) & 1) ? cond : !cond;
    }
    return false;
}

bool ee_branch_target(u32 insn, u32 cur, u32& target, bool& likely) {
    u32 op = EE_OP(insn);
    u32 rt = EE_RT(insn);
    likely = false;
    switch (op) {
        case 0x01:
            switch (rt) {
                case 0x00: case 0x01: case 0x10: case 0x11: likely = false; break;
                case 0x02: case 0x03: case 0x12: case 0x13: likely = true; break;
                default: return false;
            }
            target = cur + 4 + (EE_SIMM(insn) << 2);
            return true;
        case 0x02: case 0x03:
            target = ((cur + 4) & 0xF0000000u) | (EE_JIMM(insn) << 2);
            return true;
        case 0x04: case 0x05: case 0x06: case 0x07:
            target = cur + 4 + (EE_SIMM(insn) << 2);
            return true;
        case 0x14: case 0x15: case 0x16: case 0x17:
            likely = true;
            target = cur + 4 + (EE_SIMM(insn) << 2);
            return true;
        case 0x11:  // COP1
            if (EE_RS(insn) == 0x08) {
                target = cur + 4 + (EE_SIMM(insn) << 2);
                likely = (rt & 2) != 0;
                return true;
            }
            return false;
        case 0x12:  // COP2
            if (EE_RS(insn) == 0x08) {
                target = cur + 4 + (EE_SIMM(insn) << 2);
                likely = (rt & 2) != 0;
                return true;
            }
            return false;
        case 0x10:  // COP0
            if (EE_RS(insn) == 0x08) {
                target = cur + 4 + (EE_SIMM(insn) << 2);
                likely = (rt & 2) != 0;
                return true;
            }
            return false;
        default:
            return false;
    }
}

void ee_syscall(EeCpu& c, u32 cur) {
    c.stop |= kStopSyscall;
    c.stop_pc = cur;
}

void ee_break(EeCpu& c, u32 cur) {
    c.stop |= kStopBreak;
    c.stop_pc = cur;
}
