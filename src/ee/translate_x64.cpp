// Static recompiler: translates EE (R5900) basic blocks into x86-64 code at run time.
//
// This is the x86-64 counterpart of ee/translate.cpp (AArch64). The block model, cache,
// slow-path helper (ee_jit_slow) and block chaining (ee_jit_next) are identical; only
// the machine-code emitter differs.
//
//   1. A block is a run of guest instructions starting at a block start PC and ending at
//      a branch/jump (including its delay slot), ERET, or the block size cap.
//   2. Each block is emitted once as an x86-64 function into the JIT buffer; the block is
//      cached in a hash table keyed by PC. Nothing is patched afterwards.
//   3. Hot integer ALU, shifts, branches, jumps and aligned RAM loads/stores are emitted
//      inline. Everything else calls back into C++ (ee_jit_slow).
//   4. Block exits call ee_jit_next(cpu, next_pc, cost) which looks up the next block,
//      charges the slice budget and returns its entry (or null to yield to the dispatcher).
//
// Register convention inside generated code (both Windows x64 and SysV x64 ABIs):
//   r15 = EeCpu*   r14 = RAM base (System::bus.ram)   r13 = branch condition / target
//   rbp = 0xD0D segment bitmap   rbx/r12 = callee-saved scratch
//   rax/rcx/rdx/r8..r11 = caller-saved scratch
// The prologue saves rbx, rbp, r12..r15 and reserves 40 bytes (32-byte Windows shadow
// space + 8-byte alignment pad) so that RSP is 16-byte aligned before every C++ call.
#include "cpu.h"
#include "../system.h"

#include <cstdio>
#include <cstdlib>

#if (defined(__x86_64__) || defined(_M_X64)) && !defined(MANTA_A64_EMITTER)

#if defined(_MSC_VER)
#include <intrin.h>
#endif

extern "C" u32 ee_jit_slow_prof(EeCpu* c, u32 insn, u32 cur);

namespace {

// ---------------------------------------------------------------- condition codes
enum Cc : u8 {
    CC_B = 2,   // unsigned <  (CF=1)
    CC_AE = 3,  // unsigned >= (CF=0)
    CC_E = 4,
    CC_NE = 5,
    CC_L = 12,  // signed <
    CC_GE = 13, // signed >=
    CC_LE = 14,
    CC_G = 15,
};

// ALU opcodes in the "r/m, r" form (ModRM.reg = source, ModRM.rm = destination).
enum AluOp : u8 {
    ALU_ADD = 0x01,
    ALU_OR = 0x09,
    ALU_AND = 0x21,
    ALU_SUB = 0x29,
    ALU_XOR = 0x31,
    ALU_CMP = 0x39,
    ALU_TEST = 0x85,
};

// /digit field of the 0x81 "r/m, imm32" group.
enum AluDigit : u8 {
    DIG_ADD = 0,
    DIG_OR = 1,
    DIG_AND = 4,
    DIG_SUB = 5,
    DIG_XOR = 6,
    DIG_CMP = 7,
};

// ---------------------------------------------------------------- minimal x86-64 emitter
enum Reg : u8 {
    RAX = 0, RCX = 1, RDX = 2, RBX = 3, RSP = 4, RBP = 5, RSI = 6, RDI = 7,
    R8 = 8, R9 = 9, R10 = 10, R11 = 11, R12 = 12, R13 = 13, R14 = 14, R15 = 15,
};

struct X64 {
    u8* base = nullptr;
    size_t cap = 0;
    size_t pos = 0;
    bool overflow = false;

    void reset(u8* b, size_t c) { base = b; cap = c; pos = 0; overflow = false; }
    size_t here() const { return pos; }
    void put8(u8 v) {
        if (pos < cap) base[pos] = v; else overflow = true;
        pos++;
    }
    void put16(u16 v) { put8((u8)v); put8((u8)(v >> 8)); }
    void put32(u32 v) {
        put8((u8)v); put8((u8)(v >> 8)); put8((u8)(v >> 16)); put8((u8)(v >> 24));
    }
    void put64(u64 v) { put32((u32)v); put32((u32)(v >> 32)); }
    void write32_at(size_t at, u32 v) {
        if (at + 4 <= cap && at + 4 <= pos) {
            base[at] = (u8)v; base[at + 1] = (u8)(v >> 8);
            base[at + 2] = (u8)(v >> 16); base[at + 3] = (u8)(v >> 24);
        } else {
            overflow = true;
        }
    }

    static u8 modrm(u32 mod, u32 reg, u32 rm) {
        return (u8)((mod << 6) | ((reg & 7) << 3) | (rm & 7));
    }

    // REX prefix: emitted only when needed (W, or any register >= 8).
    void rex(bool w, Reg r, Reg b) {
        const u8 v = (u8)(0x40 | (w ? 8 : 0) | (r >= 8 ? 4 : 0) | (b >= 8 ? 1 : 0));
        if (v != 0x40) put8(v);
    }
    // REX for 8-bit register operands: regs 4..7 need a REX prefix to mean spl/bpl/sil/dil.
    void rex8(Reg r, Reg b) {
        if (r >= 4 || b >= 8) {
            put8((u8)(0x40 | (r >= 8 ? 4 : 0) | (b >= 8 ? 1 : 0)));
        }
    }

    // ModRM (+SIB/disp) for [base + disp]; reg is the ModRM.reg field value.
    void mem(u32 reg, Reg base, s32 disp) {
        if (base == RSP || base == R12) {
            if (disp == 0) { put8(modrm(0, reg, 4)); put8(0x24); }
            else if (disp >= -128 && disp <= 127) { put8(modrm(1, reg, 4)); put8(0x24); put8((u8)disp); }
            else { put8(modrm(2, reg, 4)); put8(0x24); put32((u32)disp); }
        } else if (disp == 0 && base != RBP && base != R13) {
            put8(modrm(0, reg, base));
        } else if (disp >= -128 && disp <= 127) {
            put8(modrm(1, reg, base)); put8((u8)disp);
        } else {
            put8(modrm(2, reg, base)); put32((u32)disp);
        }
    }

    void push(Reg r) { if (r >= 8) put8(0x41); put8((u8)(0x50 + (r & 7))); }
    void pop(Reg r) { if (r >= 8) put8(0x41); put8((u8)(0x58 + (r & 7))); }
    void ret() { put8(0xC3); }

    void mov_rr(Reg dst, Reg src, bool w) { rex(w, src, dst); put8(0x89); put8(modrm(3, src, dst)); }
    void mov_ri32(Reg dst, u32 imm) {
        if (dst >= 8) put8(0x41);
        put8((u8)(0xB8 + (dst & 7)));
        put32(imm);
    }
    void mov_ri64(Reg dst, u64 imm) {
        rex(true, RAX, dst);
        put8((u8)(0xB8 + (dst & 7)));
        put64(imm);
    }
    void mov_rm(Reg dst, Reg base, s32 disp, int bits) {
        rex(bits == 64, dst, base);
        put8(0x8B);
        mem(dst, base, disp);
    }
    void mov_mr(Reg base, s32 disp, Reg src, int bits) {
        rex(bits == 64, src, base);
        put8(0x89);
        mem(src, base, disp);
    }
    void mov_mi32(Reg base, s32 disp, u32 imm) {
        rex(false, RAX, base);
        put8(0xC7);
        mem(0, base, disp);
        put32(imm);
    }
    void mov_mi64_sext(Reg base, s32 disp, s32 imm) {
        rex(true, RAX, base);
        put8(0xC7);
        mem(0, base, disp);
        put32((u32)imm);
    }
    void movsx8(Reg dst, Reg base, s32 disp) {
        rex(true, dst, base); put8(0x0F); put8(0xBE); mem(dst, base, disp);
    }
    void movsx16(Reg dst, Reg base, s32 disp) {
        rex(true, dst, base); put8(0x0F); put8(0xBF); mem(dst, base, disp);
    }
    void movsxd_m(Reg dst, Reg base, s32 disp) {
        rex(true, dst, base); put8(0x63); mem(dst, base, disp);
    }
    void movzx8(Reg dst, Reg base, s32 disp) {
        rex(false, dst, base); put8(0x0F); put8(0xB6); mem(dst, base, disp);
    }
    void movzx16(Reg dst, Reg base, s32 disp) {
        rex(false, dst, base); put8(0x0F); put8(0xB7); mem(dst, base, disp);
    }
    void mov8_mr(Reg base, s32 disp, Reg src) {
        rex8(src, base); put8(0x88); mem(src, base, disp);
    }
    void mov16_mr(Reg base, s32 disp, Reg src) {
        put8(0x66); rex8(src, base); put8(0x89); mem(src, base, disp);
    }
    void movsxd_reg(Reg dst, Reg src) {
        rex(true, dst, src); put8(0x63); put8(modrm(3, dst, src));
    }

    void alu_rr(u8 opcode, Reg dst, Reg src, bool w) {
        rex(w, src, dst); put8(opcode); put8(modrm(3, src, dst));
    }
    void alu_ri(u8 digit, Reg dst, u32 imm, bool w) {
        rex(w, RAX, dst); put8(0x81); put8(modrm(3, digit, dst)); put32(imm);
    }
    void test_ri(Reg dst, u32 imm, bool w) {
        rex(w, RAX, dst); put8(0xF7); put8(modrm(3, 0, dst)); put32(imm);
    }
    // kind: 0 = shl, 1 = shr, 2 = sar.  (imm form: C1 /d ib; by CL: D3 /d)
    static u8 shift_digit(int kind) { return (u8)(kind == 0 ? 4 : kind == 1 ? 5 : 7); }
    void shift_imm(int kind, Reg dst, u8 count, bool w) {
        rex(w, RAX, dst); put8(0xC1); put8(modrm(3, shift_digit(kind), dst)); put8(count);
    }
    void shift_cl(int kind, Reg dst, bool w) {
        rex(w, RAX, dst); put8(0xD3); put8(modrm(3, shift_digit(kind), dst));
    }
    void imul_rr(Reg dst, Reg src) {
        rex(true, dst, src); put8(0x0F); put8(0xAF); put8(modrm(3, dst, src));
    }
    void not_r(Reg dst, bool w) {
        rex(w, RAX, dst); put8(0xF7); put8(modrm(3, 2, dst));
    }
    void bt_rr(Reg bitbase, Reg index) {
        if (index >= 8 || bitbase >= 8) {
            put8((u8)(0x40 | (index >= 8 ? 4 : 0) | (bitbase >= 8 ? 1 : 0)));
        }
        put8(0x0F); put8(0xA3); put8(modrm(3, index, bitbase));
    }
    void setcc_al(u8 cc) { put8(0x0F); put8((u8)(0x90 + cc)); put8(0xC0); }
    void movzx_eax_al() { put8(0x0F); put8(0xB6); put8(0xC0); }

    size_t jcc(u8 cc) {
        put8(0x0F); put8((u8)(0x80 + cc));
        const size_t at = pos;
        put32(0);
        return at;
    }
    size_t jmp_near() {
        put8(0xE9);
        const size_t at = pos;
        put32(0);
        return at;
    }
    void patch(size_t at) {
        const s32 rel = (s32)((s64)here() - (s64)(at + 4));
        write32_at(at, (u32)rel);
    }
    void patch_to(size_t at, size_t target) {
        const s32 rel = (s32)((s64)target - (s64)(at + 4));
        write32_at(at, (u32)rel);
    }
    void call_rax() { put8(0xFF); put8(0xD0); }
    void jmp_reg(Reg r) { if (r >= 8) put8(0x41); put8(0xFF); put8(modrm(3, 4, r)); }
    void call_abs(u64 addr) { mov_ri64(RAX, (u64)addr); call_rax(); }
};

// ---------------------------------------------------------------- register roles
constexpr Reg CPU = R15;
constexpr Reg RAM = R14;
constexpr Reg COND = R13;
constexpr Reg MASKREG = RBP;
constexpr Reg T0 = RAX;
constexpr Reg T1 = RCX;
constexpr Reg T2 = RDX;
constexpr Reg T3 = R8;
constexpr Reg T4 = R9;
constexpr Reg T5 = R10;
constexpr Reg T6 = R11;
constexpr Reg T7 = RBX;
constexpr Reg T8 = R12;

// C++ calling convention argument registers.
#if defined(_WIN32) || defined(__CYGWIN__) || defined(__MSYS__)
constexpr Reg A0 = RCX, A1 = RDX, A2 = R8;
#else
constexpr Reg A0 = RDI, A1 = RSI, A2 = RDX;
#endif

// ---------------------------------------------------------------- block cache / code buffer
constexpr u32 kMaxBlockInsns = 128;
constexpr u32 kMaxBlockBytes = 32 * 1024;
constexpr u32 kHashBits = 18;
constexpr u32 kHashSize = 1u << kHashBits;

struct BlockEntry {
    u32 pc;
    u32 off;
};
struct JitState {
    u8* rw = nullptr;
    u8* rx = nullptr;
    u32 size = 0;
    u32 used = 0;
    bool ready = false;
    u32 count = 0;
    u32 resets = 0;
    BlockEntry table[kHashSize];
};
JitState g_jit;
u32 g_issued = 0;

struct JitOffsets {
    u32 gpr = 0, lo = 0, hi = 0, sa = 0, pc = 0, stop = 0, stop_pc = 0, slice_left = 0;
    u32 cop0 = 0, fcr31 = 0, vu0_vpu_stat = 0, sys = 0, ram = 0;
};
JitOffsets O;
bool g_off_ready = false;

void init_offsets() {
    if (g_off_ready) return;
#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Winvalid-offsetof"
#endif
    O.gpr = (u32)offsetof(EeCpu, gpr);
    O.lo = (u32)offsetof(EeCpu, lo);
    O.hi = (u32)offsetof(EeCpu, hi);
    O.sa = (u32)offsetof(EeCpu, sa);
    O.pc = (u32)offsetof(EeCpu, pc);
    O.stop = (u32)offsetof(EeCpu, stop);
    O.stop_pc = (u32)offsetof(EeCpu, stop_pc);
    O.slice_left = (u32)offsetof(EeCpu, slice_left);
    O.cop0 = (u32)offsetof(EeCpu, cop0);
    O.fcr31 = (u32)offsetof(EeCpu, fcr31);
    O.vu0_vpu_stat = (u32)offsetof(EeCpu, vu0) + (u32)offsetof(Vu, vpu_stat);
    O.sys = (u32)offsetof(EeCpu, sys);
    O.ram = (u32)offsetof(System, bus) + (u32)offsetof(Bus, ram);
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif
    g_off_ready = true;
}

void hash_reset() {
    for (u32 i = 0; i < kHashSize; i++) { g_jit.table[i].pc = 0xFFFFFFFFu; g_jit.table[i].off = 0; }
    g_jit.count = 0;
}

void cache_reclaim() {
    g_jit.used = 0;
    g_jit.resets++;
    hash_reset();
}
static inline u32 hash_index(u32 pc) {
    u32 h = pc * 0x9E3779B1u;
    return h >> (32 - kHashBits);
}
bool hash_lookup(u32 pc, u32& off) {
    u32 i = hash_index(pc);
    for (u32 n = 0; n < kHashSize; n++) {
        const BlockEntry& en = g_jit.table[i];
        if (en.pc == pc) { off = en.off; return true; }
        if (en.pc == 0xFFFFFFFFu) return false;
        i = (i + 1) & (kHashSize - 1);
    }
    return false;
}
void hash_insert(u32 pc, u32 off) {
    u32 i = hash_index(pc);
    for (u32 n = 0; n < kHashSize; n++) {
        BlockEntry& en = g_jit.table[i];
        if (en.pc == 0xFFFFFFFFu) { en.pc = pc; en.off = off; g_jit.count++; return; }
        if (en.pc == pc) { en.off = off; return; }
        i = (i + 1) & (kHashSize - 1);
    }
}

// ---------------------------------------------------------------- helpers
struct StopPc {
    enum Kind { kConst, kPendingCond, kPendingValue } kind;
    u32 a = 0, b = 0;
    static StopPc k(u32 v) { StopPc s; s.kind = kConst; s.a = v; return s; }
    static StopPc pending_cond(u32 target, u32 fallback) {
        StopPc s; s.kind = kPendingCond; s.a = target; s.b = fallback; return s;
    }
    static StopPc pending_value() { StopPc s; s.kind = kPendingValue; return s; }
};

static u32 flow_need(u32 insn) {
    u32 op = EE_OP(insn), rs = EE_RS(insn), rt = EE_RT(insn);
    switch (op) {
        case 0x00: { u32 fn = EE_FN(insn); return (fn == 0x08 || fn == 0x09) ? 2 : 0; }
        case 0x01: return (rt <= 3 || (rt >= 0x10 && rt <= 0x13)) ? 2 : 0;
        case 0x02: case 0x03: case 0x04: case 0x05: case 0x06: case 0x07:
        case 0x14: case 0x15: case 0x16: case 0x17: return 2;
        case 0x10: return (rs == 0x10 && EE_FN(insn) == 0x18) ? 1 : 0;
        case 0x11: return rs == 0x08 ? 2 : 0;
        case 0x12: return rs == 0x08 ? 2 : 0;
        default: return 0;
    }
}
static inline u32 branch_target(u32 cur, u32 insn) {
    return cur + 4 + ((u32)(s32)(s16)EE_IMM(insn) << 2);
}

struct Translator {
    EeCpu* cpu;
    X64 e;

    explicit Translator(EeCpu* c) : cpu(c) {}

    // ---- state access helpers ----
    inline u32 gpr_off(u32 r) const { return O.gpr + r * 16; }

    void load_gpr32z(Reg wd, u32 r) {
        if (!r) e.alu_rr(ALU_XOR, wd, wd, false);
        else e.mov_rm(wd, CPU, (s32)gpr_off(r), 32);
    }
    void load_gpr64(Reg xd, u32 r) {
        if (!r) e.alu_rr(ALU_XOR, xd, xd, false);
        else e.mov_rm(xd, CPU, (s32)gpr_off(r), 64);
    }
    void store_gpr64(u32 r, Reg xs) {
        if (r) e.mov_mr(CPU, (s32)gpr_off(r), xs, 64);
    }
    void store_gpr32(u32 r, Reg ws) {
        if (!r) return;
        e.movsxd_reg(ws, ws);
        e.mov_mr(CPU, (s32)gpr_off(r), ws, 64);
    }
    void store_link32(u32 r, u32 value) {
        if (!r) return;
        e.mov_ri32(T2, value);
        e.movsxd_reg(T2, T2);
        e.mov_mr(CPU, (s32)gpr_off(r), T2, 64);
    }

    // ---- frame / exits ----
    void emit_prologue() {
        e.push(RBX);
        e.push(RBP);
        e.push(R12);
        e.push(R13);
        e.push(R14);
        e.push(R15);
        e.alu_ri(DIG_SUB, RSP, 40, true);   // 32B Win64 shadow space + 8B alignment
        e.mov_rr(CPU, A0, true);
        e.mov_rm(RAM, CPU, (s32)O.sys, 64);
        e.alu_ri(DIG_ADD, RAM, O.ram, true);
        e.mov_ri32(MASKREG, 0xD0D);
    }
    void emit_restore() {
        e.alu_ri(DIG_ADD, RSP, 40, true);
        e.pop(R15);
        e.pop(R14);
        e.pop(R13);
        e.pop(R12);
        e.pop(RBP);
        e.pop(RBX);
    }
    void emit_epilogue_ret() {
        emit_restore();
        e.ret();
    }
    void emit_epilogue_br() {
        // RAX = next block entry (from ee_jit_next) or null. Every block prologue expects
        // A0 = EeCpu* on entry, so pass the CPU pointer (R15) to the chained block before
        // restoring the saved registers.
        e.mov_rr(T6, RAX, true);       // r11 = entry
        e.mov_rr(A0, CPU, true);       // cpu pointer for the next block
        emit_restore();
        e.alu_rr(ALU_TEST, T6, T6, true);
        size_t jnull = e.jcc(CC_E);
        e.jmp_reg(T6);
        e.patch(jnull);
        e.alu_rr(ALU_XOR, T0, T0, false);
        e.ret();
    }
    void emit_exit_direct(u32 next_pc, u32 cost) {
        e.mov_rr(A0, CPU, true);
        e.mov_ri32(A1, next_pc);
        e.mov_ri32(A2, cost);
        e.call_abs((u64)(uintptr_t)&ee_jit_next);
        emit_epilogue_br();
    }
    void emit_exit_reg(Reg wsrc, u32 cost) {
        e.mov_rr(A0, CPU, true);
        e.mov_rr(A1, wsrc, false);
        e.mov_ri32(A2, cost);
        e.call_abs((u64)(uintptr_t)&ee_jit_next);
        emit_epilogue_br();
    }
    void emit_store_stop_pc(const StopPc& spc) {
        switch (spc.kind) {
            case StopPc::kConst:
                e.mov_mi32(CPU, (s32)O.pc, spc.a);
                break;
            case StopPc::kPendingCond: {
                e.alu_rr(ALU_TEST, COND, COND, false);
                size_t jb = e.jcc(CC_E);
                e.mov_ri32(T0, spc.a);
                size_t jd = e.jmp_near();
                e.patch(jb);
                e.mov_ri32(T0, spc.b);
                e.patch(jd);
                e.mov_mr(CPU, (s32)O.pc, T0, 32);
                break;
            }
            case StopPc::kPendingValue:
                e.mov_mr(CPU, (s32)O.pc, COND, 32);
                break;
        }
    }

    // ---- slow path ----
    void emit_slow(u32 insn, u32 cur, const StopPc& spc) {
        e.mov_rr(A0, CPU, true);
        e.mov_ri32(A1, insn);
        e.mov_ri32(A2, cur);
        e.call_abs((u64)(uintptr_t)&ee_jit_slow_prof);
        e.alu_rr(ALU_TEST, T0, T0, false);
        size_t ok = e.jcc(CC_E);
        emit_store_stop_pc(spc);
        e.alu_rr(ALU_XOR, T0, T0, false);
        emit_epilogue_ret();
        e.patch(ok);
    }

    // ---- control flow ----
    void emit_cond_flow(u32 cur, u32& insns, bool likely, u32 target) {
        u32 delay = cpu->sys->bus.read32(cur + 4);
        if (likely) {
            e.alu_rr(ALU_TEST, COND, COND, false);
            size_t skip = e.jcc(CC_E);
            translate_one(delay, cur + 4, true, StopPc::k(target), insns);
            emit_exit_direct(target, insns + 2);
            e.patch(skip);
            emit_exit_direct(cur + 8, insns + 1);
        } else {
            translate_one(delay, cur + 4, true, StopPc::pending_cond(target, cur + 8), insns);
            e.alu_rr(ALU_TEST, COND, COND, false);
            size_t fall = e.jcc(CC_E);
            emit_exit_direct(target, insns + 2);
            e.patch(fall);
            emit_exit_direct(cur + 8, insns + 2);
        }
    }
    void emit_uncond_flow(u32 cur, u32 target, u32& insns) {
        u32 delay = cpu->sys->bus.read32(cur + 4);
        translate_one(delay, cur + 4, true, StopPc::k(target), insns);
        emit_exit_direct(target, insns + 2);
    }
    void emit_indirect_flow(u32 cur, u32& insns) {
        u32 delay = cpu->sys->bus.read32(cur + 4);
        translate_one(delay, cur + 4, true, StopPc::pending_value(), insns);
        emit_exit_reg(COND, insns + 2);
    }
    void emit_eret(u32& insns) {
        e.mov_rm(T0, CPU, (s32)(O.cop0 + 12 * 4), 32);   // status
        e.mov_rm(T1, CPU, (s32)(O.cop0 + 30 * 4), 32);   // ErrorEPC
        e.mov_rm(T2, CPU, (s32)(O.cop0 + 14 * 4), 32);   // EPC
        e.test_ri(T0, 4, false);
        size_t exl = e.jcc(CC_E);
        e.alu_ri(DIG_AND, T0, 0xFFFFFFFBu, false);       // clear ERL (bit 2)
        e.mov_rr(COND, T1, false);                       // target = ErrorEPC
        size_t done = e.jmp_near();
        e.patch(exl);
        e.alu_ri(DIG_AND, T0, 0xFFFFFFFDu, false);       // clear EXL (bit 1)
        e.mov_rr(COND, T2, false);                       // target = EPC
        e.patch(done);
        e.mov_mr(CPU, (s32)(O.cop0 + 12 * 4), T0, 32);
        emit_exit_reg(COND, insns + 1);
    }
    void emit_bc1(u32 rt) {
        e.mov_rm(T0, CPU, (s32)O.fcr31, 32);
        e.shift_imm(1, T0, 23, false);
        e.alu_ri(DIG_AND, T0, 1, false);
        if (!(rt & 1)) e.alu_ri(DIG_XOR, T0, 1, false);
        e.mov_rr(COND, T0, false);
    }
    void emit_bc2(u32 rt) {
        e.mov_rm(T0, CPU, (s32)O.vu0_vpu_stat, 32);
        e.shift_imm(1, T0, 8, false);
        e.alu_ri(DIG_AND, T0, 1, false);
        if (!(rt & 1)) e.alu_ri(DIG_XOR, T0, 1, false);
        e.mov_rr(COND, T0, false);
    }

    // ---- ALU helpers ----
    void emit_shift32(u32 rd, u32 rt, u32 sa, int kind) {
        if (!rd) return;
        load_gpr32z(T0, rt);
        if (sa) e.shift_imm(kind, T0, (u8)sa, false);
        store_gpr32(rd, T0);
    }
    void emit_shiftv32(u32 rd, u32 rt, u32 rs, int kind) {
        if (!rd) return;
        load_gpr32z(T0, rt);
        load_gpr32z(T1, rs);   // T1 = RCX = CL
        e.shift_cl(kind, T0, false);
        store_gpr32(rd, T0);
    }
    void emit_shift64(u32 rd, u32 rt, u32 sh, int kind) {
        if (!rd) return;
        load_gpr64(T0, rt);
        if (sh) e.shift_imm(kind, T0, (u8)sh, true);
        store_gpr64(rd, T0);
    }
    void emit_shiftv64(u32 rd, u32 rt, u32 rs, int kind) {
        if (!rd) return;
        load_gpr64(T0, rt);
        load_gpr64(T1, rs);    // T1 = RCX = CL
        e.shift_cl(kind, T0, true);
        store_gpr64(rd, T0);
    }
    void emit_bin32(u32 rd, u32 rs, u32 rt, int kind) {  // 0 add, 1 sub, 2 and, 3 or, 4 xor
        if (!rd) return;
        load_gpr32z(T0, rs);
        load_gpr32z(T1, rt);
        static const u8 ops[5] = { ALU_ADD, ALU_SUB, ALU_AND, ALU_OR, ALU_XOR };
        e.alu_rr(ops[kind], T0, T1, false);
        store_gpr32(rd, T0);
    }
    void emit_bin64(u32 rd, u32 rs, u32 rt, int kind) {  // 0 add,1 sub,2 and,3 or,4 xor,5 nor
        if (!rd) return;
        load_gpr64(T0, rs);
        load_gpr64(T1, rt);
        switch (kind) {
            case 0: e.alu_rr(ALU_ADD, T0, T1, true); break;
            case 1: e.alu_rr(ALU_SUB, T0, T1, true); break;
            case 2: e.alu_rr(ALU_AND, T0, T1, true); break;
            case 3: e.alu_rr(ALU_OR, T0, T1, true); break;
            case 4: e.alu_rr(ALU_XOR, T0, T1, true); break;
            default:
                e.alu_rr(ALU_OR, T0, T1, true);
                e.not_r(T0, true);
                break;
        }
        store_gpr64(rd, T0);
    }
    void emit_slt(u32 rd, u32 rs, u32 rt, bool sign) {
        if (!rd) return;
        load_gpr64(T0, rs);
        load_gpr64(T1, rt);
        e.alu_rr(ALU_CMP, T0, T1, true);
        e.setcc_al(sign ? CC_L : CC_B);
        e.movzx_eax_al();
        store_gpr64(rd, T0);
    }

    // ---- loads / stores (fast RAM path + slow fallback) ----
    void emit_ldst(u32 insn, u32 cur, u32 op, const StopPc& spc) {
        u32 rs = EE_RS(insn), rt = EE_RT(insn);
        s32 simm = (s16)EE_IMM(insn);
        bool is_load = (op == 0x20 || op == 0x21 || op == 0x23 || op == 0x24 ||
                        op == 0x25 || op == 0x27 || op == 0x37);
        u32 size = 1;
        if (op == 0x21 || op == 0x25 || op == 0x29) size = 2;
        else if (op == 0x23 || op == 0x27 || op == 0x2B) size = 4;
        else if (op == 0x37 || op == 0x3F) size = 8;

        // T0 = (u32)(gpr32(rs) + simm) — guest address arithmetic wraps at 32 bits
        load_gpr32z(T0, rs);
        if (simm) e.alu_ri(DIG_ADD, T0, (u32)simm, false);

        // Segment check: bit `addr >> 28` in 0xD0D (RAM mirrors 0/2/3/8/A/B).
        e.mov_rr(T1, T0, false);
        e.shift_imm(1, T1, 28, false);
        e.bt_rr(MASKREG, T1);          // CF = (0xD0D >> segment) & 1
        size_t sl_seg = e.jcc(CC_AE);  // jnc -> slow
        size_t sl_align = 0;
        if (size > 1) {
            e.mov_ri32(T2, size - 1);
            e.alu_rr(ALU_TEST, T0, T2, false);
            sl_align = e.jcc(CC_NE);
        }
        // Fast path: T0 = RAM base + (addr & 0x01FFFFFF)
        e.alu_ri(DIG_AND, T0, 0x01FFFFFFu, false);
        e.alu_rr(ALU_ADD, T0, RAM, true);
        if (is_load) {
            switch (op) {
                case 0x20: e.movsx8(T1, T0, 0); break;    // LB
                case 0x21: e.movsx16(T1, T0, 0); break;   // LH
                case 0x23: e.movsxd_m(T1, T0, 0); break;  // LW
                case 0x24: e.movzx8(T1, T0, 0); break;    // LBU
                case 0x25: e.movzx16(T1, T0, 0); break;   // LHU
                case 0x27: e.mov_rm(T1, T0, 0, 32); break; // LWU
                case 0x37: e.mov_rm(T1, T0, 0, 64); break; // LD
            }
            store_gpr64(rt, T1);
        } else {
            if (size == 8) load_gpr64(T1, rt); else load_gpr32z(T1, rt);
            switch (op) {
                case 0x28: e.mov8_mr(T0, 0, T1); break;   // SB
                case 0x29: e.mov16_mr(T0, 0, T1); break;  // SH
                case 0x2B: e.mov_mr(T0, 0, T1, 32); break; // SW
                case 0x3F: e.mov_mr(T0, 0, T1, 64); break; // SD
            }
        }
        size_t done = e.jmp_near();
        e.patch(sl_seg);
        if (sl_align) e.patch(sl_align);
        emit_slow(insn, cur, spc);
        e.patch(done);
    }

    // ---- main instruction translator ----
    void translate_one(u32 insn, u32 cur, bool in_delay, const StopPc& spc, u32& insns) {
        u32 op = EE_OP(insn);
        u32 rs = EE_RS(insn), rt = EE_RT(insn), rd = EE_RD(insn), sa = EE_SA(insn), fn = EE_FN(insn);

        switch (op) {
            case 0x00: {  // SPECIAL
                switch (fn) {
                    case 0x00: emit_shift32(rd, rt, sa, 0); return;  // SLL
                    case 0x02: emit_shift32(rd, rt, sa, 1); return;  // SRL
                    case 0x03: emit_shift32(rd, rt, sa, 2); return;  // SRA
                    case 0x04: emit_shiftv32(rd, rt, rs, 0); return; // SLLV
                    case 0x06: emit_shiftv32(rd, rt, rs, 1); return; // SRLV
                    case 0x07: emit_shiftv32(rd, rt, rs, 2); return; // SRAV
                    case 0x08:  // JR
                        if (in_delay) return;
                        load_gpr32z(COND, rs);
                        emit_indirect_flow(cur, insns);
                        return;
                    case 0x09:  // JALR
                        if (in_delay) { store_link32(rd, cur + 8); return; }
                        load_gpr32z(COND, rs);
                        store_link32(rd, cur + 8);
                        emit_indirect_flow(cur, insns);
                        return;
                    case 0x0A: {  // MOVZ
                        if (!rd) return;
                        load_gpr64(T0, rt);
                        load_gpr64(T1, rs);
                        e.alu_rr(ALU_TEST, T0, T0, true);
                        size_t sk = e.jcc(CC_NE);
                        e.mov_mr(CPU, (s32)gpr_off(rd), T1, 64);
                        e.patch(sk);
                        return;
                    }
                    case 0x0B: {  // MOVN
                        if (!rd) return;
                        load_gpr64(T0, rt);
                        load_gpr64(T1, rs);
                        e.alu_rr(ALU_TEST, T0, T0, true);
                        size_t sk = e.jcc(CC_E);
                        e.mov_mr(CPU, (s32)gpr_off(rd), T1, 64);
                        e.patch(sk);
                        return;
                    }
                    case 0x0F: return;  // SYNC
                    case 0x10:  // MFHI
                        if (!rd) return;
                        e.mov_rm(T0, CPU, (s32)O.hi, 64);
                        store_gpr64(rd, T0);
                        return;
                    case 0x11:  // MTHI
                        load_gpr64(T0, rs);
                        e.mov_mr(CPU, (s32)O.hi, T0, 64);
                        return;
                    case 0x12:  // MFLO
                        if (!rd) return;
                        e.mov_rm(T0, CPU, (s32)O.lo, 64);
                        store_gpr64(rd, T0);
                        return;
                    case 0x13:  // MTLO
                        load_gpr64(T0, rs);
                        e.mov_mr(CPU, (s32)O.lo, T0, 64);
                        return;
                    case 0x14: emit_shiftv64(rd, rt, rs, 0); return;  // DSLLV
                    case 0x16: emit_shiftv64(rd, rt, rs, 1); return;  // DSRLV
                    case 0x17: emit_shiftv64(rd, rt, rs, 2); return;  // DSRAV
                    case 0x18:  // MULT
                    case 0x19: {  // MULTU
                        load_gpr32z(T0, rs);
                        load_gpr32z(T1, rt);
                        if (fn == 0x18) {
                            e.movsxd_reg(T0, T0);
                            e.movsxd_reg(T1, T1);
                        }
                        e.imul_rr(T0, T1);         // rax = low 64 bits of the product
                        e.movsxd_reg(T2, T0);      // rdx = LO = sext32(product low)
                        e.mov_rr(T1, T0, true);
                        e.shift_imm(1, T1, 32, true);  // rcx = product >> 32
                        e.movsxd_reg(T1, T1);      // rcx = HI = sext32(product high)
                        e.mov_mr(CPU, (s32)O.lo, T2, 64);
                        e.mov_mr(CPU, (s32)O.hi, T1, 64);
                        if (rd) e.mov_mr(CPU, (s32)gpr_off(rd), T2, 64);
                        return;
                    }
                    case 0x20: case 0x21: emit_bin32(rd, rs, rt, 0); return;  // ADD/ADDU
                    case 0x22: case 0x23: emit_bin32(rd, rs, rt, 1); return;  // SUB/SUBU
                    case 0x24: emit_bin64(rd, rs, rt, 2); return;             // AND
                    case 0x25: emit_bin64(rd, rs, rt, 3); return;             // OR
                    case 0x26: emit_bin64(rd, rs, rt, 4); return;             // XOR
                    case 0x27: emit_bin64(rd, rs, rt, 5); return;             // NOR
                    case 0x28:  // MFSA
                        if (!rd) return;
                        e.mov_rm(T0, CPU, (s32)O.sa, 32);
                        store_gpr64(rd, T0);
                        return;
                    case 0x29:  // MTSA
                        load_gpr32z(T0, rs);
                        e.alu_ri(DIG_AND, T0, 0xF, false);
                        e.mov_mr(CPU, (s32)O.sa, T0, 32);
                        return;
                    case 0x2A: emit_slt(rd, rs, rt, true); return;   // SLT
                    case 0x2B: emit_slt(rd, rs, rt, false); return;  // SLTU
                    case 0x2C: case 0x2D: emit_bin64(rd, rs, rt, 0); return;  // DADD/DADDU
                    case 0x2E: case 0x2F: emit_bin64(rd, rs, rt, 1); return;  // DSUB/DSUBU
                    case 0x38: emit_shift64(rd, rt, sa, 0); return;           // DSLL
                    case 0x3A: emit_shift64(rd, rt, sa, 1); return;           // DSRL
                    case 0x3B: emit_shift64(rd, rt, sa, 2); return;           // DSRA
                    case 0x3C: emit_shift64(rd, rt, sa + 32, 0); return;      // DSLL32
                    case 0x3E: emit_shift64(rd, rt, sa + 32, 1); return;      // DSRL32
                    case 0x3F: emit_shift64(rd, rt, sa + 32, 2); return;      // DSRA32
                    default: emit_slow(insn, cur, spc); return;
                }
            }
            case 0x01: {  // REGIMM
                bool is_branch = (rt <= 3 || (rt >= 0x10 && rt <= 0x13));
                if (is_branch) {
                    bool link = (rt & 0x10) != 0;
                    bool likely = (rt & 0x02) != 0;
                    bool bgez = (rt & 0x01) != 0;
                    if (in_delay) {
                        if (link) store_link32(31, cur + 8);
                        return;
                    }
                    load_gpr64(T0, rs);
                    e.alu_ri(DIG_CMP, T0, 0, true);
                    e.setcc_al(bgez ? CC_GE : CC_L);
                    e.movzx_eax_al();
                    e.mov_rr(COND, T0, false);
                    if (link) store_link32(31, cur + 8);
                    emit_cond_flow(cur, insns, likely, branch_target(cur, insn));
                    return;
                }
                if (rt == 0x10) {  // BLTZAL (handled above), keep REGIMM ops below
                }
                if (rt == 0x18) {  // MTSAB
                    load_gpr32z(T0, rs);
                    e.alu_ri(DIG_AND, T0, 0xF, false);
                    e.mov_ri32(T1, EE_IMM(insn) & 0xF);
                    e.alu_rr(ALU_XOR, T0, T1, false);
                    e.mov_mr(CPU, (s32)O.sa, T0, 32);
                    return;
                }
                if (rt == 0x19) {  // MTSAH
                    load_gpr32z(T0, rs);
                    e.alu_ri(DIG_AND, T0, 0x7, false);
                    e.mov_ri32(T1, EE_IMM(insn) & 0x7);
                    e.alu_rr(ALU_XOR, T0, T1, false);
                    e.shift_imm(0, T0, 1, false);
                    e.mov_mr(CPU, (s32)O.sa, T0, 32);
                    return;
                }
                emit_slow(insn, cur, spc);
                return;
            }
            case 0x02:  // J
                if (in_delay) return;
                emit_uncond_flow(cur, ((cur + 4) & 0xF0000000u) | (EE_JIMM(insn) << 2), insns);
                return;
            case 0x03:  // JAL
                if (in_delay) { store_link32(31, cur + 8); return; }
                store_link32(31, cur + 8);
                emit_uncond_flow(cur, ((cur + 4) & 0xF0000000u) | (EE_JIMM(insn) << 2), insns);
                return;
            case 0x04: case 0x05: case 0x06: case 0x07:
            case 0x14: case 0x15: case 0x16: case 0x17: {
                if (in_delay) return;
                u32 base = op & 0x0F;  // 4 BEQ, 5 BNE, 6 BLEZ, 7 BGTZ
                bool likely = op >= 0x14;
                if (base == 4 || base == 5) {
                    load_gpr64(T0, rs);
                    load_gpr64(T1, rt);
                    e.alu_rr(ALU_CMP, T0, T1, true);
                    e.setcc_al(base == 4 ? CC_E : CC_NE);
                } else {
                    load_gpr64(T0, rs);
                    e.alu_ri(DIG_CMP, T0, 0, true);
                    e.setcc_al(base == 6 ? CC_LE : CC_G);
                }
                e.movzx_eax_al();
                e.mov_rr(COND, T0, false);
                emit_cond_flow(cur, insns, likely, branch_target(cur, insn));
                return;
            }
            case 0x08: case 0x09: {  // ADDI / ADDIU
                if (!rt) return;
                load_gpr32z(T0, rs);
                s32 simm = (s16)EE_IMM(insn);
                if (simm) e.alu_ri(DIG_ADD, T0, (u32)simm, false);
                store_gpr32(rt, T0);
                return;
            }
            case 0x0A: case 0x0B: {  // SLTI / SLTIU
                if (!rt) return;
                load_gpr64(T0, rs);
                e.alu_ri(DIG_CMP, T0, (u32)(s32)(s16)EE_IMM(insn), true);
                e.setcc_al(op == 0x0A ? CC_L : CC_B);
                e.movzx_eax_al();
                store_gpr64(rt, T0);
                return;
            }
            case 0x0C: case 0x0D: case 0x0E: {  // ANDI / ORI / XORI
                if (!rt) return;
                load_gpr64(T0, rs);
                e.mov_ri32(T1, EE_IMM(insn));  // zero-extends to 64
                if (op == 0x0C) e.alu_rr(ALU_AND, T0, T1, true);
                else if (op == 0x0D) e.alu_rr(ALU_OR, T0, T1, true);
                else e.alu_rr(ALU_XOR, T0, T1, true);
                store_gpr64(rt, T0);
                return;
            }
            case 0x0F:  // LUI
                if (!rt) return;
                e.mov_mi64_sext(CPU, (s32)gpr_off(rt), (s32)((u32)EE_IMM(insn) << 16));
                return;
            case 0x10:  // COP0
                if (rs == 0x10 && fn == 0x18) {  // ERET
                    if (in_delay) return;
                    emit_eret(insns);
                    return;
                }
                emit_slow(insn, cur, spc);
                return;
            case 0x11:  // COP1
                if (rs == 0x08) {  // BC1F/T/FL/TL
                    if (in_delay) return;
                    emit_bc1(rt);
                    emit_cond_flow(cur, insns, (rt & 2) != 0, branch_target(cur, insn));
                    return;
                }
                emit_slow(insn, cur, spc);
                return;
            case 0x12:  // COP2
                if (rs == 0x08) {  // BC2F/T/FL/TL
                    if (in_delay) return;
                    emit_bc2(rt);
                    emit_cond_flow(cur, insns, (rt & 2) != 0, branch_target(cur, insn));
                    return;
                }
                emit_slow(insn, cur, spc);
                return;
            case 0x18: case 0x19: {  // DADDI / DADDIU
                if (!rt) return;
                load_gpr64(T0, rs);
                e.alu_ri(DIG_ADD, T0, (u32)(s32)(s16)EE_IMM(insn), true);
                store_gpr64(rt, T0);
                return;
            }
            case 0x20: case 0x21: case 0x23: case 0x24: case 0x25: case 0x27:
            case 0x28: case 0x29: case 0x2B: case 0x37: case 0x3F:
                emit_ldst(insn, cur, op, spc);
                return;
            case 0x2F:  // CACHE
            case 0x33:  // PREF
                return;
            default:
                emit_slow(insn, cur, spc);
                return;
        }
    }
};

u8* translate_block(EeCpu* cpu, u32 start, u8* buf, size_t cap, size_t* out_len) {
    Translator t(cpu);
    t.e.reset(buf, cap);
    t.emit_prologue();
    u32 pc = start;
    u32 insns = 0;
    bool done = false;
    for (u32 guard = 0; guard < kMaxBlockInsns + 4 && !done; guard++) {
        u32 insn = cpu->sys->bus.read32(pc);
        u32 need = flow_need(insn);
        u32 add = need ? need : 1;
        if (insns + add > kMaxBlockInsns) {
            t.emit_exit_direct(pc, insns);
            done = true;
            break;
        }
        t.translate_one(insn, pc, false, StopPc::k(pc + 4), insns);
        if (need) { done = true; break; }
        insns += 1;
        pc += 4;
    }
    if (!done && !t.e.overflow) t.emit_exit_direct(pc, insns);
    if (t.e.overflow) return nullptr;
    *out_len = t.e.here();
    return buf;
}

bool translate_at(EeCpu* c, u32 pc, u32& off) {
    if (hash_lookup(pc, off)) return true;
    if (!g_jit.ready) return false;
    if (g_jit.used + kMaxBlockBytes > g_jit.size || g_jit.count * 4 >= kHashSize * 3) cache_reclaim();
    size_t len = 0;
    u8* base = g_jit.rw + g_jit.used;
    u8* end = translate_block(c, pc, base, kMaxBlockBytes, &len);
    if (!end) return false;
    off = g_jit.used;
    u32 aligned = (u32)((len + 15) & ~(size_t)15);
    g_jit.used += aligned;
    manta_jit_publish(off, aligned);
    hash_insert(pc, off);
    g_issued++;
    if (std::getenv("MANTA_JIT_DBG") && (g_issued % 50000) == 0) {
        std::fprintf(stderr, "[jitdbg] issued=%u pc=%08x len=%u used=%u count=%u\n",
                     g_issued, pc, aligned, g_jit.used, g_jit.count);
    }
    return true;
}

}  // namespace

// ---------------------------------------------------------------- public API
bool ee_jit_init(u32 size) {
    init_offsets();
    if (g_jit.ready) return true;
    if (const char* e = std::getenv("MANTA_JIT"); e && e[0] == '0') return false;
    u8* rw = nullptr;
    u8* rx = nullptr;
    if (!manta_jit_alloc(size, &rw, &rx) || !rw || !rx) return false;
    g_jit.rw = rw;
    g_jit.rx = rx;
    g_jit.size = size;
    g_jit.used = 0;
    g_jit.ready = true;
    hash_reset();
    return true;
}

void ee_jit_shutdown() {
    g_jit.ready = false;
    g_jit.rw = g_jit.rx = nullptr;
    g_jit.size = g_jit.used = 0;
    hash_reset();
}

void ee_jit_flush() {
    static u32 n = 0;
    n++;
    if (std::getenv("MANTA_JIT_DBG") && (n <= 20 || (n % 1000) == 0)) {
        std::fprintf(stderr, "[jitdbg] flush #%u\n", n);
    }
    hash_reset();
}

void ee_jit_reset() {
    hash_reset();
    g_jit.used = 0;
    g_jit.resets = 0;
    g_issued = 0;
}

// ---------------------------------------------------------------- JIT profiler
// Enabled only by MANTA_JIT_PROF=1 (diagnostics). Between two calls to ee_jit_next
// the host has executed the previous block (chained blocks never return to C++), so
// the TSC delta is attributed to the PC that block started at (still in c->pc when
// ee_jit_next is entered). Slow-path calls are counted and timed per opcode.
static bool jprof_on() {
    static const bool on = [] {
        const char* e = std::getenv("MANTA_JIT_PROF");
        return e && e[0] == '1';
    }();
    return on;
}

static inline u64 jprof_tsc() {
#if defined(_MSC_VER)
    return __rdtsc();
#else
    u32 lo, hi;
    __asm__ __volatile__("rdtsc" : "=a"(lo), "=d"(hi));
    return ((u64)hi << 32) | lo;
#endif
}

struct JprofSlot {
    u32 pc = 0, used = 0;
    u64 calls = 0, cycles = 0;
};
static constexpr u32 kJprofWays = 4;
static constexpr u32 kJprofSets = 1 << 12;
static JprofSlot g_jprof[kJprofSets * kJprofWays];
static u64 g_jprof_total_calls = 0, g_jprof_yields = 0, g_jprof_last_tsc = 0;
static u64 g_jprof_slow_calls = 0, g_jprof_slow_cycles = 0;
static u64 g_jprof_slow_op[64], g_jprof_slow_op_cycles[64];

static void jprof_note_exit(EeCpu* c) {
    u64 t = jprof_tsc();
    u64 dt = g_jprof_last_tsc ? t - g_jprof_last_tsc : 0;
    g_jprof_last_tsc = t;
    g_jprof_total_calls++;
    u32 pc = c->pc;
    u32 set = (((pc >> 2) * 2654435761u) >> 12) & (kJprofSets - 1);
    JprofSlot* base = &g_jprof[set * kJprofWays];
    JprofSlot* dst = nullptr;
    for (u32 i = 0; i < kJprofWays; i++) {
        if (base[i].used && base[i].pc == pc) { dst = &base[i]; break; }
        if (!base[i].used && !dst) dst = &base[i];
    }
    if (!dst) {
        dst = &base[0];
        for (u32 i = 1; i < kJprofWays; i++)
            if (base[i].calls < dst->calls) dst = &base[i];
    }
    if (!dst->used || dst->pc != pc) {
        dst->pc = pc;
        dst->used = 1;
        dst->calls = 0;
        dst->cycles = 0;
    }
    dst->calls++;
    dst->cycles += dt;
}

extern "C" u32 ee_jit_slow_prof(EeCpu* c, u32 insn, u32 cur) {
    if (!jprof_on()) return ee_jit_slow(*c, insn, cur);
    u64 t0 = jprof_tsc();
    u32 stop = ee_jit_slow(*c, insn, cur);
    u64 dt = jprof_tsc() - t0;
    u32 op = EE_OP(insn);
    g_jprof_slow_calls++;
    g_jprof_slow_cycles += dt;
    g_jprof_slow_op[op]++;
    g_jprof_slow_op_cycles[op] += dt;
    return stop;
}

void ee_jit_prof_dump() {
    if (!jprof_on()) return;
    std::fprintf(stderr, "[jitprof] exits=%llu yields=%llu slow_calls=%llu slow_cycles=%llu\n",
                 (unsigned long long)g_jprof_total_calls, (unsigned long long)g_jprof_yields,
                 (unsigned long long)g_jprof_slow_calls, (unsigned long long)g_jprof_slow_cycles);
    JprofSlot* top[16]{};
    for (u32 i = 0; i < kJprofSets * kJprofWays; i++) {
        JprofSlot* s = &g_jprof[i];
        if (!s->used) continue;
        for (u32 k = 0; k < 16; k++) {
            if (!top[k] || s->cycles > top[k]->cycles) {
                for (u32 m = 15; m > k; m--) top[m] = top[m - 1];
                top[k] = s;
                break;
            }
        }
    }
    std::fprintf(stderr, "[jitprof] hot blocks by cycles:\n");
    for (u32 k = 0; k < 16 && top[k]; k++) {
        std::fprintf(stderr, "[jitprof]   pc=%08x calls=%llu cycles=%llu avg=%.0f\n",
                     top[k]->pc, (unsigned long long)top[k]->calls,
                     (unsigned long long)top[k]->cycles,
                     top[k]->calls ? (double)top[k]->cycles / (double)top[k]->calls : 0.0);
    }
    std::fprintf(stderr, "[jitprof] slow by op:");
    for (u32 op = 0; op < 64; op++) {
        if (g_jprof_slow_op[op])
            std::fprintf(stderr, " op%02x=%llu(%llu cyc)", op,
                         (unsigned long long)g_jprof_slow_op[op],
                         (unsigned long long)g_jprof_slow_op_cycles[op]);
    }
    std::fprintf(stderr, "\n");
    std::fflush(stderr);
}

extern "C" void* ee_jit_next(EeCpu* c, u32 pc, u32 cost) {
    if (jprof_on()) jprof_note_exit(c);
    if (!g_jit.ready || c->stop) return nullptr;
    if (c->sys && c->thread_id != c->sys->current_thread) { c->pc = pc; return nullptr; }
    if (c->sys && c->sys->idle && !c->sys->in_irq) { c->slice_left = 0; c->pc = pc; return nullptr; }
    if (cost) {
        if ((s32)c->slice_left <= (s32)cost) {
            c->slice_left = 0;
            c->pc = pc;
            if (jprof_on()) g_jprof_yields++;
            return nullptr;
        }
        c->slice_left -= cost;
    }
    c->pc = pc;
    if (c->sys && c->sys->intc_delay) {
        if (cost >= c->sys->intc_delay) {
            c->sys->intc_delay = 0;
            c->sys->check_irq(*c);
            if (c->sys->in_irq) {
                c->slice_left = 0;
                return nullptr;
            }
        } else {
            c->sys->intc_delay -= cost;
        }
    }
    u32 off;
    if (!hash_lookup(pc, off)) { if (jprof_on()) g_jprof_yields++; return nullptr; }
    return g_jit.rx + off;
}

static void jit_run_from(EeCpu& c, u32 budget) {
    if (!g_jit.ready || c.stop) return;
    c.slice_left = budget;
    while (!c.stop && (s32)c.slice_left > 0) {
        u32 pc = c.pc;
        u32 off;
        if (!hash_lookup(pc, off)) {
            manta_jit_writable(true);
            bool ok = translate_at(&c, pc, off);
            manta_jit_writable(false);
            if (!ok) break;
        }
        if (c.sys) c.sys->blocks_run++;
        typedef void (*BlockFn)(EeCpu*);
        BlockFn fn = (BlockFn)(void*)(g_jit.rx + off);
        if (jprof_on()) g_jprof_last_tsc = jprof_tsc();
        fn(&c);
    }
}

void ee_jit_run(EeCpu& c, u32 budget) {
    jit_run_from(c, budget);
}

extern "C" u8* ee_jit_test_translate(EeCpu* c, u32 pc) {
    init_offsets();
    u32 off;
    if (!translate_at(c, pc, off)) return nullptr;
    return g_jit.rx + off;
}

extern "C" u8* ee_jit_rw_base() { return g_jit.rw; }
extern "C" u8* ee_jit_rx_base() { return g_jit.rx; }
extern "C" u32 ee_jit_used() { return g_jit.used; }
extern "C" bool ee_jit_ready() { return g_jit.ready; }
extern "C" bool ee_jit_lookup(u32 pc, u32* off) {
    u32 o = 0;
    if (!hash_lookup(pc, o)) return false;
    if (off) *off = o;
    return true;
}
extern "C" u32 ee_jit_issued_count() { return g_issued; }
extern "C" u32 ee_jit_cache_reclaims() { return g_jit.resets; }

#endif  // x86-64
