// Static recompiler: translates EE (R5900) basic blocks into AArch64 code at run time.
//
//   1. A block is a run of guest instructions starting at a block start PC and ending at
//      a branch/jump (including its delay slot), ERET, or the block size cap.
//   2. Each block is emitted once as an AArch64 function into the JIT buffer; the block is
//      cached in a hash table keyed by PC. Nothing is patched afterwards.
//   3. Hot integer ALU, shifts, branches, jumps and aligned RAM loads/stores are emitted
//      inline. Everything else calls back into C++ (ee_jit_slow).
//   4. Block exits call ee_jit_next(cpu, next_pc, cost) which looks up the next block, charges
//      the slice budget and returns its entry (or null to yield back to the dispatcher).
//
// Register convention inside generated code:
//   x19 = EeCpu*        x20 = RAM base (System::bus.ram)     x21 = branch condition / indirect target
//   x9..x17 = scratch   x29/x30/x19..x22 saved in a 48-byte frame at entry.
#include "cpu.h"
#include "../system.h"
#include "../a64.h"

// This emitter targets AArch64 (Switch / ARM hosts). On x86-64 hosts the native backend
// in translate_x64.cpp is built instead; define MANTA_A64_EMITTER to build the AArch64
// emitter on an x86-64 host for tests (tests/jit_parity.py under Unicorn).
#if defined(__aarch64__) || defined(_M_ARM64) || defined(MANTA_A64_EMITTER)

using namespace a64;

namespace {

constexpr u32 kMaxBlockInsns = 128;
constexpr u32 kMaxBlockBytes = 24 * 1024;
constexpr u32 R_CPU = X19;
constexpr u32 R_RAM = X20;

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

// ---------------------------------------------------------------- block cache / code buffer
// The hash table is deliberately much larger than the number of blocks that fit in the
// code buffer: dropping table entries while the code buffer still contains old code makes
// the emitter waste the buffer on retranslations.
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
u32 g_issued = 0;  // number of blocks compiled (diagnostics)

void hash_reset() {
    for (u32 i = 0; i < kHashSize; i++) { g_jit.table[i].pc = 0xFFFFFFFFu; g_jit.table[i].off = 0; }
    g_jit.count = 0;
}

// Reclaim the whole code buffer: forget every translated block and start emitting at
// offset 0 again. Only called from the dispatcher (never while generated code is running),
// so the old code is dead the moment the table is cleared.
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
    static StopPc pending_cond(u32 target, u32 fallback) { StopPc s; s.kind = kPendingCond; s.a = target; s.b = fallback; return s; }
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
    Emitter e;

    explicit Translator(EeCpu* c) : cpu(c) {}

    // ---- state access helpers ----
    inline u32 gpr_off(u32 r) const { return O.gpr + r * 16; }
    void load_gpr32z(u32 wd, u32 r) {
        if (!r) e.movz(wd, 0, 0, false);
        else e.ldr_w(wd, R_CPU, gpr_off(r));
    }
    void load_gpr64(u32 xd, u32 r) {
        if (!r) e.movz(xd, 0, 0, true);
        else e.ldr_x(xd, R_CPU, gpr_off(r));
    }
    void store_gpr64(u32 r, u32 xs) {
        if (r) e.str_x(xs, R_CPU, gpr_off(r));
    }
    void store_gpr32(u32 r, u32 ws) {
        if (!r) return;
        e.sxtw(X15, ws);
        e.str_x(X15, R_CPU, gpr_off(r));
    }
    void store_link32(u32 r, u32 value) {
        if (!r) return;
        e.mov_imm(W10, value, false);
        e.sxtw(X15, W10);
        e.str_x(X15, R_CPU, gpr_off(r));
    }

    // ---- frame / exits ----
    void emit_prologue() {
        e.sub_imm(SP, SP, 48, true);
        e.stp_x(X29, X30, SP, 0);
        e.stp_x(X19, X20, SP, 16);
        e.stp_x(X21, X22, SP, 32);
        e.mov_reg(R_CPU, X0, true);
        e.ldr_x(X9, R_CPU, O.sys);
        if (O.ram < 4096) {
            e.add_imm(R_RAM, X9, O.ram, true);
        } else {
            e.mov_imm(X10, O.ram, true);
            e.add_reg(R_RAM, X9, X10, true);
        }
    }
    void emit_restore() {
        e.ldp_x(X21, X22, SP, 32);
        e.ldp_x(X19, X20, SP, 16);
        e.ldp_x(X29, X30, SP, 0);
        e.add_imm(SP, SP, 48, true);
    }
    void emit_epilogue_br() {
        // X0 holds the next block entry (from ee_jit_next) or null. Every block
        // prologue expects X0 = EeCpu* on entry, so pass the CPU pointer (currently
        // in R_CPU) to the chained block instead of the entry address. Using X16
        // (IP0) keeps both values alive across the callee-saved restore.
        e.mov_reg(X16, X0, true);
        e.mov_reg(X17, R_CPU, true);
        emit_restore();
        e.cbnz_x(X16, 8);
        e.ret();
        e.mov_reg(X0, X17, true);
        e.br(X16);
    }
    void emit_epilogue_ret() {
        emit_restore();
        e.ret();
    }
    void emit_call_next_tail() {
        // expects w1 = next pc, w2 = cost, x0 = cpu already
        e.mov_imm(X16, (u64)(uintptr_t)&ee_jit_next, true);
        e.blr(X16);
        emit_epilogue_br();
    }
    void emit_exit_direct(u32 next_pc, u32 cost) {
        e.mov_reg(X0, R_CPU, true);
        e.mov_imm(W1, next_pc, false);
        e.mov_imm(W2, cost, false);
        emit_call_next_tail();
    }
    void emit_exit_reg(u32 wsrc, u32 cost) {
        e.mov_reg(X0, R_CPU, true);
        if (wsrc != W1) e.mov_reg(W1, wsrc, false);
        e.mov_imm(W2, cost, false);
        emit_call_next_tail();
    }
    void emit_store_stop_pc(const StopPc& spc) {
        switch (spc.kind) {
            case StopPc::kConst:
                e.mov_imm(W9, spc.a, false);
                e.str_w(W9, R_CPU, O.pc);
                break;
            case StopPc::kPendingCond:
                e.cmp_imm(W21, 0, false);
                e.mov_imm(W9, spc.a, false);
                e.mov_imm(W10, spc.b, false);
                e.csel(W11, W9, W10, NE, false);
                e.str_w(W11, R_CPU, O.pc);
                break;
            case StopPc::kPendingValue:
                e.str_w(W21, R_CPU, O.pc);
                break;
        }
    }

    // ---- slow path ----
    void emit_slow(u32 insn, u32 cur, const StopPc& spc) {
        e.mov_reg(X0, R_CPU, true);
        e.mov_imm(W1, insn, false);
        e.mov_imm(W2, cur, false);
        e.mov_imm(X16, (u64)(uintptr_t)&ee_jit_slow, true);
        e.blr(X16);
        size_t ok = e.here();
        e.cbz_w(W0, 0);
        emit_store_stop_pc(spc);
        e.movz(X0, 0, 0, true);
        emit_epilogue_ret();
        e.patch_cbz(ok, e.here());
    }

    // ---- control flow ----
    void emit_cond_flow(u32 cur, u32& insns, bool likely, u32 target) {
        u32 delay = cpu->sys->bus.read32(cur + 4);
        if (likely) {
            size_t skip = e.here();
            e.cbz_w(W21, 0);
            translate_one(delay, cur + 4, true, StopPc::k(target), insns);
            emit_exit_direct(target, insns + 2);
            e.patch_cbz(skip, e.here());
            emit_exit_direct(cur + 8, insns + 1);
        } else {
            translate_one(delay, cur + 4, true, StopPc::pending_cond(target, cur + 8), insns);
            e.cmp_imm(W21, 0, false);
            size_t eq = e.here();
            e.bcond(EQ, 0);
            emit_exit_direct(target, insns + 2);
            e.patch_bcond(eq, e.here());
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
        emit_exit_reg(W21, insns + 2);
    }
    void emit_eret(u32& insns) {
        e.ldr_w(W9, R_CPU, O.cop0 + 12 * 4);
        e.ldr_w(W10, R_CPU, O.cop0 + 30 * 4);   // ErrorEPC
        e.ldr_w(W11, R_CPU, O.cop0 + 14 * 4);   // EPC
        e.movz(W12, 4, 0, false);
        e.tst_reg(W9, W12, false);
        e.csel(W16, W10, W11, NE, false);
        e.mov_imm(W13, 0xFFFFFFFBu, false);     // ~ERL (bit 2)
        e.mov_imm(W14, 0xFFFFFFFDu, false);     // ~EXL (bit 1)
        e.csel(W17, W13, W14, NE, false);
        e.and_reg(W12, W9, W17, false);
        e.str_w(W12, R_CPU, O.cop0 + 12 * 4);
        emit_exit_reg(W16, insns + 1);
    }
    void emit_bc1(u32 rt) {
        e.ldr_w(W9, R_CPU, O.fcr31);
        e.mov_imm(W10, 0x00800000u, false);
        e.tst_reg(W9, W10, false);
        e.cset(W21, (rt & 1) ? NE : EQ, false);
    }
    void emit_bc2(u32 rt) {
        e.ldr_w(W9, R_CPU, O.vu0_vpu_stat);
        e.ubfx(W9, W9, 8, 1, false);
        e.cmp_imm(W9, 0, false);
        e.cset(W21, (rt & 1) ? NE : EQ, false);
    }

    // ---- ALU helpers ----
    void emit_shift32(u32 rd, u32 rt, u32 sa, int kind) {
        if (!rd) return;
        load_gpr32z(W9, rt);
        if (sa == 0) e.mov_reg(W10, W9, false);
        else if (kind == 0) e.lsl_imm(W10, W9, sa, false);
        else if (kind == 1) e.lsr_imm(W10, W9, sa, false);
        else e.asr_imm(W10, W9, sa, false);
        store_gpr32(rd, W10);
    }
    void emit_shiftv32(u32 rd, u32 rt, u32 rs, int kind) {
        if (!rd) return;
        load_gpr32z(W9, rt);
        load_gpr32z(W10, rs);
        if (kind == 0) e.lslv(W11, W9, W10, false);
        else if (kind == 1) e.lsrv(W11, W9, W10, false);
        else e.asrv(W11, W9, W10, false);
        store_gpr32(rd, W11);
    }
    void emit_shift64(u32 rd, u32 rt, u32 sh, int kind) {
        if (!rd) return;
        load_gpr64(X9, rt);
        if (sh == 0) e.mov_reg(X10, X9, true);
        else if (kind == 0) e.lsl_imm(X10, X9, sh, true);
        else if (kind == 1) e.lsr_imm(X10, X9, sh, true);
        else e.asr_imm(X10, X9, sh, true);
        store_gpr64(rd, X10);
    }
    void emit_shiftv64(u32 rd, u32 rt, u32 rs, int kind) {
        if (!rd) return;
        load_gpr64(X9, rt);
        load_gpr64(X10, rs);
        if (kind == 0) e.lslv(X11, X9, X10, true);
        else if (kind == 1) e.lsrv(X11, X9, X10, true);
        else e.asrv(X11, X9, X10, true);
        store_gpr64(rd, X11);
    }
    void emit_bin32(u32 rd, u32 rs, u32 rt, int kind) {  // 0 add, 1 sub, 2 and, 3 or, 4 xor
        if (!rd) return;
        load_gpr32z(W9, rs);
        load_gpr32z(W10, rt);
        switch (kind) {
            case 0: e.add_reg(W11, W9, W10, false); break;
            case 1: e.sub_reg(W11, W9, W10, false); break;
            case 2: e.and_reg(W11, W9, W10, false); break;
            case 3: e.orr_reg(W11, W9, W10, false); break;
            default: e.eor_reg(W11, W9, W10, false); break;
        }
        store_gpr32(rd, W11);
    }
    void emit_bin64(u32 rd, u32 rs, u32 rt, int kind) {  // 0 add, 1 sub, 2 and, 3 or, 4 xor, 5 nor
        if (!rd) return;
        load_gpr64(X9, rs);
        load_gpr64(X10, rt);
        switch (kind) {
            case 0: e.add_reg(X11, X9, X10, true); break;
            case 1: e.sub_reg(X11, X9, X10, true); break;
            case 2: e.and_reg(X11, X9, X10, true); break;
            case 3: e.orr_reg(X11, X9, X10, true); break;
            case 4: e.eor_reg(X11, X9, X10, true); break;
            default:
                e.orr_reg(X11, X9, X10, true);
                e.mvn(X11, X11, true);
                break;
        }
        store_gpr64(rd, X11);
    }
    void emit_slt(u32 rd, u32 rs, u32 rt, bool sign) {
        if (!rd) return;
        load_gpr64(X9, rs);
        load_gpr64(X10, rt);
        e.cmp_reg(X9, X10, true);
        e.cset(X11, sign ? LT : LO, true);
        store_gpr64(rd, X11);
    }

    // ---- loads / stores (fast RAM path + slow fallback) ----
    void emit_ldst(u32 insn, u32 cur, u32 op, const StopPc& spc) {
        u32 rs = EE_RS(insn), rt = EE_RT(insn);
        s32 simm = (s16)EE_IMM(insn);
        bool is_load = (op == 0x20 || op == 0x21 || op == 0x23 || op == 0x24 || op == 0x25 || op == 0x27 || op == 0x37);
        u32 size = 1;
        if (op == 0x21 || op == 0x25 || op == 0x29) size = 2;
        else if (op == 0x23 || op == 0x27 || op == 0x2B) size = 4;
        else if (op == 0x37 || op == 0x3F) size = 8;

        // w9 = gpr32(rs) + simm
        load_gpr32z(W9, rs);
        if (simm) {
            e.mov_imm(W10, (u32)simm, false);
            e.add_reg(W9, W9, W10, false);
        }
        // segment bitmap 0xD0D check
        e.lsr_imm(W11, W9, 28, false);
        e.movz(W12, 0xD0D, 0, false);
        e.lsrv(W11, W12, W11, false);
        e.movz(W13, 1, 0, false);
        e.tst_reg(W11, W13, false);
        size_t sl_seg = e.here();
        e.bcond(EQ, 0);
        size_t sl_align = 0;
        if (size > 1) {
            e.movz(W12, size - 1, 0, false);
            e.tst_reg(W9, W12, false);
            sl_align = e.here();
            e.bcond(NE, 0);
        }
        // x10 = ram + (addr & 0x01FFFFFF)
        e.ubfx(W10, W9, 0, 25, false);
        e.add_reg(X10, R_RAM, X10, true);
        if (is_load) {
            switch (op) {
                case 0x20: e.ldrsb_x(X9, X10); break;
                case 0x21: e.ldrsh_x(X9, X10); break;
                case 0x23: e.ldrsw_x(X9, X10); break;
                case 0x24: e.ldrb(W9, X10); break;
                case 0x25: e.ldrh(W9, X10); break;
                case 0x27: e.ldr_w(W9, X10); break;
                case 0x37: e.ldr_x(X9, X10); break;
            }
            store_gpr64(rt, X9);
        } else {
            if (size == 8) load_gpr64(X9, rt); else load_gpr32z(W9, rt);
            switch (op) {
                case 0x28: e.strb(W9, X10); break;
                case 0x29: e.strh(W9, X10); break;
                case 0x2B: e.str_w(W9, X10); break;
                case 0x3F: e.str_x(X9, X10); break;
            }
        }
        size_t done = e.here();
        e.b(0);
        // slow stub
        size_t slow_lbl = e.here();
        e.patch_bcond(sl_seg, slow_lbl);
        if (sl_align) e.patch_bcond(sl_align, slow_lbl);
        emit_slow(insn, cur, spc);
        e.patch_branch(done, e.here());
    }

    // ---- main instruction translator ----
    void translate_one(u32 insn, u32 cur, bool in_delay, const StopPc& spc, u32& insns) {
        u32 op = EE_OP(insn);
        u32 rs = EE_RS(insn), rt = EE_RT(insn), rd = EE_RD(insn), sa = EE_SA(insn), fn = EE_FN(insn);

        switch (op) {
            case 0x00: {  // SPECIAL
                switch (fn) {
                    case 0x00: emit_shift32(rd, rt, sa, 0); return;
                    case 0x02: emit_shift32(rd, rt, sa, 1); return;
                    case 0x03: emit_shift32(rd, rt, sa, 2); return;
                    case 0x04: emit_shiftv32(rd, rt, rs, 0); return;
                    case 0x06: emit_shiftv32(rd, rt, rs, 1); return;
                    case 0x07: emit_shiftv32(rd, rt, rs, 2); return;
                    case 0x08:  // JR
                        if (in_delay) return;
                        load_gpr32z(W21, rs);
                        emit_indirect_flow(cur, insns);
                        return;
                    case 0x09:  // JALR
                        if (in_delay) { store_link32(rd, cur + 8); return; }
                        load_gpr32z(W21, rs);
                        store_link32(rd, cur + 8);
                        emit_indirect_flow(cur, insns);
                        return;
                    case 0x0A:  // MOVZ
                        if (!rd) return;
                        load_gpr64(X9, rt);
                        load_gpr64(X10, rs);
                        {
                            size_t at = e.here();
                            e.cbnz_x(X9, 0);
                            e.str_x(X10, R_CPU, gpr_off(rd));
                            e.patch_cbz(at, e.here());
                        }
                        return;
                    case 0x0B:  // MOVN
                        if (!rd) return;
                        load_gpr64(X9, rt);
                        load_gpr64(X10, rs);
                        {
                            size_t at = e.here();
                            e.cbz_x(X9, 0);
                            e.str_x(X10, R_CPU, gpr_off(rd));
                            e.patch_cbz(at, e.here());
                        }
                        return;
                    case 0x0F:  // SYNC
                        return;
                    case 0x10:  // MFHI
                        if (!rd) return;
                        e.ldr_x(X9, R_CPU, O.hi);
                        store_gpr64(rd, X9);
                        return;
                    case 0x11:  // MTHI
                        load_gpr64(X9, rs);
                        e.str_x(X9, R_CPU, O.hi);
                        return;
                    case 0x12:  // MFLO
                        if (!rd) return;
                        e.ldr_x(X9, R_CPU, O.lo);
                        store_gpr64(rd, X9);
                        return;
                    case 0x13:  // MTLO
                        load_gpr64(X9, rs);
                        e.str_x(X9, R_CPU, O.lo);
                        return;
                    case 0x14: emit_shiftv64(rd, rt, rs, 0); return;  // DSLLV
                    case 0x16: emit_shiftv64(rd, rt, rs, 1); return;  // DSRLV
                    case 0x17: emit_shiftv64(rd, rt, rs, 2); return;  // DSRAV
                    case 0x18:  // MULT
                    case 0x19: {  // MULTU
                        load_gpr32z(W9, rs);
                        load_gpr32z(W10, rt);
                        if (fn == 0x18) e.smull(X11, W9, W10); else e.umull(X11, W9, W10);
                        e.sxtw(X12, W11);
                        e.lsr_imm(X13, X11, 32, true);
                        e.sxtw(X14, W13);
                        e.str_x(X12, R_CPU, O.lo);
                        e.str_x(X14, R_CPU, O.hi);
                        if (rd) e.str_x(X12, R_CPU, gpr_off(rd));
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
                        e.ldr_w(W9, R_CPU, O.sa);
                        store_gpr64(rd, X9);
                        return;
                    case 0x29:  // MTSA
                        load_gpr32z(W9, rs);
                        e.ubfx(W9, W9, 0, 4, false);
                        e.str_w(W9, R_CPU, O.sa);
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
                    load_gpr64(X9, rs);
                    e.cmp_imm(X9, 0, true);
                    e.cset(W21, bgez ? GE : LT, false);
                    if (link) store_link32(31, cur + 8);
                    emit_cond_flow(cur, insns, likely, branch_target(cur, insn));
                    return;
                }
                if (rt == 0x18) {  // MTSAB
                    load_gpr32z(W9, rs);
                    e.ubfx(W9, W9, 0, 4, false);
                    e.mov_imm(W10, EE_IMM(insn) & 0xF, false);
                    e.eor_reg(W9, W9, W10, false);
                    e.str_w(W9, R_CPU, O.sa);
                    return;
                }
                if (rt == 0x19) {  // MTSAH
                    load_gpr32z(W9, rs);
                    e.ubfx(W9, W9, 0, 3, false);
                    e.mov_imm(W10, EE_IMM(insn) & 0x7, false);
                    e.eor_reg(W9, W9, W10, false);
                    e.lsl_imm(W9, W9, 1, false);
                    e.str_w(W9, R_CPU, O.sa);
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
                    load_gpr64(X9, rs);
                    load_gpr64(X10, rt);
                    e.cmp_reg(X9, X10, true);
                    e.cset(W21, base == 4 ? EQ : NE, false);
                } else {
                    load_gpr64(X9, rs);
                    e.cmp_imm(X9, 0, true);
                    e.cset(W21, base == 6 ? LE : GT, false);
                }
                emit_cond_flow(cur, insns, likely, branch_target(cur, insn));
                return;
            }
            case 0x08: case 0x09: {  // ADDI / ADDIU
                if (!rt) return;
                load_gpr32z(W9, rs);
                s32 simm = (s16)EE_IMM(insn);
                if (simm) {
                    e.mov_imm(W10, (u32)simm, false);
                    e.add_reg(W11, W9, W10, false);
                } else {
                    e.mov_reg(W11, W9, false);
                }
                store_gpr32(rt, W11);
                return;
            }
            case 0x0A: case 0x0B: {  // SLTI / SLTIU
                if (!rt) return;
                load_gpr64(X9, rs);
                e.mov_imm(X10, (u64)(s64)(s32)(s16)EE_IMM(insn), true);
                e.cmp_reg(X9, X10, true);
                e.cset(X11, op == 0x0A ? LT : LO, true);
                store_gpr64(rt, X11);
                return;
            }
            case 0x0C: case 0x0D: case 0x0E: {  // ANDI / ORI / XORI
                if (!rt) return;
                load_gpr64(X9, rs);
                e.mov_imm(W10, EE_IMM(insn), false);
                if (op == 0x0C) e.and_reg(X11, X9, X10, true);
                else if (op == 0x0D) e.orr_reg(X11, X9, X10, true);
                else e.eor_reg(X11, X9, X10, true);
                store_gpr64(rt, X11);
                return;
            }
            case 0x0F:  // LUI
                if (!rt) return;
                e.movz(W9, EE_IMM(insn), 1, false);
                store_gpr32(rt, W9);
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
                load_gpr64(X9, rs);
                e.mov_imm(X10, (u64)(s64)(s32)(s16)EE_IMM(insn), true);
                e.add_reg(X11, X9, X10, true);
                store_gpr64(rt, X11);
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
    *out_len = t.e.size();
    return buf;
}

// Compile `pc` if not cached. Returns true and sets `off` on success.
bool translate_at(EeCpu* c, u32 pc, u32& off) {
    if (hash_lookup(pc, off)) return true;
    if (!g_jit.ready) return false;
    // Reclaim the code buffer when it is full or the table is getting crowded. This must
    // happen before translating so hash_insert() is guaranteed to find an empty slot.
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
    return true;
}

}  // namespace

// ---------------------------------------------------------------- public API
bool ee_jit_init(u32 size) {
    init_offsets();
    if (g_jit.ready) return true;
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
    hash_reset();
}

void ee_jit_reset() {
    hash_reset();
    g_jit.used = 0;
    g_jit.resets = 0;
    g_issued = 0;
}

extern "C" void* ee_jit_next(EeCpu* c, u32 pc, u32 cost) {
    if (!g_jit.ready || c->stop) return nullptr;
    // A syscall inside the block may have switched threads (or idled the machine):
    // if `c` no longer belongs to the running thread, yield to the dispatcher.
    if (c->sys && c->thread_id != c->sys->current_thread) { c->pc = pc; return nullptr; }
    if (c->sys && c->sys->idle && !c->sys->in_irq) { c->slice_left = 0; c->pc = pc; return nullptr; }
    if (cost) {
        if ((s32)c->slice_left <= (s32)cost) {
            c->slice_left = 0;
            c->pc = pc;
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
    if (!hash_lookup(pc, off)) return nullptr;
    return g_jit.rx + off;
}

static void jit_run_from(EeCpu& c, u32 budget) {
    (void)c; (void)budget;
#if defined(__aarch64__) || defined(_M_ARM64)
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
#if !defined(__SWITCH__)
            // The Switch frontend performs cache maintenance in manta_jit_publish().
            __builtin___clear_cache((char*)g_jit.rx + off, (char*)g_jit.rx + g_jit.used);
#endif
        }
        if (c.sys) c.sys->blocks_run++;
        typedef void (*BlockFn)(EeCpu*);
        BlockFn fn = (BlockFn)(void*)(g_jit.rx + off);
        fn(&c);
    }
#endif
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

void ee_jit_prof_dump() {}

#endif  // AArch64 / MANTA_A64_EMITTER
