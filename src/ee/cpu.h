// Emotion Engine (R5900) CPU state. The same layout is read and written directly by the
// statically generated AArch64 code (see ee/translate.cpp), so keep it plain data.
#pragma once

#include "../common.h"

struct System;

// Stop flags reported back to the machine loop when a translated slice or an interpreted
// step has to leave the fast path (syscall, break, trap, halt, ...).
enum : u32 {
    kStopNone = 0,
    kStopSyscall = 1u << 0,
    kStopBreak = 1u << 1,
    kStopTrap = 1u << 2,
    kStopHalt = 1u << 3,
    kStopError = 1u << 4,
    kStopReschedule = 1u << 5,
};

// Vector Unit state (VU0 and VU1). VF0/VI0 are hardwired and not stored faithfully;
// helpers mask them when reading.
struct Vu {
    u32 vf[32][4]{};      // VF registers: 128-bit, 4 x 32-bit lanes (x,y,z,w)
    u16 vi[16]{};         // VI registers (16-bit)
    u32 acc[4]{};         // ACC
    u32 q = 0, p = 0;
    u32 r = 0;            // R register is a 32-bit pseudo-random value on the VUs
    u32 i = 0;
    u32 status = 0;       // VI16 STATUS_FLAG
    u32 mac = 0;          // VI17 MAC_FLAG
    u32 clip = 0;         // VI18 CLIP_FLAG
    u32 acc_flag = 0;     // VI19 (dummy register, read back as written)
    u32 tpc = 0;          // micro program counter (in 8-byte instruction units)
    // Pending micro-mode control state (persists if a program is paused by the cycle cap).
    u32 branch = 0;            // 0 none, 1 jump after this cycle, 2 branch just issued
    u32 branch_pc = 0;         // branch target (instruction units)
    u32 delay_branch_pc = 0;   // branch issued inside a delay slot
    u32 take_delay_branch = 0;
    u32 ebit = 0;              // E-bit delay counter
    u32 cmsar[4]{};       // CMSAR0..3 (VU0 micro / VU1) ; indices 0-2 used, 3=?
    u32 fbrst = 0;
    u32 vpu_stat = 0;
    u32 cycle = 0;
    u32 itop = 0, top = 0;
    u32 mode = 0;
    u32 q_pending = 0;    // 1 while a DIV/SQRT/RSQRT result is pending in the pipeline
    u32 running = 0;      // 1 if a micro program was started (VU0) or a DMA command is in flight
    u32 wait_id = 0;
    // pending result for EFU ops (latency emulated as "ready after one instruction")
    u32 efu_value = 0;
    u32 efu_dest = 0;     // 0=q, 1=p, 2=r, 3=i
};

// Layout of the EE CPU. The translated code uses fixed offsets computed with offsetof().
struct EeCpu {
    System* sys = nullptr;

    u64 gpr[32][2]{};     // [reg][0] = low 64, [reg][1] = high 64 (little endian lanes)
    // LO/HI are 128-bit on the R5900: lo[0]/hi[0] hold the classic 64-bit LO/HI,
    // lo[1]/hi[1] hold LO1/HI1 (used by the *1 MMI instructions and PMFHL).
    u64 lo[2]{}, hi[2]{};
    u32 sa = 0;           // shift amount for QFSRV

    u32 pc = 0;           // guest address of the instruction to execute next
    u32 branch_pending = 0;  // interpreter: next instruction is a delay slot, then branch_target
    u32 branch_target = 0;   // interpreter: pending target; translator: runtime target of indirect jump
    u32 branch_flag = 0;     // translator: 1 if the branch feeding the current delay slot was taken
    u32 slice_left = 0;      // translator: instructions left in the current timeslice
    u32 stop = 0;         // kStop* flags
    u32 stop_pc = 0;      // guest address of the instruction that raised the stop

    // COP0
    u32 cop0[32]{};
    // COP1 (single precision FPU)
    u32 fpr[32]{};        // IEEE-754 single bit patterns
    u32 fcr31 = 0;        // control/status
    u32 fcr0 = 0x00002E00;
    u32 fpu_acc = 0;      // FPU accumulator used by ADDA/MADDA/MSUBA

    // COP2 / VU0 and VU1 register files
    Vu vu0;
    Vu vu1;

    // Kernel bookkeeping (not part of the guest-visible CPU state)
    u32 thread_id = 1;
    u32 wait_result = 0;
    u64 cycles = 0;
};

static_assert(sizeof(EeCpu) < 16384, "EeCpu is copied for thread contexts; keep it small");

// ---- GPR helpers (used by the interpreter and the C++ fallbacks) ----
static inline u64 gpr64(const EeCpu& c, u32 r) { return c.gpr[r][0]; }
static inline u32 gpr32(const EeCpu& c, u32 r) { return (u32)c.gpr[r][0]; }
static inline void set_gpr64(EeCpu& c, u32 r, u64 v) { if (r) c.gpr[r][0] = v; }
static inline void set_gpr32(EeCpu& c, u32 r, u32 v) { if (r) c.gpr[r][0] = sext32to64(v); }
static inline void set_gpr128(EeCpu& c, u32 r, u64 lo, u64 hi) { if (r) { c.gpr[r][0] = lo; c.gpr[r][1] = hi; } }

// ---- COP1 helpers ----
static inline f32 fp_bits(u32 b) { f32 f; memcpy(&f, &b, 4); return f; }
static inline u32 fp_to_bits(f32 f) { u32 b; memcpy(&b, &f, 4); return b; }

// ---- Instruction field helpers ----
#define EE_OP(i) ((i) >> 26)
#define EE_RS(i) (((i) >> 21) & 31)
#define EE_RT(i) (((i) >> 16) & 31)
#define EE_RD(i) (((i) >> 11) & 31)
#define EE_SA(i) (((i) >> 6) & 31)
#define EE_FN(i) ((i) & 63)
#define EE_IMM(i) ((i) & 0xFFFF)
#define EE_SIMM(i) ((u32)(s32)(s16)((i) & 0xFFFF))
#define EE_JIMM(i) ((i) & 0x03FFFFFF)
#define EE_FS(i) (((i) >> 11) & 31)
#define EE_FT(i) (((i) >> 16) & 31)
#define EE_FD(i) (((i) >> 6) & 31)  // COP2/VU macro fd is in bits 10:6

// Interpreter: execute the instruction at c.pc (updates c.pc, branch state, c.stop).
void ee_step(EeCpu& c);
// Execute up to `count` instructions; stops early on c.stop and returns instructions executed.
u32 ee_run(EeCpu& c, u32 count);
// Opcode-mix diagnostic (enabled by MANTA_OPMIX=1): counts executed instructions by
// opcode/function and prints + resets the counters when called.
void ee_opmix_dump();
// Optional ring buffer of the most recent interpreter PCs (crash diagnostics).
// Recording is off by default; meta packs (thread << 8) | in_irq.
void ee_pc_hist_enable(bool on);
bool ee_pc_hist_active();
int ee_pc_hist_get(u32* pcs, u32* meta, int max);  // oldest first, returns count
// Execute one already-fetched instruction at address `cur`, with full PC/delay-slot rules.
void ee_exec(EeCpu& c, u32 insn, u32 cur);
// Slow-path single instruction used by translated code for rare ops. It performs the
// operation (including writing registers) but never touches PC/branch state.
// Returns new c.stop value.
u32 ee_jit_slow(EeCpu& c, u32 insn, u32 cur);
// COP1/COP2 branch condition helper for the translator (implements the branch's own
// compare/flag side effects and returns whether the branch is taken).
bool ee_jit_cop_branch(EeCpu& c, u32 insn, u32 cur);
// Compute the target of a direct branch/jump. Return false if the opcode is not a branch.
bool ee_branch_target(u32 insn, u32 cur, u32& target, bool& likely);

// ---- Static recompiler (ee/translate.cpp) ----
// Allocate the code buffer via the platform hooks and prepare the block cache.
bool ee_jit_init(u32 size);
void ee_jit_shutdown();
// Drop the block cache (all code is kept; blocks are recompiled on demand).
void ee_jit_flush();
// Discard all compiled code and reset the code buffer (used when a new guest is started).
void ee_jit_reset();
// Run translated blocks from c.pc for at most `budget` guest instructions (or until a stop).
// Only executes code on AArch64 hosts; no-op elsewhere.
void ee_jit_run(EeCpu& c, u32 budget);
// Diagnostics (MANTA_JIT_PROF=1): print hot block PCs and slow-path counts.
void ee_jit_prof_dump();
// Block chaining helper called from generated code: looks up `pc` in the block cache
// (never compiles), charges `cost` to the slice budget, and returns the block entry or null.
extern "C" void* ee_jit_next(EeCpu* c, u32 pc, u32 cost);
// Test/dump hook: compile the block at `pc` if needed and return its RX address (no execution).
extern "C" u8* ee_jit_test_translate(EeCpu* c, u32 pc);
// Buffer accessors (tests, diagnostics).
extern "C" u8* ee_jit_rw_base();
extern "C" u8* ee_jit_rx_base();
extern "C" u32 ee_jit_used();
extern "C" bool ee_jit_ready();
extern "C" bool ee_jit_lookup(u32 pc, u32* off);
extern "C" u32 ee_jit_issued_count();
extern "C" u32 ee_jit_cache_reclaims();  // times the code buffer was reclaimed after filling up

// MMI helpers (mmi.cpp).
void ee_mmi(EeCpu& c, u32 insn);
void ee_cop0(EeCpu& c, u32 insn);
void ee_cop1(EeCpu& c, u32 insn);
void ee_cop2(EeCpu& c, u32 insn);
void ee_syscall(EeCpu& c, u32 cur);
void ee_break(EeCpu& c, u32 cur);

// VU micro interpreter (vu.cpp)
void vu_exec_micro(System& s, int unit, u32 start_pc, u32 max_cycles);

// Floating point control register helpers. FCR31 bit 23 is the condition flag (C).
constexpr u32 kFcr31C = 0x00800000u;
static inline bool fp_cond(const EeCpu& c) { return (c.fcr31 & kFcr31C) != 0; }
static inline void fp_set_cond(EeCpu& c, bool v) {
    if (v) c.fcr31 |= kFcr31C; else c.fcr31 &= ~kFcr31C;
}
