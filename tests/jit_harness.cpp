// JIT parity test harness (runs on the x86-64 PC, does not execute AArch64 code).
//
//   1. Loads a test image at PROG_BASE into EE RAM and runs the reference interpreter.
//   2. Records every block start PC visited, translates those blocks with the real
//      static recompiler (emitting AArch64 bytes), and dumps:
//        - the translated code blob,
//        - block PC -> code offset table,
//        - initial and final CPU state,
//        - structure offsets and helper addresses.
//   3. tests/jit_parity.py loads the blob into Unicorn (ARM64) and checks that the
//      generated code produces the same state and memory as the interpreter.
//
// Build (from the project root):
//   g++ -std=c++17 -O1 -I src tests/jit_harness.cpp src/ee/step.cpp src/ee/mmi.cpp \
//       src/ee/cop2.cpp src/ee/translate.cpp src/bus.cpp -o tests/jit_harness
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cstdarg>
#include <cstdlib>
#include <vector>
#include <string>
#include <unordered_set>

#include "../src/ee/cpu.h"
#include "../src/system.h"

// ---------------------------------------------------------------- stubs
// The harness links only the CPU core; hardware models are not needed because the
// tests never touch I/O. These satisfy references from bus.cpp / step.cpp / cop2.cpp.
System::System() {}
System::~System() {}
void System::logf(const char* fmt, ...) { (void)fmt; }
u32 System::io_read(u32, int) { return 0; }
void System::io_write(u32, u32, int) {}
void System::io_write128(u32, u64, u64) {}
void vu_exec_micro(System&, int, u32, u32) {}
void ee_jit_cop_branch_stub() {}
void System::check_irq(EeCpu&) {}

#if defined(_WIN32) || defined(__CYGWIN__) || defined(__MSYS__)
#define MANTA_WINDOWS 1
#include <windows.h>
#endif

static u8* g_jit_mem = nullptr;
extern "C" bool manta_jit_alloc(u32 size, u8** rw, u8** rx) {
#if defined(MANTA_WINDOWS)
    g_jit_mem = (u8*)VirtualAlloc(nullptr, size, MEM_RESERVE | MEM_COMMIT, PAGE_EXECUTE_READWRITE);
#endif
    if (!g_jit_mem) return false;
    *rw = g_jit_mem;
    *rx = g_jit_mem;
    return true;
}
extern "C" void manta_jit_publish(u32, u32) {}
extern "C" void manta_jit_writable(bool) {}

// ---------------------------------------------------------------- helpers
static u64 mix64(u64 x) {
    x += 0x9E3779B97F4A7C15ull;
    x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ull;
    x = (x ^ (x >> 27)) * 0x94D049BB133111EBull;
    return x ^ (x >> 31);
}

static u64 fnv1a(const u8* p, size_t n) {
    u64 h = 14695981039346656037ull;
    for (size_t i = 0; i < n; i++) { h ^= p[i]; h *= 1099511628211ull; }
    return h;
}

struct State {
    u64 gpr[32][2];
    u64 lo[2], hi[2];
    u32 sa, pc, stop, stop_pc, cop0[32], fcr31, vpu;
};

static void capture(EeCpu& c, State& s) {
    memset(&s, 0, sizeof(s));
    memcpy(s.gpr, c.gpr, sizeof(s.gpr));
    memcpy(s.lo, c.lo, sizeof(s.lo));
    memcpy(s.hi, c.hi, sizeof(s.hi));
    s.sa = c.sa; s.pc = c.pc; s.stop = c.stop; s.stop_pc = c.stop_pc;
    memcpy(s.cop0, c.cop0, sizeof(s.cop0));
    s.fcr31 = c.fcr31;
    s.vpu = c.vu0.vpu_stat;
}

static void print_state(const State& s) {
    printf("{");
    printf("\"gpr0\":[");
    for (int i = 0; i < 32; i++) printf("%s%llu", i ? "," : "", (unsigned long long)s.gpr[i][0]);
    printf("],\"gpr1\":[");
    for (int i = 0; i < 32; i++) printf("%s%llu", i ? "," : "", (unsigned long long)s.gpr[i][1]);
    printf("],\"lo\":[%llu,%llu],\"hi\":[%llu,%llu],",
           (unsigned long long)s.lo[0], (unsigned long long)s.lo[1],
           (unsigned long long)s.hi[0], (unsigned long long)s.hi[1]);
    printf("\"sa\":%u,\"pc\":%u,\"stop\":%u,\"stop_pc\":%u,\"fcr31\":%u,\"vpu\":%u,\"cop0\":[",
           s.sa, s.pc, s.stop, s.stop_pc, s.fcr31, s.vpu);
    for (int i = 0; i < 32; i++) printf("%s%u", i ? "," : "", s.cop0[i]);
    printf("]}");
}

static bool has_delay_slot(u32 insn) {
    u32 op = insn >> 26, rs = (insn >> 21) & 31, rt = (insn >> 16) & 31, fn = insn & 63;
    switch (op) {
        case 0x00: return fn == 0x08 || fn == 0x09;
        case 0x01: return rt <= 3 || (rt >= 0x10 && rt <= 0x13);
        case 0x02: case 0x03: case 0x04: case 0x05: case 0x06: case 0x07:
        case 0x14: case 0x15: case 0x16: case 0x17: return true;
        case 0x11: case 0x12: return rs == 0x08;
        default: return false;
    }
}

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Winvalid-offsetof"
int main(int argc, char** argv) {
    if (argc < 2) {
        fprintf(stderr, "usage: jit_harness <prog.bin> [--status N] [--epc N] [--erreepc N] [--fcr31 N] [--vpu-stat N] [--base N] [--end N] [--max-steps N]\n");
        return 2;
    }
    const char* path = argv[1];
    u32 base = 0x00100000u, end_pc = 0, status = 0, epc = 0, erreepc = 0, fcr31 = 0, vpu = 0;
    u64 max_steps = 200000;
    bool native_mode = false;
    for (int i = 2; i < argc; i++) {
        auto next = [&]() -> u32 { return (i + 1 < argc) ? (u32)strtoul(argv[++i], nullptr, 0) : 0; };
        if (!strcmp(argv[i], "--native")) native_mode = true;
        else if (!strcmp(argv[i], "--status")) status = next();
        else if (!strcmp(argv[i], "--epc")) epc = next();
        else if (!strcmp(argv[i], "--erreepc")) erreepc = next();
        else if (!strcmp(argv[i], "--fcr31")) fcr31 = next();
        else if (!strcmp(argv[i], "--vpu-stat")) vpu = next();
        else if (!strcmp(argv[i], "--base")) base = next();
        else if (!strcmp(argv[i], "--end")) end_pc = next();
        else if (!strcmp(argv[i], "--max-steps")) max_steps = next();
    }
    if (!end_pc) end_pc = base + 0x8000;

    FILE* f = fopen(path, "rb");
    if (!f) { fprintf(stderr, "cannot open %s\n", path); return 2; }
    fseek(f, 0, SEEK_END);
    long fsz = ftell(f);
    fseek(f, 0, SEEK_SET);
    std::vector<u8> prog((size_t)fsz);
    if (fsz > 0 && fread(prog.data(), 1, (size_t)fsz, f) != (size_t)fsz) { fclose(f); return 2; }
    fclose(f);
    if ((u32)fsz > 0x3000u) { fprintf(stderr, "program too large\n"); return 2; }

    System* sys = new System();
    sys->bus.sys = sys;
    memset(sys->bus.ram, 0, kRamSize);
    memset(sys->bus.scratch, 0, kScratchSize);
    memset(sys->bus.bios, 0, kBiosSize);
    EeCpu& c = sys->cpu;
    c.sys = sys;

    // Deterministic pseudo-random initial state (documented in jit_parity.py).
    for (u32 r = 0; r < 32; r++) {
        c.gpr[r][0] = r ? mix64(1000 + r) : 0;
        c.gpr[r][1] = r ? mix64(2000 + r) : 0;
    }
    c.lo[0] = mix64(3001); c.lo[1] = mix64(3002);
    c.hi[0] = mix64(3003); c.hi[1] = mix64(3004);
    c.sa = 0;
    c.cop0[12] = status;
    c.cop0[14] = epc;
    c.cop0[30] = erreepc;
    c.fcr31 = fcr31;
    c.vu0.vpu_stat = vpu;
    c.pc = base;

    memcpy(sys->bus.ram + base, prog.data(), prog.size());
    std::vector<u8> ram0(sys->bus.ram, sys->bus.ram + kRamSize);

    State init_state;
    capture(c, init_state);

    std::vector<u32> entries;
    std::unordered_set<u32> seen;
    u64 steps = 0;
    bool ok = true;
    std::string err;
    u32 last_pc = 0, last_insn = 0;
    bool have_last = false;
    while (c.pc != end_pc) {
        if (c.stop) { ok = false; err = "interpreter stop"; break; }
        if (steps >= max_steps) { ok = false; err = "max steps"; break; }
        u32 cur = c.pc;
        bool is_delay = have_last && cur == last_pc + 4 && has_delay_slot(last_insn);
        if (!is_delay && !seen.count(cur)) { seen.insert(cur); entries.push_back(cur); }
        u32 insn = sys->bus.read32(cur);
        last_pc = cur; last_insn = insn; have_last = true;
        ee_step(c);
        steps++;
    }

    State final_state;
    capture(c, final_state);

    // Translate every visited block.
    u32 code_used = 0;
    u8* code_rw = nullptr;
    std::vector<u32> block_off(entries.size(), 0xFFFFFFFFu);
    if (ok) {
        if (!ee_jit_init(8u * 1024u * 1024u)) {
            ok = false;
            char b[128];
            snprintf(b, sizeof(b), "ee_jit_init failed (mem=%p)", (void*)g_jit_mem);
            err = b;
        }
        else {
            for (size_t i = 0; i < entries.size(); i++) {
                if (!ee_jit_test_translate(&c, entries[i])) { ok = false; err = "translate failed"; break; }
                u32 off = 0;
                ee_jit_lookup(entries[i], &off);
                block_off[i] = off;
            }
            code_used = ee_jit_used();
            code_rw = ee_jit_rw_base();
        }
    }

    // Native execution of the translated code (x86-64 host only). Restore the initial
    // CPU/RAM state, then run block by block with a one-block slice budget so the
    // harness observes every transition, and capture the final state for comparison.
    State native_state, chain_state;
    memset(&native_state, 0, sizeof(native_state));
    memset(&chain_state, 0, sizeof(chain_state));
    bool native_ok = native_mode && ok;
    bool chain_ok = false;
    std::string native_err, chain_err;
    u64 native_blocks = 0, chain_blocks = 0;
    u64 native_hash = 0, chain_hash = 0;
    auto reset_to_init = [&]() {
        memcpy(sys->bus.ram, ram0.data(), kRamSize);
        memcpy(c.gpr, init_state.gpr, sizeof(c.gpr));
        memcpy(c.lo, init_state.lo, sizeof(c.lo));
        memcpy(c.hi, init_state.hi, sizeof(c.hi));
        c.sa = init_state.sa; c.pc = init_state.pc;
        c.stop = init_state.stop; c.stop_pc = init_state.stop_pc;
        memcpy(c.cop0, init_state.cop0, sizeof(c.cop0));
        c.fcr31 = init_state.fcr31; c.vu0.vpu_stat = init_state.vpu;
        sys->intc_delay = 0; sys->in_irq = false; sys->idle = false;
    };
    auto run_native = [&](bool chain, State& out, bool& nok, std::string& nerr,
                          u64& nblocks, u64& nhash) {
        reset_to_init();
        nok = true; nerr.clear(); nblocks = 0;
        c.slice_left = chain ? 0x40000000u : 1u;
        while (c.pc != end_pc) {
            if (c.stop) { nok = false; nerr = "native stop"; break; }
            if (nblocks >= max_steps) { nok = false; nerr = "native max blocks"; break; }
            if (!chain) c.slice_left = 1;
            else if (c.slice_left < 0x10000u) c.slice_left = 0x40000000u;
            u8* entry = ee_jit_test_translate(&c, c.pc);
            if (!entry) { nok = false; nerr = "native translate failed"; break; }
            ((void (*)(EeCpu*))entry)(&c);
            nblocks++;
        }
        capture(c, out);
        nhash = fnv1a(sys->bus.ram + base + 0x1000, 0x2000);
    };
    if (native_mode && ok) {
        // Pass 1: one-block slice budget (the harness observes every transition).
        run_native(false, native_state, native_ok, native_err, native_blocks, native_hash);
        // Pass 2: large slice budget, so blocks chain directly through the epilogue.
        run_native(true, chain_state, chain_ok, chain_err, chain_blocks, chain_hash);
    }

    u64 data_hash = fnv1a(sys->bus.ram + base + 0x1000, 0x2000);

    printf("{\"ok\":%s,\"err\":\"%s\",\"steps\":%llu,\"base\":%u,\"end\":%u,\"entries\":[",
           ok ? "true" : "false", err.c_str(), (unsigned long long)steps, base, end_pc);
    for (size_t i = 0; i < entries.size(); i++) printf("%s%u", i ? "," : "", entries[i]);
    printf("],\"offsets\":{");
    printf("\"gpr\":%u,\"lo\":%u,\"hi\":%u,\"sa\":%u,\"pc\":%u,\"stop\":%u,\"stop_pc\":%u,\"cop0\":%u,\"fcr31\":%u,\"vpu\":%u,\"sys\":%u,\"ram\":%u",
           (u32)offsetof(EeCpu, gpr), (u32)offsetof(EeCpu, lo), (u32)offsetof(EeCpu, hi),
           (u32)offsetof(EeCpu, sa), (u32)offsetof(EeCpu, pc), (u32)offsetof(EeCpu, stop),
           (u32)offsetof(EeCpu, stop_pc), (u32)offsetof(EeCpu, cop0), (u32)offsetof(EeCpu, fcr31),
           (u32)(offsetof(EeCpu, vu0) + offsetof(Vu, vpu_stat)), (u32)offsetof(EeCpu, sys),
           (u32)(offsetof(System, bus) + offsetof(Bus, ram)));
    printf("},\"helpers\":{\"slow\":%llu,\"next\":%llu},",
           (unsigned long long)(uintptr_t)&ee_jit_slow, (unsigned long long)(uintptr_t)&ee_jit_next);
    printf("\"code_used\":%u,\"code_hex\":\"", code_used);
    for (u32 i = 0; i < code_used; i++) printf("%02x", code_rw[i]);
    printf("\",\"blocks\":[");
    for (size_t i = 0; i < entries.size(); i++) {
        printf("%s{\"pc\":%u,\"off\":%u}", i ? "," : "", entries[i], block_off[i]);
    }
    printf("],\"data_hash\":\"%llu\",\"init\":", (unsigned long long)data_hash);
    print_state(init_state);
    printf(",\"final\":");
    print_state(final_state);
    printf(",\"native_ok\":%s,\"native_err\":\"%s\",\"native_blocks\":%llu,\"native_data_hash\":\"%llu\",\"native\":",
           native_ok ? "true" : "false", native_err.c_str(),
           (unsigned long long)native_blocks, (unsigned long long)native_hash);
    print_state(native_state);
    printf(",\"chain_ok\":%s,\"chain_err\":\"%s\",\"chain_blocks\":%llu,\"chain_data_hash\":\"%llu\",\"chain\":",
           chain_ok ? "true" : "false", chain_err.c_str(),
           (unsigned long long)chain_blocks, (unsigned long long)chain_hash);
    print_state(chain_state);
    printf("}\n");
    return ok ? 0 : 1;
}
#pragma GCC diagnostic pop
