// EE memory bus. RAM fast path is inline; everything else is routed to System.
#pragma once
#include "common.h"

struct System;

// Temporary development watchpoint for diagnostic builds (disabled when budget is 0).
extern u32 g_dbg_pc, g_watch_lo, g_watch_hi;
extern int g_watch_budget;
void dbg_write_hook(u32 a, u64 v, int size, bool wide);

// Profiling diagnostics (printed by ee_opmix_dump when MANTA_OPMIX=1).
extern u64 g_diag_slow_rd_ram, g_diag_slow_rd_scratch, g_diag_slow_rd_vu, g_diag_slow_rd_bios, g_diag_slow_rd_io;
extern u64 g_diag_slow_wr_ram, g_diag_slow_wr_scratch, g_diag_slow_wr_vu, g_diag_slow_wr_io;
extern u64 g_diag_slow128_rd, g_diag_slow128_wr;
extern u32 g_diag_io_rd_pages[256];  // (p - 0x10000000) >> 12, covers 1 MB of I/O
extern u32 g_diag_io_wr_pages[256];

// Segment map for the EE (physical 29-bit space):
//   seg 0,8   cached RAM mirror        seg 2,A  uncached RAM mirror
//   seg 3,B   uncached-accelerated     seg 7    scratchpad (0x70000000)
//   0x10000000 I/O registers           0x11000000 VU memories
//   0x12000000 GS privileged           0x1FC00000 BIOS ROM
struct Bus {
    System* sys = nullptr;
    alignas(64) u8 ram[kRamSize];
    alignas(64) u8 scratch[kScratchSize];
    u8 bios[kBiosSize];
    bool bios_loaded = false;
    // Debug/trace hooks
    u32 last_io_read = 0, last_io_write = 0;

    void reset() { memset(ram, 0, sizeof(ram)); memset(scratch, 0, sizeof(scratch)); memset(bios, 0, sizeof(bios)); bios_loaded = false; }

    static inline bool in_ram(u32 a) {
        switch (a >> 28) { case 0: case 2: case 3: case 8: case 10: case 11: return true; default: return false; }
    }
    static inline u8* ram_ptr(u8* base, u32 a) { return base + (a & 0x01FFFFFFu); }

    // Raw host pointer for RAM/scratch (nullptr otherwise). Used by loaders and tests.
    u8* host_ptr(u32 addr, u32 len);

    inline u8 read8(u32 a) {
        if (in_ram(a)) return *ram_ptr(ram, a);
        return slow_read(a, 1);
    }
    inline u16 read16(u32 a) {
        if (in_ram(a) && (a & 1) == 0) return rd16(ram_ptr(ram, a));
        return (u16)slow_read(a, 2);
    }
    inline u32 read32(u32 a) {
        if (in_ram(a) && (a & 3) == 0) return rd32(ram_ptr(ram, a));
        return slow_read(a, 4);
    }
    inline u64 read64(u32 a) {
        if (in_ram(a) && (a & 7) == 0) return rd64(ram_ptr(ram, a));
        u64 lo = slow_read(a, 4) | ((u64)slow_read(a + 4, 4) << 32);
        return lo;
    }
    inline void write8(u32 a, u8 v) {
        if (g_watch_budget && (u32)((a & 0x01FFFFFFu) - g_watch_lo) < (u32)(g_watch_hi - g_watch_lo)) dbg_write_hook(a, v, 1, false);
        if (in_ram(a)) { *ram_ptr(ram, a) = v; return; }
        slow_write(a, v, 1);
    }
    inline void write16(u32 a, u16 v) {
        if (g_watch_budget && (u32)((a & 0x01FFFFFFu) - g_watch_lo) < (u32)(g_watch_hi - g_watch_lo)) dbg_write_hook(a, v, 2, false);
        if (in_ram(a) && (a & 1) == 0) { wr16(ram_ptr(ram, a), v); return; }
        slow_write(a, v, 2);
    }
    inline void write32(u32 a, u32 v) {
        if (g_watch_budget && (u32)((a & 0x01FFFFFFu) - g_watch_lo) < (u32)(g_watch_hi - g_watch_lo)) dbg_write_hook(a, v, 4, false);
        if (in_ram(a) && (a & 3) == 0) { wr32(ram_ptr(ram, a), v); return; }
        slow_write(a, v, 4);
    }
    inline void write64(u32 a, u64 v) {
        if (g_watch_budget && (u32)((a & 0x01FFFFFFu) - g_watch_lo) < (u32)(g_watch_hi - g_watch_lo)) dbg_write_hook(a, v, 8, false);
        if (in_ram(a) && (a & 7) == 0) { wr64(ram_ptr(ram, a), v); return; }
        slow_write(a, (u32)v, 4); slow_write(a + 4, (u32)(v >> 32), 4);
    }

    // 128-bit accesses (LQ/SQ, LQC2/SQC2, VIF/GIF FIFOs, DMA qwords)
    void read128(u32 a, u64& lo, u64& hi);
    void write128(u32 a, u64 lo, u64 hi);

    // Unaligned/byte-wise helpers for little-endian guest data
    u32 read_word_partial(u32 a, int bytes);      // low `bytes` bytes, zero-extended
    void write_word_partial(u32 a, u32 v, int bytes);

    // DMA-style raw access (physical address, little endian). Returns 0 for unmapped.
    u32 dma_read32(u32 pa) { return read32(pa); }
    void dma_write32(u32 pa, u32 v) { write32(pa, v); }

    // Reads/writes from VU / scratch / BIOS / I/O. Implemented in bus.cpp.
    u32 slow_read(u32 a, int size);
    void slow_write(u32 a, u32 v, int size);
};

static inline u32 bus_fetch32(Bus& b, u32 a) { return b.read32(a); }
