#include "bus.h"
#include "system.h"
#include <cstdio>

u32 g_dbg_pc = 0, g_watch_lo = 1, g_watch_hi = 0;
int g_watch_budget = 0;
u64 g_diag_slow_rd_ram = 0, g_diag_slow_rd_scratch = 0, g_diag_slow_rd_vu = 0, g_diag_slow_rd_bios = 0, g_diag_slow_rd_io = 0;
u64 g_diag_slow_wr_ram = 0, g_diag_slow_wr_scratch = 0, g_diag_slow_wr_vu = 0, g_diag_slow_wr_io = 0;
u64 g_diag_slow128_rd = 0, g_diag_slow128_wr = 0;
u32 g_diag_io_rd_pages[256];
u32 g_diag_io_wr_pages[256];
void dbg_write_hook(u32 a, u64 v, int size, bool wide) {
    static u32 last_pc = 0;
    std::fprintf(stderr, "[watch] pc=%08x a=%08x v=%016llx size=%d%s\n", g_dbg_pc, a & 0x01FFFFFFu,
                 (unsigned long long)(wide ? v : v), size, wide ? " (128)" : "");
    if (--g_watch_budget <= 0) g_watch_budget = 0;
}

u8* Bus::host_ptr(u32 addr, u32 len) {
    if (in_ram(addr) && (addr & 0x01FFFFFFu) + len <= kRamSize) return ram_ptr(ram, addr);
    if ((addr & 0xFF000000u) == 0x70000000u && (addr & 0x3FFFu) + len <= kScratchSize) return scratch + (addr & 0x3FFFu);
    return nullptr;
}

// Returns pointer to the byte at virtual address `a` if it lives in a simple memory array.
static inline u8* simple_mem(System* sys, u32 a, u32 len) {
    if (Bus::in_ram(a)) return Bus::ram_ptr(sys->bus.ram, a);
    if ((a & 0xFF000000u) == 0x70000000u) return sys->bus.scratch + (a & 0x3FFFu);
    u32 p = a & 0x1FFFFFFFu;
    if (p >= 0x11000000u && p < 0x11001000u) return sys->vu0_code + (p - 0x11000000u);
    if (p >= 0x11004000u && p < 0x11005000u) return sys->vu0_data + (p - 0x11004000u);
    if (p >= 0x11008000u && p < 0x1100C000u) return sys->vu1_code + (p - 0x11008000u);
    if (p >= 0x1100C000u && p < 0x11010000u) return sys->vu1_data + (p - 0x1100C000u);
    if (p >= 0x1FC00000u) return sys->bus.bios + (p - 0x1FC00000u);
    (void)len;
    return nullptr;
}

u32 Bus::slow_read(u32 a, int size) {
    if (u8* m = simple_mem(sys, a, size)) {
        if (Bus::in_ram(a)) g_diag_slow_rd_ram++;
        else if ((a & 0xFF000000u) == 0x70000000u) g_diag_slow_rd_scratch++;
        else if ((a & 0x1FFFFFFFu) >= 0x1FC00000u) g_diag_slow_rd_bios++;
        else g_diag_slow_rd_vu++;
        u32 v = 0;
        for (int i = 0; i < size; i++) v |= (u32)m[i] << (8 * i);
        return v;
    }
    g_diag_slow_rd_io++;
    u32 p = a & 0x1FFFFFFFu;
    if (p >= 0x10000000u && p < 0x10000000u + 0x100000u) g_diag_io_rd_pages[(p - 0x10000000u) >> 12]++;
    return sys->io_read(p, size);
}

void Bus::slow_write(u32 a, u32 v, int size) {
    if (u8* m = simple_mem(sys, a, size)) {
        if (Bus::in_ram(a)) g_diag_slow_wr_ram++;
        else if ((a & 0xFF000000u) == 0x70000000u) g_diag_slow_wr_scratch++;
        else if ((a & 0x1FFFFFFFu) >= 0x1FC00000u) { /* ROM: ignore */ }
        else g_diag_slow_wr_vu++;
        // Writes spanning the end of a region: byte loop, clamp at region end.
        u32 p = a & 0x1FFFFFFFu;
        u32 limit = 0x10000000u;
        if (Bus::in_ram(a)) limit = (a & 0x01FFFFFFu) < sizeof(ram) ? sizeof(ram) - (a & 0x01FFFFFFu) : 0;
        else if ((a & 0xFF000000u) == 0x70000000u) limit = kScratchSize - (a & 0x3FFFu);
        else if (p >= 0x11000000u && p < 0x11001000u) limit = kVu0CodeSize - (p - 0x11000000u);
        else if (p >= 0x11004000u && p < 0x11005000u) limit = kVu0DataSize - (p - 0x11004000u);
        else if (p >= 0x11008000u && p < 0x1100C000u) limit = kVu1CodeSize - (p - 0x11008000u);
        else if (p >= 0x1100C000u && p < 0x11010000u) limit = kVu1DataSize - (p - 0x1100C000u);
        else return;  // ROM: ignore
        for (int i = 0; i < size; i++) {
            if ((u32)i < limit) m[i] = (u8)(v >> (8 * i));
        }
        return;
    }
    g_diag_slow_wr_io++;
    {
        u32 p = a & 0x1FFFFFFFu;
        if (p >= 0x10000000u && p < 0x10000000u + 0x100000u) g_diag_io_wr_pages[(p - 0x10000000u) >> 12]++;
    }
    sys->io_write(a & 0x1FFFFFFFu, v, size);
}

void Bus::read128(u32 a, u64& lo, u64& hi) {
    if (in_ram(a) && (a & 0x01FFFFFFu) + 16 <= kRamSize) {
        const u8* p = ram_ptr(ram, a);
        lo = rd64(p); hi = rd64(p + 8);
        return;
    }
    g_diag_slow128_rd++;
    if (u8* m = simple_mem(sys, a, 16)) {
        lo = rd64(m); hi = rd64(m + 8);
        return;
    }
    lo = sys->io_read(a & 0x1FFFFFFFu, 8);
    hi = sys->io_read((a + 8) & 0x1FFFFFFFu, 8);
}

void Bus::write128(u32 a, u64 lo, u64 hi) {
    if (g_watch_budget && (u32)((a & 0x01FFFFFFu) - g_watch_lo) < (u32)(g_watch_hi - g_watch_lo)) dbg_write_hook(a, lo, 16, true);
    if (in_ram(a) && (a & 0x01FFFFFFu) + 16 <= kRamSize) {
        u8* p = ram_ptr(ram, a);
        wr64(p, lo); wr64(p + 8, hi);
        return;
    }
    g_diag_slow128_wr++;
    if (u8* m = simple_mem(sys, a, 16)) {
        wr64(m, lo); wr64(m + 8, hi);
        return;
    }
    sys->io_write128(a & 0x1FFFFFFFu, lo, hi);
}

u32 Bus::read_word_partial(u32 a, int bytes) {
    u32 v = 0;
    for (int i = 0; i < bytes; i++) v |= (u32)read8(a + i) << (8 * i);
    return v;
}
void Bus::write_word_partial(u32 a, u32 v, int bytes) {
    for (int i = 0; i < bytes; i++) write8(a + i, (u8)(v >> (8 * i)));
}
