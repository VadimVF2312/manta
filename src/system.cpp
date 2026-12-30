// Manta machine core: reset, memory-mapped I/O, interrupts/timers, and the
// EE kernel HLE (cooperative threads, semaphores, syscalls).
#include "system.h"
#include "loader/elf.h"

#include <algorithm>
#include <cstdarg>
#include <cstdio>
#include <cstring>

namespace {

constexpr u32 kExitTrampoline = 0x0007FFE0u;  // li v1, 0x23 (ExitGuestThread); syscall
constexpr u32 kIrqTrampoline = 0x0007FFF0u;   // li v1, 5 (ExceptionEpilogue); syscall
constexpr u32 kSysRetTrampoline = 0x0007FFD0u; // return from a guest syscall handler
constexpr u32 kSyscallTableAddr = 0x00030000u; // guest-visible syscall table (KSEG0 0x80030000)
constexpr u32 kSyscallTableSlots = 0x400u;     // reserved entries (0x00..0xFF are dispatched)
constexpr u32 kSyscallTableBytes = kSyscallTableSlots * 4u;
constexpr u32 kSargsAddr = 0x00010000u;
constexpr u32 kRamEnd = kRamSize;             // 0x02000000

static bool read_cstr(System& s, u32 addr, std::string& out, size_t max_len = 1024) {
    out.clear();
    for (size_t i = 0; i < max_len; i++) {
        u8 ch = s.bus.read8(addr + (u32)i);
        if (ch == 0) return true;
        out.push_back((char)ch);
    }
    return false;
}

static inline void set_ret(EeCpu& c, u32 v) { set_gpr32(c, 2, v); }
static inline void set_ret64(EeCpu& c, u64 v) { set_gpr64(c, 2, v); }

static void init_ctx(EeCpu& ctx, System* sys, u32 id, u32 pc, u32 gp, u32 sp, u32 ra, u32 a0) {
    ctx = EeCpu{};
    ctx.sys = sys;
    ctx.thread_id = id;
    ctx.cop0[12] = 0x7001FF01u;   // IE, EIE, IM=0xFF, CU0-2
    ctx.cop0[15] = 0x00002E20u;   // PRId: EE
    ctx.cop0[16] = 0x00000440u;   // Config
    ctx.pc = pc;
    ctx.gpr[28][0] = sext32to64(gp);
    ctx.gpr[29][0] = sext32to64(sp);
    ctx.gpr[30][0] = sext32to64(ra);
    ctx.gpr[4][0] = sext32to64(a0);
    ctx.gpr[2][0] = 0;
}

}  // namespace

// ---------------------------------------------------------------------------------------------
// Construction / reset
// ---------------------------------------------------------------------------------------------

System::System() {
    bus.sys = this;
    cpu.sys = this;
    gs.vram = reinterpret_cast<u8*>(vram);
    threads.reserve(256);
    semas.reserve(256);
    handlers.reserve(128);
    reset();
}

System::~System() = default;

void System::reset() {
    bus.reset();
    memset(vram, 0, sizeof(vram));
    memset(vu0_code, 0, sizeof(vu0_code));
    memset(vu0_data, 0, sizeof(vu0_data));
    memset(vu1_code, 0, sizeof(vu1_code));
    memset(vu1_data, 0, sizeof(vu1_data));

    cpu = EeCpu{};
    cpu.sys = this;
    cpu.thread_id = 1;
    cpu.cop0[12] = 0x7001FF01u;
    cpu.cop0[15] = 0x00002E20u;
    cpu.cop0[16] = 0x00000440u;
    cpu.pc = 0xBFC00000u;

    for (auto& t : timers) t = EeTimer{};
    i_stat = i_mask = 0;
    counter = 0;
    for (auto& ch : dmac) ch = DmacChannel{};
    d_ctrl = d_stat = d_pcr = d_sqwc = d_rbsr = d_rbor = d_stadr = 0;
    d_enable_w = 0;
    for (int i = 0; i < 2; i++) vif_reset(i);
    gif_reset();
    gs_reset();
    sif = Sif{};
    // The IOP has finished booting and initialized SIFCMD by the time a game runs.
    // Mirror what sif_cmd_init() waits for on SMFLAG (SIFINIT | CMDINIT | BOOTEND),
    // and expose a plausible IOP-side SIF command buffer address in SMCOM.
    sif.smflag = 0x70000u;
    sif.smcom = 0x00080000u;

    kcfg = KernelConfig{};
    // ConfigParam: version 2 (OSD2 + extended languages), language English, non-Japanese.
    kcfg.osd_config[0] = (2u << 13) | (1u << 16) | (1u << 4);
    kcfg.osd_config2[0] = 0x02010000u;  // format 0, flags 0, version 2, language 1

    threads.clear();
    semas.clear();
    handlers.clear();
    current_thread = 1;
    next_thread_id = 2;
    next_sema_id = 1;
    run_seq = 0;
    exit_requested = false;
    halt_cpu = false;
    exit_code = 0;
    main_pc = 0;
    main_gp = 0;
    heap_end = 0;
    stack_alloc = kRamEnd - 0x40000u;  // below the default 128 KB main stack
    args_addr = kSargsAddr;
    irq_saved.clear();
    syscall_saved.clear();
    irq_ack_bit = 0;
    irq_ack_dmac = 0xFFFFFFFFu;
    in_irq = false;
    idle = false;
    vsync_flag_ptr = vsync_csr_ptr = 0;
    cpu_timer_handler = 0;
    cpu_timer = 0;
    kput_buf.clear();
    next_vblank = vblank_period;
    insns_run = blocks_run = dma_transfers = gs_prims = 0;
    memset(syscall_counts, 0, sizeof(syscall_counts));
    gs.frame_count = 0;
    log.clear();
    recent_prints.clear();

    // Fixed trampolines in low RAM (unused by normal ELF layouts based at 0x00100000).
    u8* p = bus.ram;
    wr32(p + kExitTrampoline + 0, 0x24030023u);  // addiu v1, zero, 0x23 (ExitGuestThread)
    wr32(p + kExitTrampoline + 4, 0x0000000Cu);  // syscall
    wr32(p + kExitTrampoline + 8, 0);
    wr32(p + kIrqTrampoline + 0, 0x24030005u);   // addiu v1, zero, 5 (ExceptionEpilogue)
    wr32(p + kIrqTrampoline + 4, 0x0000000Cu);   // syscall
    wr32(p + kIrqTrampoline + 8, 0);
    // Internal trampoline: a guest syscall handler returns here and its syscall is
    // recognized by the syscall PC check in System::syscall below.
    wr32(p + kSysRetTrampoline + 0, 0x240301F0u); // addiu v1, zero, 0x1F0
    wr32(p + kSysRetTrampoline + 4, 0x0000000Cu); // syscall
    wr32(p + kSysRetTrampoline + 8, 0);
    memset(bus.ram + kSyscallTableAddr, 0, kSyscallTableBytes);
    irq_return_addr = kIrqTrampoline;
    thread_exit_addr = kExitTrampoline;
}

void System::load_bios(const u8* data, u32 size) {
    memset(bus.bios, 0, sizeof(bus.bios));
    if (data && size) {
        u32 n = std::min<u32>(size, kBiosSize);
        memcpy(bus.bios, data, n);
    }
    bus.bios_loaded = true;
}

bool System::load_ram(u32 addr, const u8* data, u32 size) {
    if (!Bus::in_ram(addr)) return false;
    u32 off = addr & 0x01FFFFFFu;
    if (off + size > kRamSize) return false;
    memcpy(bus.ram + off, data, size);
    return true;
}

void System::logf(const char* fmt, ...) {
    char buf[1024];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    if ((size_t)n >= sizeof(buf)) n = (int)sizeof(buf) - 1;
    log.append(buf, (size_t)n);
    if (log.size() > (1u << 20)) log.erase(0, log.size() - (1u << 19));
    if (log_cb) log_cb(buf);
}

// ---------------------------------------------------------------------------------------------
// Interrupt controller / timers
// ---------------------------------------------------------------------------------------------

void System::intc_raise(u32 bit) {
    if (bit < 32) i_stat |= (1u << bit);
}

bool System::intr_pending() const { return (i_stat & i_mask) != 0; }

void System::timers_update(int n, u64 now) {
    if (n < 0 || n > 3) return;
    EeTimer& t = timers[n];
    if (now <= t.last_count) { t.last_count = now; return; }
    u64 delta = now - t.last_count;
    if (!(t.mode & 0x80)) { t.last_count = now; return; }
    u64 div = 1;
    switch (t.mode & 3) {
        case 0: div = 1; break;
        case 1: div = 16; break;
        case 2: div = 256; break;
        default: div = 9370; break;  // HBLANK (approx NTSC line)
    }
    u64 inc = delta / div;
    if (inc == 0) return;
    t.last_count += inc * div;  // keep the fractional remainder

    const u32 comp = t.comp & 0xFFFF;
    u64 c = (u64)(t.count & 0xFFFF);
    u64 end = c + inc;
    bool cmp_event = false;
    bool ovf_event = false;

    if (t.mode & 0x40) {  // clear-on-compare (CUE): 0..comp-1 then reset
        if (comp == 0) {
            end = 0;
        } else if (end >= comp) {
            cmp_event = true;
            end %= comp;
        }
    } else {
        if (end > 0xFFFF) ovf_event = true;
        // Compare match: the counter passes through COMP.
        if (comp == 0) {
            if (c == 0 && inc > 0) cmp_event = true;
        } else if (c < comp && end >= comp) {
            cmp_event = true;
        }
        end &= 0xFFFF;
    }
    t.count = (u32)(end & 0xFFFF);

    if (cmp_event) {
        bool was = (t.mode & 0x400) != 0;
        t.mode |= 0x400;
        if (!was && (t.mode & 0x100)) {
            intc_raise(9 + (u32)n);
        }
    }
    if (ovf_event) {
        bool was = (t.mode & 0x800) != 0;
        t.mode |= 0x800;
        if (!was && (t.mode & 0x200)) intc_raise(9 + (u32)n);
    }
}

void System::timers_tick(u32 cycles) {
    counter += cycles;
    for (int i = 0; i < 4; i++) timers_update(i, counter);
}

u32 System::timers_read(int n, u32 off) {
    if (n < 0 || n > 3) return 0;
    timers_update(n, counter);
    EeTimer& t = timers[n];
    switch (off & 0x7FF) {
        case 0x00: return t.count & 0xFFFF;
        case 0x10: return t.mode;
        case 0x20: return t.comp & 0xFFFF;
        case 0x30: return t.hold & 0xFFFF;
        default: return 0;
    }
}

void System::timers_write(int n, u32 off, u32 v) {
    if (n < 0 || n > 3) return;
    timers_update(n, counter);
    EeTimer& t = timers[n];
    switch (off & 0x7FF) {
        case 0x00: t.count = v & 0xFFFF; break;
        case 0x10: {
            // Interrupt flags are write-0-to-clear: writing 0 clears, 1 preserves.
            u32 keep = (t.mode & 0xC00u) & (v & 0xC00u);
            bool was_enabled = (t.mode & 0x80u) != 0;
            t.mode = (v & ~0xC00u) | keep;
            if (!was_enabled && (t.mode & 0x80u)) t.last_count = counter;
            break;
        }
        case 0x20: t.comp = v & 0xFFFF; break;
        case 0x30: t.hold = v & 0xFFFF; break;
        default: break;
    }
}

// ---------------------------------------------------------------------------------------------
// I/O dispatch
// ---------------------------------------------------------------------------------------------

u32 System::io_read(u32 p, int size) {
    (void)size;
    // EE timers: 0x10000000 + n*0x800
    if (p >= 0x10000000u && p < 0x10002000u) {
        int n = (int)((p - 0x10000000u) >> 11);
        return timers_read(n, p & 0x7FF);
    }
    if (p >= 0x10003000u && p < 0x10003800u) return gif_read(p - 0x10003000u);
    if (p >= 0x10003800u && p < 0x10003C00u) return vif_read(0, p - 0x10003800u);
    if (p >= 0x10003C00u && p < 0x10004000u) return vif_read(1, p - 0x10003C00u);
    if (p >= 0x10004000u && p < 0x10007000u) return 0;  // FIFO reads are not meaningful
    if (p >= 0x10008000u && p < 0x1000E000u) return dmac_read(p - 0x10008000u);
    if (p >= 0x1000E000u && p < 0x1000E100u) return dmac_read(0x6000u + (p - 0x1000E000u));
    if (p >= 0x1000F000u && p < 0x1000F020u) {
        u32 off = p - 0x1000F000u;
        if (off == 0x00) return i_stat;
        if (off == 0x10) return i_mask;
        return 0;
    }
    if (p >= 0x1000F200u && p < 0x1000F280u) {
        u32 off = p - 0x1000F200u;
        switch (off) {
            case 0x00: return sif.mscom;
            case 0x10: return sif.smcom;
            case 0x20: return sif.msflag;
            case 0x30: return sif.smflag;
            case 0x40: return sif.ctrl;
            default: return 0;
        }
    }
    if (p == 0x1000F520u) return d_enable_w | 0x30000000u;
    if (p >= 0x12000000u && p < 0x12002000u) return gs_priv_read(p - 0x12000000u, size);
    return 0;
}

void System::io_write(u32 p, u32 v, int size) {
    (void)size;
    if (p >= 0x10000000u && p < 0x10002000u) {
        int n = (int)((p - 0x10000000u) >> 11);
        timers_write(n, p & 0x7FF, v);
        return;
    }
    if (p >= 0x10003000u && p < 0x10003800u) { gif_write(p - 0x10003000u, v); return; }
    if (p >= 0x10003800u && p < 0x10003C00u) { vif_write(0, p - 0x10003800u, v); return; }
    if (p >= 0x10003C00u && p < 0x10004000u) { vif_write(1, p - 0x10003C00u, v); return; }
    if (p >= 0x10004000u && p < 0x10005000u) { vif_push32(0, v); return; }
    if (p >= 0x10005000u && p < 0x10006000u) { vif_push32(1, v); return; }
    if (p >= 0x10006000u && p < 0x10007000u) {
        gif.fifo_words[gif.fifo_n++] = v;
        if (gif.fifo_n == 4) {
            gif.fifo_n = 0;
            u64 lo = (u64)gif.fifo_words[0] | ((u64)gif.fifo_words[1] << 32);
            u64 hi = (u64)gif.fifo_words[2] | ((u64)gif.fifo_words[3] << 32);
            gif_push_qword(lo);
            gif_push_qword(hi);
        }
        return;
    }
    if (p >= 0x10008000u && p < 0x1000E000u) { dmac_write(p - 0x10008000u, v); return; }
    if (p >= 0x1000E000u && p < 0x1000E100u) { dmac_write(0x6000u + (p - 0x1000E000u), v); return; }
    if (p == 0x1000F000u) { i_stat &= ~v; return; }
    if (p == 0x1000F010u) { i_mask = v; return; }
    if (p == 0x1000F180u) {
        char ch = (char)(v & 0xFF);
        if (ch == '\r') return;
        if (ch == '\n') {
            logf("[ee] %s\n", kput_buf.c_str());
            kput_buf.clear();
        } else {
            kput_buf.push_back(ch);
            if (kput_buf.size() > 512) {
                logf("[ee] %s\n", kput_buf.c_str());
                kput_buf.clear();
            }
        }
        return;
    }
    if (p >= 0x1000F200u && p < 0x1000F280u) {
        u32 off = p - 0x1000F200u;
        switch (off) {
            case 0x00: sif.mscom = v; break;
            case 0x10: sif.smcom = v; break;
            case 0x20: sif.msflag &= ~v; break;
            case 0x30: sif.smflag &= ~v; break;
            case 0x40: sif.ctrl = v; break;
            default: break;
        }
        return;
    }
    if (p == 0x1000F590u) { d_enable_w = v; return; }
    if (p >= 0x12000000u && p < 0x12002000u) { gs_priv_write(p - 0x12000000u, v, size); return; }
}

void System::io_write128(u32 p, u64 lo, u64 hi) {
    if (p >= 0x10004000u && p < 0x10005000u) { vif_push128(0, lo, hi); return; }
    if (p >= 0x10005000u && p < 0x10006000u) { vif_push128(1, lo, hi); return; }
    if (p >= 0x10006000u && p < 0x10007000u) {
        gif_push_qword(lo);
        gif_push_qword(hi);
        return;
    }
    if (p >= 0x12000000u && p < 0x12002000u) {
        gs_priv_write(p - 0x12000000u + 0, (u32)lo, 4);
        gs_priv_write(p - 0x12000000u + 4, (u32)(lo >> 32), 4);
        gs_priv_write(p - 0x12000000u + 8, (u32)hi, 4);
        gs_priv_write(p - 0x12000000u + 12, (u32)(hi >> 32), 4);
        return;
    }
}

// Privileged GS registers: only CSR and SIGLBLID are readable; everything else mirrors CSR.
static u64* gs_priv_slot(Gs& g, u32 base) {
    switch (base) {
        case 0x0000: return &g.pmode;
        case 0x0010: return &g.smode1;
        case 0x0020: return &g.smode2;
        case 0x0030: return &g.srfsh;
        case 0x0040: return &g.synch1;
        case 0x0050: return &g.synch2;
        case 0x0060: return &g.syncv;
        case 0x0070: return &g.dispfb1;
        case 0x0080: return &g.display1;
        case 0x0090: return &g.dispfb2;
        case 0x00A0: return &g.display2;
        case 0x00B0: return &g.extbuf;
        case 0x00C0: return &g.extdata;
        case 0x00D0: return &g.extwrite;
        case 0x00E0: return &g.bgcolor;
        case 0x1000: return &g.csr;
        case 0x1010: return &g.imr;
        case 0x1040: return &g.busdir;
        case 0x1080: return &g.siglblid;
        default: return nullptr;
    }
}

u32 System::gs_priv_read(u32 p, int size) {
    (void)size;
    u32 base = p & ~7u;
    u32 shift = (p & 4u) ? 32u : 0u;
    if (base == 0x1000u) return (u32)(gs.csr >> shift);
    if (base == 0x1010u) return (u32)(gs.imr >> shift);
    if (base == 0x1080u) return (u32)(gs.siglblid >> shift);
    // Other privileged registers mirror CSR on reads.
    return (u32)(gs.csr >> shift);
}

void System::gs_priv_write(u32 p, u32 v, int size) {
    (void)size;
    u32 base = p & ~7u;
    u32 shift = (p & 4u) ? 32u : 0u;
    if (base == 0x1000u) {
        // CSR: only the low 32-bit write carries flags/actions.
        if (shift == 0) {
            if (v & 0x200u) {  // RESET
                gs_reset();
                return;
            }
            if (v & 0x01u) gs.csr &= ~0x01ull;  // SIGNAL ack
            if (v & 0x02u) gs.csr &= ~0x02ull;  // FINISH ack
            if (v & 0x04u) gs.csr &= ~0x04ull;  // HSINT ack
            if (v & 0x08u) gs.csr &= ~0x08ull;  // VSINT ack
            if (v & 0x10u) gs.csr &= ~0x10ull;  // EDWINT ack
        }
        return;
    }
    if (base == 0x1010u) {
        if (shift == 0) {
            gs.imr = (u64)((v & 0x1F00u) | 0x6000u);
            // Pending CSRs assert INTC bit 0 as soon as their mask bit clears.
            if (((gs.csr & 0x01ull) && !(gs.imr & 0x100ull)) ||
                ((gs.csr & 0x02ull) && !(gs.imr & 0x200ull))) {
                intc_raise(0);
            }
        }
        return;
    }
    if (base == 0x1040u) {
        if (shift == 0) gs.busdir = v & 1u;
        return;
    }
    u64* slot = gs_priv_slot(gs, base);
    if (slot) {
        u64 mask = ~(0xFFFFFFFFull << shift);
        *slot = (*slot & mask) | ((u64)v << shift);
    }
}

// ---------------------------------------------------------------------------------------------
// VBlank and interrupt dispatch
// ---------------------------------------------------------------------------------------------

void System::vblank() {
    gs.frame_count++;
    gs.csr |= 0x08ull;  // VSINT flag
    intc_raise(2);      // VBLANK start
    intc_raise(3);      // VBLANK end
    if (vsync_flag_ptr) bus.write32(vsync_flag_ptr, 1);
    if (vsync_csr_ptr) bus.write64(vsync_csr_ptr, gs.csr);
    // Hardware interrupts are generated continuously; the GS VSINT flag is sticky until acked.
}

void System::check_irq(EeCpu& c) {
    // Advance the synthetic IOP packet queue / client state machine before checking for
    // pending interrupts, so newly queued IOP->EE packets can be delivered right away.
    sif_iop_pump();
    if (in_irq || !irq_saved.empty()) return;
    if (exit_requested || halt_cpu) return;
    u32 pend = i_stat & i_mask;
    u32 dmac_pend = d_stat & ((d_stat >> 16) & 0x3FFu) & 0x3FFu;
    if (!pend && !dmac_pend) return;
    u32 status = c.cop0[12];
    if (!(status & 0x01u) || !(status & 0x10000u) || (status & 0x02u) || (status & 0x04u)) return;

    // DMAC channel interrupt (EE INT1): serviced independently of the INTC mask.
    while (dmac_pend) {
        u32 ch = 0;
        while (ch < 10 && !(dmac_pend & (1u << ch))) ch++;
        if (ch >= 10) break;
        IntcHandler* found = nullptr;
        for (auto& h : handlers) {
            if (h.used && h.enabled && h.dmac && h.cause == ch) { found = &h; break; }
        }
        if (!found) {
            // No handler registered: acknowledge the channel status bit directly.
            d_stat &= ~(1u << ch);
            dmac_pend = d_stat & ((d_stat >> 16) & 0x3FFu) & 0x3FFu;
            continue;
        }
        irq_ack_bit = 0;
        irq_ack_dmac = ch;
        irq_saved.push_back(c);
        in_irq = true;
        logf("[irq] enter dmac ch=%u handler=%08x pc=%08x ra=%08x d_stat=%08x\n",
             ch, found->fn, c.pc, gpr32(c, 31), d_stat);
        c.stop = 0;
        c.branch_pending = 0;
        c.branch_flag = 0;
        c.gpr[4][0] = sext32to64(ch);
        c.gpr[31][0] = sext32to64(irq_return_addr);
        c.pc = found->fn;
        return;
    }

    if (!pend) return;
    u32 bit = 0;
    while (bit < 32 && !(pend & (1u << bit))) bit++;
    if (bit >= 32) return;

    IntcHandler* found = nullptr;
    for (auto& h : handlers) {
        if (h.used && h.enabled && !h.dmac && h.cause == bit) { found = &h; break; }
    }
    if (!found) {
        // Kernel acknowledges unhandled enabled interrupts.
        i_stat &= ~(1u << bit);
        return;
    }
    irq_ack_bit = 1u << bit;
    irq_ack_dmac = 0xFFFFFFFFu;
    irq_saved.push_back(c);
    in_irq = true;
    logf("[irq] enter intc bit=%u handler=%08x pc=%08x ra=%08x i_stat=%08x\n",
         bit, found->fn, c.pc, gpr32(c, 31), i_stat);
    c.stop = 0;
    c.branch_pending = 0;
    c.branch_flag = 0;
    c.gpr[4][0] = sext32to64(bit);
    c.gpr[31][0] = sext32to64(irq_return_addr);
    c.pc = found->fn;
}

// ---------------------------------------------------------------------------------------------
// Synthetic IOP: SIF command channel
// ---------------------------------------------------------------------------------------------
//
// A PS2 game talks to the IOP over SIF DMA. The EE side of the SIF command protocol is
// driven entirely by guest code (interrupt handler on DMAC channel 5), so we only have to
// play the IOP endpoint: consume EE->IOP command packets and deliver IOP->EE packets through
// the game's own receive buffer with a DMAC channel 5 completion interrupt.

void System::sif_raise_dmac5() {
    // SIF0 transfer (IOP -> EE) completed. The guest's DMAC channel 5 handler drains the
    // command buffer. D_STAT status bit 5 is only acted on when its mask bit is set.
    dmac[5].chcr &= ~0x100u;
    d_stat |= (1u << 5);
}

void System::sif_iop_send_packet(const u32* words, u32 word_count) {
    if (!sif.ee_pktbuf) {
        logf("[sif] cannot send packet: EE packet buffer is unknown\n");
        return;
    }
    sif.tx_queue.emplace_back(words, words + word_count);
    sif_iop_pump();
}

// Queue an RPC bind request from the synthetic IOP (playing PFS.IRX) to the game's
// EE-side RPC server SID 0x791. The EE replies with a REND packet carrying the server
// pointers, which we capture in sif_iop_receive.
void System::sif_iop_queue_ee_bind() {
    u32 w[16] = {};
    w[0] = 0x40u;          // psize:8 | dsize:24 (no extra data)
    w[1] = 0;
    w[2] = 0x80000009u;    // SIF_CMD_RPC_BIND
    w[3] = 0;
    w[4] = 6;              // rec_id
    w[5] = sif.pfs_pkt;
    w[6] = sif.pfs_rpc_id++;
    w[7] = sif.pfs_cd;
    w[8] = 0x791u;         // SID
    sif_iop_send_packet(w, 16);
}

// Send an RPC call from the synthetic IOP (PFS.IRX) to the game's EE-side server 0x791.
// The payload is written directly into the EE server buffer (cd->buf) learned from bind.
void System::sif_iop_send_ee_call(u32 rpc_number, const std::vector<u8>& payload,
                                  u32 recvbuf, u32 recv_size, u32 rmode) {
    if (sif.pfs_buf && !payload.empty()) {
        for (size_t i = 0; i < payload.size(); i++)
            bus.write8(sif.pfs_buf + (u32)i, payload[i]);
    }
    u32 w[16] = {};
    w[0] = 0x40u | (((u32)payload.size() & 0xFFFFFFu) << 8);
    w[1] = payload.empty() ? 0u : sif.pfs_buf;
    w[2] = 0x8000000Au;    // SIF_CMD_RPC_CALL
    w[3] = 0;
    w[4] = 6;              // rec_id
    w[5] = sif.pfs_pkt;
    w[6] = sif.pfs_rpc_id++;
    w[7] = sif.pfs_cd;
    w[8] = rpc_number;
    w[9] = (u32)payload.size();
    w[10] = recvbuf;
    w[11] = recv_size;
    w[12] = rmode;
    w[13] = sif.pfs_sd;
    sif_iop_send_packet(w, 16);
}

void System::sif_iop_pump() {
    // Retry binding the synthetic PFS client if the EE server was not registered yet.
    if (sif.pfs_state == 1) {
        if (sif.pfs_retry > 0) {
            sif.pfs_retry--;
        } else if (sif.tx_queue.empty()) {
            sif.pfs_state = 2;
            sif_iop_queue_ee_bind();
        }
    }
    if (sif.tx_queue.empty() || !sif.ee_pktbuf) return;
    // Only deliver when the previous SIF0 packet has been acknowledged and consumed.
    if (d_stat & (1u << 5)) return;
    if ((bus.read32(sif.ee_pktbuf) & 0xFFu) != 0) return;
    std::vector<u32> pkt = std::move(sif.tx_queue.front());
    sif.tx_queue.erase(sif.tx_queue.begin());
    for (size_t i = 0; i < pkt.size(); i++)
        bus.write32(sif.ee_pktbuf + (u32)i * 4u, pkt[i]);
    sif_raise_dmac5();
}

void System::pfs_process_pending() {
    for (size_t i = 0; i < sif.pfs_pending.size();) {
        auto& p = sif.pfs_pending[i];
        if (p.delay > 0) {
            p.delay--;
            i++;
            continue;
        }
        // The read submit path marks the slot busy (-2) after SendRpc returns; wait
        // until that store has happened before publishing the completion status.
        if (p.ctrl && bus.read32(p.ctrl + 0x44u) != (u32)-2 && p.wait < 64) {
            p.wait++;
            i++;
            continue;
        }
        if (p.ctrl) {
            for (size_t k = 0; k < p.tail.size(); k++)
                bus.write8(p.ctrl + (u32)k, p.tail[k]);
            bus.write32(p.ctrl + 0x40u, p.progress);
            bus.write32(p.ctrl + 0x44u, p.status);
        }
        if (p.status == 0) {
            if (sif.pfs_state == 3 && sif.pfs_sd) {
                // Mirrors PFS.IRX's rpc 0 notification to the EE-side audio server.
                sif_iop_send_ee_call(0u, {}, 0, 0, 1);
            } else {
                logf("[pfs] read completed but client not bound (state=%d sd=%08x)\n",
                     sif.pfs_state, sif.pfs_sd);
            }
        }
        sif.pfs_pending.erase(sif.pfs_pending.begin() + (long)i);
    }
}

void System::sif_iop_send_cmd(u32 cid, const u32* extra, u32 extra_words) {
    u32 psize = 16u + extra_words * 4u;
    std::vector<u32> pkt(psize / 4u, 0);
    pkt[0] = (psize & 0xFFu);   // psize:8 | dsize:24
    pkt[1] = 0;                 // dest
    pkt[2] = cid;
    pkt[3] = 0;                 // opt
    for (u32 i = 0; i < extra_words; i++) pkt[4 + i] = extra[i];
    sif_iop_send_packet(pkt.data(), (u32)pkt.size());
}

void System::sif_iop_send_rend(const u32* req, u32 req_cid, u32 sd, u32 buf, u32 cbuf,
                               const u8* data, u32 data_size, u32 data_dest) {
    if (data && data_size && data_dest) {
        for (u32 i = 0; i < data_size; i++) bus.write8(data_dest + i, data[i]);
    }
    u32 w[16] = {};
    // ps2sdk's IOP sifrpc always sends REND packets as 64-byte blocks.
    w[0] = 0x40u | ((data_size & 0xFFFFFFu) << 8);
    w[1] = data_size ? data_dest : 0;
    w[2] = 0x80000008u;  // SIF_CMD_RPC_END
    w[3] = 0;
    w[4] = req[4];       // rec_id
    w[5] = req[5];       // pkt_addr
    w[6] = req[6];       // rpc_id
    w[7] = req[7];       // cd (EE client data)
    w[8] = req_cid;
    w[9] = sd;
    w[10] = buf;
    w[11] = cbuf;
    sif_iop_send_packet(w, 16);
}

static void put_u32(std::vector<u8>& out, u32 v) {
    out.push_back((u8)(v & 0xFF));
    out.push_back((u8)((v >> 8) & 0xFF));
    out.push_back((u8)((v >> 16) & 0xFF));
    out.push_back((u8)((v >> 24) & 0xFF));
}

static u32 get_u32(const u8* p, u32 size, u32 off) {
    if (!p || off + 4 > size) return 0;
    return (u32)p[off] | ((u32)p[off + 1] << 8) | ((u32)p[off + 2] << 16) | ((u32)p[off + 3] << 24);
}

// Minimal synthetic IOP RPC server responses. Filled in per service as games need them.
u32 System::sif_iop_rpc_call(u32 sid, u32 rpc_number, const u8* send, u32 send_size,
                             std::vector<u8>& reply) {
    reply.clear();
    logf("[sif] RPC call sid=%08x rpc=%u send=%u bytes\n", sid, rpc_number, send_size);
    if (send && send_size) {
        std::string hex;
        for (u32 i = 0; i < send_size && i < 64; i++) {
            char b[4];
            std::snprintf(b, sizeof(b), "%02x", send[i]);
            hex += b;
        }
        logf("[sif]   payload: %s\n", hex.c_str());
    }
    if (sid == 0x80000006u && rpc_number == 255u) {
        // IOP firmware version as four ASCII characters ("2800" = IOPRP280.IMG).
        const char ver[4] = {'2', '8', '0', '0'};
        reply.insert(reply.end(), ver, ver + 4);
        return 1;
    }
    if (sid == 0x80000006u && rpc_number == 0u) {
        // LOADFILE module load: reply is _lf_module_load_arg's {result, modres}.
        put_u32(reply, 0u);
        put_u32(reply, 0u);
        return 1;
    }
    if (sid == 0x80000592u && rpc_number == 0u) {
        // CDVDFSV init (cdvdfsv_rpc1_outpacket_t): retres, cdvdfsv_ver, cdvdman_ver, debug_mode.
        put_u32(reply, 1u);
        put_u32(reply, 0x0226u);  // cdvd_ee_driver 2.38
        put_u32(reply, 0x0226u);  // cdvdman
        put_u32(reply, 0u);
        return 1;
    }
    if (sid == 0x80000593u) {
        if (rpc_number == 34u) {  // CD_SCMD_MMODE: arg is media mode; returns success.
            put_u32(reply, 1u);
            return 1;
        }
    }
    if (sid == 0x00000791u && rpc_number == 4u) {
        // PFS.IRX "open EE pack": the path names the pack file that the game will later
        // address through "bigfiles\..." shortcut reads (e.g. "\PACK_EE.PAK;1").
        std::string p;
        for (u32 i = 0; send && i < send_size && i < 0x60u && send[i]; i++)
            p.push_back((char)send[i]);
        if (!p.empty()) {
            sif.pfs_pack_path = p;
            logf("[pfs] EE pack selected \"%s\"\n", p.c_str());
            return 1u;
        }
        return 0u;
    }
    if (sid == 0x00000791u && rpc_number == 0u) {
        // PFS.IRX read request. Request layout (0x70 bytes):
        //   +0x00 path[0x60], +0x5f priority, +0x60 EE control block ptr,
        //   +0x64 start block (<=0 = start of file), +0x68 size, +0x6c EE dest,
        //   +0x70 extra, +0x74 cb, +0x78 cbarg, +0x7c flag.
        // PFS reads in 0x8000-byte chunks; the final partial 64-byte block is passed
        // through the control block tail buffer (control+0x00.., +0x40 length) and
        // copied into place by the EE sound engine (0x30bc48). Completion is signalled
        // by an RPC 0 call to the game's EE-side SID 0x791 server, which signals the
        // sound engine semaphore.
        if (!send || send_size < 0x70) {
            logf("[pfs] malformed read request (size=%u)\n", send_size);
            return 0;
        }
        char path[0x60];
        memcpy(path, send, 0x60);
        path[0x5f] = 0;
        u32 ctrl = get_u32(send, send_size, 0x60);
        u32 arg = get_u32(send, send_size, 0x64);
        u32 size = get_u32(send, send_size, 0x68);
        u32 dest = get_u32(send, send_size, 0x6c);
        std::vector<u8> data;
        bool ok = false;
        u64 off = (arg > 0 && arg < 0x10000000u) ? (u64)arg << 11 : 0;
        auto load_range = [&](const std::string& p, u64 o) -> bool {
            data.clear();
            if (file_range_loader) return file_range_loader(p, o, size, data);
            if (file_loader) {
                std::vector<u8> whole;
                if (!file_loader(p, whole)) return false;
                size_t a = o < whole.size() ? (size_t)o : whole.size();
                size_t n = std::min<size_t>((size_t)size, whole.size() - a);
                data.assign(whole.begin() + a, whole.begin() + a + n);
                return true;
            }
            return false;
        };
        bool shortcut = false;
        if (size > 0 && size <= 0x4000000u) {
            ok = load_range(path, off);
            if (!ok && arg > 0 && !sif.pfs_pack_path.empty()) {
                // PFS.IRX "filename shortcut": paths such as "bigfiles\groups.dat" are not
                // disc files; they address the EE pack opened by rpc 4 in 2048-byte blocks.
                u64 poff = (u64)arg << 11;
                std::vector<u8> pdata;
                bool pok = false;
                if (file_range_loader) {
                    pok = file_range_loader(sif.pfs_pack_path, poff, size, pdata);
                } else if (file_loader) {
                    std::vector<u8> whole;
                    pok = file_loader(sif.pfs_pack_path, whole);
                    if (pok) {
                        size_t a = poff < whole.size() ? (size_t)poff : whole.size();
                        size_t n = std::min<size_t>((size_t)size, whole.size() - a);
                        pdata.assign(whole.begin() + a, whole.begin() + a + n);
                    }
                }
                if (pok && pdata.size() == (size_t)size) {
                    data = std::move(pdata);
                    off = poff;
                    ok = true;
                    shortcut = true;
                    logf("[pfs] shortcut \"%s\" -> \"%s\" block=%u (file offset %llu)\n",
                         path, sif.pfs_pack_path.c_str(), arg,
                         (unsigned long long)poff);
                }
            }
        }
        (void)shortcut;
        u32 progress = size & 0x3fu;
        u32 main_len = size - progress;
        size_t avail = data.size();
        size_t have = std::min<size_t>((size_t)main_len, avail);
        if (ok) {
            for (size_t i = 0; i < have; i++)
                bus.write8(dest + (u32)i, data[i]);
            Sif::PendingPfsRead pend;
            pend.ctrl = ctrl;
            pend.progress = progress;
            pend.status = 0;
            pend.tail.resize(progress);
            for (u32 i = 0; i < progress; i++)
                pend.tail[i] = (main_len + i < avail) ? data[main_len + i] : 0;
            sif.pfs_pending.push_back(std::move(pend));
            logf("[pfs] read \"%s\" off=%llu size=%u dest=%08x ctrl=%08x (%u bytes, tail %u)\n",
                 path, (unsigned long long)off, size, dest, ctrl, (u32)data.size(), progress);
        } else {
            logf("[pfs] read FAILED \"%s\" size=%u dest=%08x ctrl=%08x\n",
                 path, size, dest, ctrl);
            if (ctrl) {
                Sif::PendingPfsRead pend;
                pend.ctrl = ctrl;
                pend.status = (u32)-3;
                sif.pfs_pending.push_back(std::move(pend));
            }
        }
        return ok ? 1u : 0u;
    }
    return 0;
}

void System::sif_iop_receive(u32 src, u32 dst, u32 size, u32 attr) {
    // Transfers without SIF_DMA_ERT carry the extra data block of an RPC call (EE -> IOP).
    if (!(attr & 0x40u)) {
        if (size > 0 && size <= 0x100000u) {
            sif.extra.resize(size);
            for (u32 i = 0; i < size; i++) sif.extra[i] = bus.read8(src + i);
            sif.extra_dst = dst;
            sif.extra_size = size;
        }
        return;
    }
    if (size < 16 || size > 128) return;
    u32 hdr0 = bus.read32(src + 0);
    u32 psize = hdr0 & 0xFFu;
    if (psize < 16 || psize > 128 || psize > size) return;
    u32 cid = bus.read32(src + 8);
    u32 opt = bus.read32(src + 12);
    logf("[sif] EE->IOP cmd cid=%08x opt=%08x psize=%u\n", cid, opt, psize);

    u32 req[16] = {};
    u32 words = size / 4u;
    if (words > 16) words = 16;
    for (u32 i = 0; i < words; i++) req[i] = bus.read32(src + i * 4u);

    if (cid == 0x80000002u) {  // SIF_CMD_INIT_CMD
        if (opt == 0) {
            if (psize >= 20) sif.ee_pktbuf = bus.read32(src + 16);
            logf("[sif] SIFCMD init, EE packet buffer=%08x\n", sif.ee_pktbuf);
        } else {
            // RPC initialization handshake: IOP answers with SET_SREG(SREG_RPCINIT, 1).
            u32 extra[2] = {0u, 1u};
            sif_iop_send_cmd(0x80000001u, extra, 2);
            logf("[sif] RPC init handshake -> SET_SREG(RPCINIT=1)\n");
        }
    } else if (cid == 0x80000009u) {  // SIF_CMD_RPC_BIND
        // SifRpcBindPkt: @0x10 rec_id, @0x14 pkt_addr, @0x18 rpc_id, @0x1c cd, @0x20 sid
        u32 sid = req[8];
        Sif::RpcServer* srv = nullptr;
        for (auto& s : sif.rpc_servers) if (s.sid == sid) { srv = &s; break; }
        if (!srv) {
            sif.rpc_servers.emplace_back();
            srv = &sif.rpc_servers.back();
            u32 k = (u32)sif.rpc_servers.size();
            srv->sid = sid;
            srv->sd = 0x00090000u + k * 0x40u;
            srv->buf = 0x00100000u + k * 0x4000u;
            srv->cbuf = srv->buf + 0x2000u;
        }
        logf("[sif] RPC bind sid=%08x cd=%08x -> sd=%08x buf=%08x\n",
             sid, req[7], srv->sd, srv->buf);
        sif_iop_send_rend(req, 0x80000009u, srv->sd, srv->buf, srv->cbuf, nullptr, 0, 0);
        if (sid == 0x791u && sif.pfs_state == 0) {
            // PFS.IRX is active once the game binds its server. It also acts as a client
            // of the game's EE-side server SID 0x791; start that client handshake now.
            logf("[sif] starting synthetic IOP PFS client -> EE SID 0791\n");
            sif.pfs_state = 1;
            sif.pfs_retry = 0;
        }
    } else if (cid == 0x8000000Au) {  // SIF_CMD_RPC_CALL
        // SifRpcCallPkt: @0x14 pkt_addr, @0x18 rpc_id, @0x1c cd, @0x20 rpc_number,
        // @0x24 send_size, @0x28 recvbuf, @0x2c recv_size, @0x30 rmode, @0x34 sd
        u32 rpc_number = req[8];
        u32 send_size = req[9];
        u32 recvbuf = req[10];
        u32 recv_size = req[11];
        u32 sd = req[13];
        Sif::RpcServer* srv = nullptr;
        for (auto& s : sif.rpc_servers) if (s.sd == sd) { srv = &s; break; }
        u32 sid = srv ? srv->sid : 0;
        const u8* send = (sif.extra_size && sif.extra.size() == sif.extra_size) ? sif.extra.data() : nullptr;
        if (!send || send_size > sif.extra_size) send_size = send ? std::min<u32>(send_size, sif.extra_size) : 0;
        std::vector<u8> reply;
        u32 result = sif_iop_rpc_call(sid, rpc_number, send, send_size, reply);
        if (recv_size == 0) reply.clear();
        if (reply.size() > recv_size) reply.resize(recv_size);
        (void)result;
        logf("[sif] RPC call reply sid=%08x rpc=%u recv=%u/%u\n",
             sid, rpc_number, (u32)reply.size(), recv_size);
        sif_iop_send_rend(req, 0x8000000Au, sd ? sd : (srv ? srv->sd : 0),
                          srv ? srv->buf : 0, srv ? srv->cbuf : 0,
                          reply.empty() ? nullptr : reply.data(), (u32)reply.size(), recvbuf);
    } else if (cid == 0x8000000Cu) {  // SIF_CMD_RPC_RDATA (sceSifGetOtherData)
        // SifRpcOtherDataPkt: @0x10 rec_id, @0x14 pkt_addr, @0x18 rpc_id, @0x1c recvbuf,
        // @0x20 src (IOP address), @0x24 dest (EE address), @0x28 size
        u32 dest = req[9];
        u32 rsize = req[10];
        if (rsize > 0x100000u) rsize = 0x100000u;
        std::vector<u8> data(rsize, 0);
        sif_iop_send_rend(req, 0x8000000Cu, req[8], dest, rsize,
                          data.empty() ? nullptr : data.data(), rsize, dest);
    } else if (cid == 0x80000008u) {  // SIF_CMD_RPC_END (EE->IOP RPC completion)
        // SifRpcRendPkt: @0x10 rec_id, @0x14 pkt_addr, @0x18 rpc_id, @0x1c cd,
        // @0x20 request cid, @0x24 sd, @0x28 buf, @0x2c cbuf
        u32 req_cid = req[8];
        logf("[sif] IOP<-EE REND req_cid=%08x cd=%08x sd=%08x buf=%08x cbuf=%08x\n",
             req_cid, req[7], req[9], req[10], req[11]);
        if (req_cid == 0x80000009u && req[7] == sif.pfs_cd) {
            if (req[9] != 0) {
                sif.pfs_sd = req[9];
                sif.pfs_buf = req[10];
                sif.pfs_cbuf = req[11];
                sif.pfs_state = 3;
                logf("[sif] PFS client bound to EE SID 0791: sd=%08x buf=%08x\n",
                     sif.pfs_sd, sif.pfs_buf);
                // PFS.IRX's init thread sends RPC 11 with the progress tuple {0x6a,0x6b,0x6c}
                // (64-byte send buffer, no reply) to the game's EE callback server.
                std::vector<u8> payload(0x40, 0);
                payload[0] = 0x6a; payload[4] = 0x6b; payload[8] = 0x6c;
                sif_iop_send_ee_call(11u, payload, 0, 0, 1);
            } else {
                sif.pfs_state = 1;
                sif.pfs_retry = 16;
            }
        }
    } else if (cid == 0x80000003u) {  // SIF_CMD_RESET_CMD (SifIopReset)
        // SifCmdResetData_t: header(16), arglen, mode, arg[arglen]
        u32 arglen = bus.read32(src + 16);
        u32 mode = bus.read32(src + 20);
        std::string arg;
        for (u32 i = 0; i < arglen && i < 256; i++) {
            char ch = (char)bus.read8(src + 24 + i);
            if (!ch || ch == '\n' || ch == '\r') break;
            arg.push_back(ch);
        }
        logf("[sif] IOP reset arg=\"%s\" mode=%u\n", arg.c_str(), mode);
        sif.rpc_servers.clear();
        sif.tx_queue.clear();
        sif.pfs_state = 0;
        sif.pfs_retry = 0;
        sif.pfs_pending.clear();
        sif.pfs_pack_path.clear();
        sif.ee_pktbuf = 0;
        sif.iop_reset_pending = true;
    } else {
        logf("[sif] unhandled EE->IOP cmd cid=%08x\n", cid);
    }
    sif.extra.clear();
    sif.extra_size = 0;
    sif.extra_dst = 0;
}

// ---------------------------------------------------------------------------------------------
// Machine loop
// ---------------------------------------------------------------------------------------------

void System::start_main(u32 pc, u32 gp, u32 sp, u32 a0) {
    threads.clear();
    semas.clear();
    GuestThread t;
    t.id = 1;
    t.used = true;
    t.status = kThRun;
    t.priority = 0;
    t.init_priority = 0;
    t.entry = pc;
    t.gp = gp;
    t.stack = sp & ~15u;
    t.stack_size = 0;
    init_ctx(t.ctx, this, 1, pc, gp, sp, thread_exit_addr, a0);
    threads.push_back(t);
    current_thread = 1;
    cpu = threads[0].ctx;
    cpu.sys = this;
    cpu.thread_id = 1;
    main_pc = pc;
    main_gp = gp;
    exit_requested = false;
    halt_cpu = false;
    exit_code = 0;
    in_irq = false;
    idle = false;
    irq_saved.clear();
    next_thread_id = 2;
    stack_alloc = kRamEnd - 0x40000u;
    heap_end = 0;
    next_vblank = counter + vblank_period;
}

void System::exec_ps2(u32 entry, u32 gp, int argc, u32 argv_ptr) {
    // The memory image may have changed (e.g. _LoadExecPS2): drop translated blocks so
    // they are recompiled from the current program bytes.
    ee_jit_flush();
    // A freshly started program begins with an unpatched syscall table, like the
    // kernel state reset performed by ExecPS2.
    memset(bus.ram + kSyscallTableAddr, 0, kSyscallTableBytes);
    syscall_saved.clear();
    // Build ps2sdk-compatible sargs_start at kSargsAddr:
    //   struct sargs_start { s32 pid; struct sargs { s32 argc; char* argv[16]; char payload[256]; } args; }
    args_addr = kSargsAddr;
    u32 base = args_addr;
    bus.write32(base + 0, 0);
    bus.write32(base + 4, (u32)(argc < 0 ? 0 : argc));
    u32 str_ptr = base + 0x200u;
    int n = std::min(argc, 16);
    for (int i = 0; i < n; i++) {
        u32 p = argv_ptr ? bus.read32(argv_ptr + (u32)i * 4) : 0;
        u32 out = str_ptr;
        if (p) {
            for (int k = 0; k < 1024; k++) {
                u8 ch = bus.read8(p + (u32)k);
                bus.write8(str_ptr + (u32)k, ch);
                if (ch == 0) break;
                if (k == 1023) bus.write8(str_ptr + 1023, 0);
            }
            str_ptr = align_up(str_ptr + 1024, 4);
            if (str_ptr > base + 0x3000) { str_ptr = out; out = 0; }
        }
        bus.write32(base + 8 + (u32)i * 4, out);
    }
    for (int i = n; i < 16; i++) bus.write32(base + 8 + (u32)i * 4, 0);
    start_main(entry, gp, kRamEnd, args_addr);
}

void System::handle_stop() {
    if (!cpu.stop) return;
    EeCpu& c = cpu;
    u32 stop = c.stop;
    u32 stop_pc = c.stop_pc;
    c.stop = 0;
    if (stop & kStopSyscall) {
        syscall(c);
    }
    if (stop & kStopBreak) {
        logf("[ee] BREAK at %08x\n", stop_pc);
        // Treat BREAK as a debugger trap; continue after it.
    }
    if (stop & kStopTrap) {
        logf("[ee] TRAP at %08x\n", stop_pc);
        halt_cpu = true;
    }
    if (stop & kStopHalt) {
        logf("[ee] CPU halted at %08x\n", stop_pc);
        halt_cpu = true;
    }
    if (stop & kStopError) {
        logf("[ee] CPU error at %08x\n", stop_pc);
        halt_cpu = true;
        exit_requested = true;
    }
}

void System::idle_tick() {
    // No runnable thread: the EE kernel idle loop just waits for an interrupt. Jump the
    // time base to the next vblank, raise it, and let registered handlers wake a thread.
    if (next_vblank <= counter) next_vblank = counter + vblank_period;
    counter = next_vblank;
    for (int i = 0; i < 4; i++) timers_update(i, counter);
    vblank();
    next_vblank = counter + vblank_period;
    insns_run += 64;

    bool has_handler = false;
    for (auto& h : handlers) if (h.used && h.enabled) { has_handler = true; break; }
    if (!has_handler) {
        logf("[kernel] deadlock: no runnable thread and no interrupt handlers\n");
        dump_threads();
        exit_requested = true;
        halt_cpu = true;
        return;
    }
    // The idle context always has interrupts enabled; restore the stale thread's COP0
    // Status bits when the handler saves its context.
    u32 orig = cpu.cop0[12];
    cpu.cop0[12] = orig | 0x10001u;
    check_irq(cpu);
    if (in_irq && !irq_saved.empty()) irq_saved.back().cop0[12] = orig;
    else cpu.cop0[12] = orig;
}

void System::run_slice() {
    if (exit_requested || halt_cpu) return;
    pfs_process_pending();
    if (cpu.stop) {
        handle_stop();
        if (exit_requested || halt_cpu) return;
    }

    if (idle && !in_irq) {
        idle_tick();
        if (in_irq) {
            // A handler was entered: run it on the current slice.
        } else {
            return;
        }
    }

    EeCpu& c = cpu;
    u32 budget = slice_budget ? slice_budget : 0x4000;

#if defined(__aarch64__) || defined(_M_ARM64)
    if (ee_jit_ready() && !c.stop) {
        ee_jit_run(c, budget);
        // If the JIT could not translate the block (code buffer full, oversize block),
        // fall back to the interpreter for the remainder of this slice.
        if (!c.stop && c.slice_left > 0) {
            u32 left = c.slice_left;
            if (left > budget) left = budget;
            for (u32 i = 0; i < left && !c.stop; i++) ee_step(c);
        }
    } else
#endif
    {
        for (u32 i = 0; i < budget && !c.stop; i++) {
            ee_step(c);
        }
    }

    u32 executed = budget;
    insns_run += executed;

    if (c.stop) {
        handle_stop();
        if (exit_requested || halt_cpu) return;
    }

    // Time base: approximate bus cycles for timers and vblank generation.
    timers_tick(executed * 2);
    if (counter >= next_vblank) {
        vblank();
        next_vblank = counter + vblank_period;
    }

    // Preempt at timeslice end if another thread of equal or higher priority is ready.
    if (!in_irq) {
        int ci = find_thread(current_thread);
        if (ci >= 0 && threads[(size_t)ci].status == kThRun) {
            u32 prio = threads[(size_t)ci].priority;
            bool other = false;
            for (auto& t : threads) {
                if (t.used && t.id != current_thread && t.status == kThReady && t.priority <= prio) {
                    other = true;
                    break;
                }
            }
            if (other) schedule();
        }
    }
    if (!exit_requested && !halt_cpu) check_irq(cpu);
}

void System::run_forever(u32 max_frames) {
    u64 start_frames = gs.frame_count;
    u64 slices = 0;
    while (!exit_requested && !halt_cpu) {
        run_slice();
        if (max_frames && (gs.frame_count - start_frames) >= max_frames) break;
        if (++slices > 200000000ull) break;
        if (slice_budget == 0) break;
    }
}

// ---------------------------------------------------------------------------------------------
// Kernel threading and semaphores
// ---------------------------------------------------------------------------------------------

int System::find_thread(u32 id) {
    for (size_t i = 0; i < threads.size(); i++)
        if (threads[i].used && threads[i].id == id) return (int)i;
    return -1;
}

GuestThread* System::current() {
    int i = find_thread(current_thread);
    return i >= 0 ? &threads[(size_t)i] : nullptr;
}

void System::dump_threads() {
    logf("[kernel] threads (current=%u):\n", current_thread);
    for (auto& t : threads) {
        if (!t.used) continue;
        logf("  id=%u status=%x prio=%u pc=%08x ra=%08x sp=%08x wait=%u/%u arg=%u wake=%u\n", t.id, t.status,
             t.priority,
             t.id == current_thread ? cpu.pc : t.ctx.pc,
             t.id == current_thread ? gpr32(cpu, 31) : gpr32(t.ctx, 31),
             (u32)(t.id == current_thread ? cpu.gpr[29][0] : t.ctx.gpr[29][0]),
             t.wait_type, t.wait_id, t.wait_arg, t.wakeup_count);
    }
    for (auto& sm : semas) {
        if (!sm.used) continue;
        logf("  sema id=%u count=%u max=%u init=%u waiters=", sm.id, sm.count, sm.max_count,
             sm.init_count);
        for (u32 w : sm.waiters) logf("%u,", w);
        logf("\n");
    }
}

void System::schedule() {
    // Interrupt handlers run with interrupts disabled inside the interrupted context;
    // rescheduling syscalls called from a handler only mark threads ready.
    if (in_irq) {
        logf("[kernel] schedule deferred: in_irq (current_thread=%u)\n", current_thread);
        return;
    }

    GuestThread* cur = current();
    if (cur) {
        cur->ctx = cpu;
        cur->ctx.sys = this;
        if (cur->status == kThRun) cur->status = kThReady;
    }
    GuestThread* best = nullptr;
    for (auto& t : threads) {
        if (!t.used || t.status != kThReady) continue;
        if (!best || t.priority < best->priority ||
            (t.priority == best->priority && t.last_run < best->last_run)) {
            best = &t;
        }
    }
    if (!best) {
        logf("[kernel] schedule: no runnable thread (cur=%u status=%x), idle\n",
             cur ? cur->id : 0, cur ? cur->status : 0);
        idle = true;
        return;
    }
    idle = false;
    if (!cur || cur->id != best->id)
        logf("[sch] switch %u -> %u (prio %u) in_irq=%d target_pc=%08x\n",
             cur ? cur->id : 0, best->id, best->priority, in_irq ? 1 : 0, best->ctx.pc);
    best->status = kThRun;
    best->last_run = ++run_seq;
    current_thread = best->id;
    cpu = best->ctx;
    cpu.sys = this;
    cpu.thread_id = best->id;
    cpu.stop = 0;
    cpu.slice_left = 0;
}

void System::switch_to(u32 thread_id) {
    int i = find_thread(thread_id);
    if (i < 0) return;
    // Save current, make it ready, make target the only candidate.
    GuestThread* cur = current();
    if (cur) {
        cur->ctx = cpu; cur->ctx.sys = this;
        if (cur->status == kThRun) cur->status = kThReady;
    }
    GuestThread& t = threads[(size_t)i];
    t.status = kThRun;
    t.last_run = ++run_seq;
    current_thread = t.id;
    cpu = t.ctx;
    cpu.sys = this;
    cpu.thread_id = t.id;
    cpu.stop = 0;
    cpu.slice_left = 0;
}

u32 System::create_thread(u32 entry, u32 priority, u32 stack, u32 stack_size, u32 init_priority, u32 attr, u32 gp) {
    if (threads.size() >= 256) return 0xFFFFFFFFu;
    u32 id = next_thread_id;
    while (find_thread(id) >= 0 || id == 0 || id == 1) {
        id++;
        if (id > 255) id = 2;
        if (id == next_thread_id) return 0xFFFFFFFFu;
    }
    next_thread_id = id + 1;
    if (next_thread_id > 255) next_thread_id = 2;

    if (stack == 0xFFFFFFFFu || stack == 0) {
        if (stack_size == 0) stack_size = 0x40000;
        stack_size = align_up(stack_size, 16);
        if (stack_alloc < stack_size + 0x10000u) return 0xFFFFFFFFu;
        stack_alloc -= stack_size;
        stack = stack_alloc;
    }
    if (stack_size == 0) stack_size = 0x40000;

    GuestThread t;
    t.id = id;
    t.used = true;
    t.status = kThDormant;
    t.priority = priority;
    t.init_priority = init_priority ? init_priority : priority;
    t.entry = entry;
    t.stack = stack;
    t.stack_size = stack_size;
    t.gp = gp;
    t.attr = attr;
    u32 sp = align_up(stack + stack_size, 16) - 16;
    // On the EE the stack pointer is 16-byte aligned and points at the top of usable stack.
    sp = stack + stack_size;
    sp &= ~15u;
    init_ctx(t.ctx, this, id, entry, gp, sp, thread_exit_addr, 0);
    t.ctx.gpr[2][0] = 0;
    threads.push_back(t);
    return id;
}

void System::wake_thread(u32 id, u32 reason) {
    int i = find_thread(id);
    if (i < 0) return;
    GuestThread& t = threads[(size_t)i];
    if (t.status == kThWait && t.wait_type == 1) {
        t.status = kThReady;
        t.wait_type = 0;
        t.wakeup_reason = reason;
    } else if (t.status == kThWaitSuspend && t.wait_type == 1) {
        t.status = kThSuspend;
        t.wait_type = 0;
        t.wakeup_reason = reason;
    } else if (t.status == kThReady || t.status == kThSuspend || t.status == kThRun ||
               (t.status == kThWait && t.wait_type == 2) ||
               (t.status == kThWaitSuspend && t.wait_type == 2)) {
        t.wakeup_count++;
        t.wakeup_reason = reason;
    }
}

void System::syscall(EeCpu& c) {
    // Return from a guest syscall handler invoked through SetSyscall: the handler's
    // return value (v0) goes back to the interrupted program, all other registers
    // including its return address are restored from the saved user context.
    if (c.stop_pc == kSysRetTrampoline + 4) {
        if (!syscall_saved.empty()) {
            EeCpu saved = syscall_saved.back();
            syscall_saved.pop_back();
            saved.gpr[2][0] = c.gpr[2][0];
            saved.gpr[2][1] = c.gpr[2][1];
            saved.sys = this;
            saved.stop = 0;
            saved.stop_pc = 0;
            saved.slice_left = 0;
            c = saved;
        }
        return;
    }

    u32 v1 = gpr32(c, 3);
    s32 sv1 = (s32)v1;
    u32 call = (sv1 < 0 ? (u32)(-sv1) : v1) & 0xFFu;
    const u32 a0 = gpr32(c, 4), a1 = gpr32(c, 5), a2 = gpr32(c, 6), a3 = gpr32(c, 7);
    const u64 a0_64 = gpr64(c, 4);
    syscall_counts[call]++;
    if (in_irq && call != 0x05u)
        logf("[irq-sys] call=%02x thr=%u pc=%08x ra=%08x a0=%08x a1=%08x saved=%u\n",
             call, current_thread, c.stop_pc, gpr32(c, 31), a0, a1, (u32)irq_saved.size());
    if (trace_limit) {
        trace_limit--;
        logf("[sys] %02x a0=%08x a1=%08x a2=%08x a3=%08x pc=%08x ra=%08x v0=%08x\n",
             call, a0, a1, a2, a3, c.stop_pc, gpr32(c, 31), gpr32(c, 2));
    }

    // SetSyscall (0x74) installs guest handlers into the guest-visible syscall table
    // at KSEG0 0x80030000. Dispatch those to the guest function; zero entries use the
    // HLE services below. The call is turned into a normal guest call: the handler
    // returns to kSysRetTrampoline, whose internal syscall restores the saved context.
    u32 guest_handler = bus.read32(kSyscallTableAddr + call * 4u);
    if (guest_handler != 0) {
        EeCpu saved = c;
        saved.stop = 0;
        saved.stop_pc = 0;
        saved.branch_pending = 0;
        saved.branch_flag = 0;
        syscall_saved.push_back(saved);
        c.stop = 0;
        c.stop_pc = 0;
        c.branch_pending = 0;
        c.branch_flag = 0;
        set_gpr64(c, 31, kSysRetTrampoline);
        c.pc = guest_handler;
        return;
    }

    switch (call) {
        case 0x01: {  // ResetEE(flags)
            if (a0 & 0x01) { for (auto& ch : dmac) ch = DmacChannel{}; d_ctrl = d_stat = d_pcr = d_sqwc = d_rbsr = d_rbor = d_stadr = 0; }
            if (a0 & 0x02) { memset(vu1_code, 0, sizeof(vu1_code)); memset(vu1_data, 0, sizeof(vu1_data)); cpu.vu1 = Vu{}; }
            if (a0 & 0x04) vif_reset(1);
            if (a0 & 0x08) gif_reset();
            if (a0 & 0x10) { memset(vu0_code, 0, sizeof(vu0_code)); memset(vu0_data, 0, sizeof(vu0_data)); cpu.vu0 = Vu{}; }
            if (a0 & 0x20) vif_reset(0);
            i_stat = i_mask = 0;
            break;
        }
        case 0x02: {  // SetGsCrt(interlace, display_mode, ffmd)
            u32 interlace = a0 & 1, mode = a1 & 0xFFFF;
            kcfg.gs_h = 640;
            kcfg.gs_v = (mode == 1) ? 512 : (interlace ? 448 : 480);
            gs.smode2 = (gs.smode2 & ~0x3ull) | (interlace ? 1 : 0);
            break;
        }
        case 0x04:  // KExit(status)
            exit_code = (s32)a0;
            exit_requested = true;
            halt_cpu = true;
            break;
        case 0x05: {  // ExceptionEpilogue / RFU005: return from an HLE interrupt handler
            logf("[irq] syscall 05 from pc=%08x ra=%08x saved=%u in_irq=%d d_stat=%08x\n",
                 c.stop_pc, gpr32(c, 31), (u32)irq_saved.size(), in_irq ? 1 : 0, d_stat);
            if (!irq_saved.empty()) {
                EeCpu saved = irq_saved.back();
                irq_saved.pop_back();
                i_stat &= ~irq_ack_bit;
                if (irq_ack_dmac != 0xFFFFFFFFu) {
                    d_stat &= ~(1u << (irq_ack_dmac & 31));
                    irq_ack_dmac = 0xFFFFFFFFu;
                }
                cpu = saved;
                cpu.sys = this;
                cpu.stop = 0;
                cpu.slice_left = 0;
                in_irq = !irq_saved.empty();
                logf("[irq] return to pc=%08x ra=%08x in_irq=%d d_stat=%08x\n",
                     cpu.pc, gpr32(cpu, 31), in_irq ? 1 : 0, d_stat);
                // Returning from an interrupt makes woken threads runnable.
                schedule();
            }
            break;
        }
        case 0x06: {  // _LoadExecPS2(filename, argc, argv)
            std::string path;
            read_cstr(*this, a0, path);
            logf("[kernel] LoadExecPS2(\"%s\", argc=%d)\n", path.c_str(), (s32)a1);
            std::vector<u8> data;
            if (file_loader && file_loader(path, data)) {
                u32 entry = 0, gp = 0;
                if (elf_load_image(*this, data.data(), data.size(), entry, gp)) {
                    int argc = (int)a1;
                    u32 argv_copy = 0;
                    if (a2) {
                        argv_copy = 0x00018000u;
                        for (int i = 0; i < 16; i++) {
                            u32 p = bus.read32(a2 + (u32)i * 4);
                            bus.write32(argv_copy + (u32)i * 4, p);
                            if (!p) { if (i >= argc) break; }
                        }
                    }
                    exec_ps2(entry, gp, argc, argv_copy);
                    break;
                }
            }
            logf("[kernel] LoadExecPS2 failed for \"%s\"\n", path.c_str());
            exit_requested = true;
            halt_cpu = true;
            exit_code = -1;
            break;
        }
        case 0x07: {  // _ExecPS2(entry, gp, argc, argv)
            u32 entry = a0, gp = a1;
            int argc = (int)a2;
            u32 argv_copy = 0;
            logf("[kernel] ExecPS2(entry=%08x, gp=%08x, argc=%d)\n", entry, gp, argc);
            if (entry == 0) {
                // The kernel treats a null entry point as the default ELF entry.
                logf("[kernel] ExecPS2: null entry\n");
                exit_requested = true; halt_cpu = true; exit_code = -1;
                break;
            }
            if (a3) {
                argv_copy = 0x00018000u;
                for (int i = 0; i < 16; i++) {
                    u32 p = bus.read32(a3 + (u32)i * 4);
                    bus.write32(argv_copy + (u32)i * 4, p);
                }
            }
            exec_ps2(entry, gp, argc, argv_copy);
            break;
        }
        case 0x0A:  // AddSbusIntcHandler (not emulated beyond returning a handle)
            set_gpr32(c, 2, 1);
            break;
        case 0x0B: case 0x0C: break;
        case 0x0D: case 0x0E: case 0x0F: break;
        case 0x10: {  // AddIntcHandler(cause, handler, next[, arg, flag])
            IntcHandler h;
            h.fn = a1;
            h.cause = a0 & 31;
            h.arg = gpr32(c, 8);
            h.flag = gpr32(c, 9);
            h.used = true;
            h.dmac = false;
            h.enabled = true;
            h.id = 1;
            for (auto& e : handlers) if (e.id >= h.id) h.id = e.id + 1;
            handlers.push_back(h);
            set_gpr32(c, 2, h.id);
            break;
        }
        case 0x11: {  // RemoveIntcHandler(cause, id)
            s32 res = -1;
            for (size_t i = 0; i < handlers.size(); i++) {
                if (handlers[i].used && !handlers[i].dmac && handlers[i].cause == (a0 & 31) && handlers[i].id == a1) {
                    handlers[i].used = false;
                    res = 0;
                    break;
                }
            }
            set_gpr32(c, 2, (u32)res);
            break;
        }
        case 0x12: {  // AddDmacHandler(channel, handler, next[, arg, flag])
            IntcHandler h;
            h.fn = a1;
            h.cause = a0 & 31;
            h.arg = gpr32(c, 8);
            h.flag = gpr32(c, 9);
            h.used = true;
            h.dmac = true;
            h.enabled = true;
            h.id = 1;
            for (auto& e : handlers) if (e.id >= h.id) h.id = e.id + 1;
            handlers.push_back(h);
            set_gpr32(c, 2, h.id);
            break;
        }
        case 0x13: {  // RemoveDmacHandler(channel, id)
            s32 res = -1;
            for (size_t i = 0; i < handlers.size(); i++) {
                if (handlers[i].used && handlers[i].dmac && handlers[i].cause == (a0 & 31) && handlers[i].id == a1) {
                    handlers[i].used = false;
                    res = 0;
                    break;
                }
            }
            set_gpr32(c, 2, (u32)res);
            break;
        }
        case 0x14: case 0x1A: {  // _EnableIntc / _iEnableIntc
            u32 bit = 1u << (a0 & 31);
            bool was = (i_mask & bit) != 0;
            i_mask |= bit;
            set_gpr32(c, 2, was ? 0 : 1);
            break;
        }
        case 0x15: case 0x1B: {  // _DisableIntc / _iDisableIntc
            u32 bit = 1u << (a0 & 31);
            bool was = (i_mask & bit) != 0;
            i_mask &= ~bit;
            set_gpr32(c, 2, was ? 1 : 0);
            break;
        }
        case 0x16: case 0x1C: {  // _EnableDmac / _iEnableDmac (bit 16+channel)
            u32 bit = 1u << (16 + (a0 & 31));
            bool was = (d_stat & bit) != 0;
            d_stat |= bit;
            set_gpr32(c, 2, was ? 0 : 1);
            break;
        }
        case 0x17: case 0x1D: {  // _DisableDmac / _iDisableDmac
            u32 bit = 1u << (16 + (a0 & 31));
            bool was = (d_stat & bit) != 0;
            d_stat &= ~bit;
            set_gpr32(c, 2, was ? 1 : 0);
            break;
        }
        case 0x5C: case 0x5D: case 0x5E: case 0x5F: {  // Enable/DisableIntcHandler / DmacHandler(id)
            bool enable = (call == 0x5C || call == 0x5E);
            s32 res = -1;
            for (auto& h : handlers) {
                if (h.used && h.id == a0) {
                    res = h.enabled ? 1 : 0;
                    h.enabled = enable;
                    break;
                }
            }
            // Some callers pass cause instead of id for these; ignore cleanly.
            set_gpr32(c, 2, (u32)res);
            break;
        }
        case 0x18: case 0xFC: case 0x1E: case 0xFD:  // alarm set (not implemented: no alarm callback)
            set_gpr32(c, 2, (u32)-1);
            break;
        case 0x19: case 0xFE: case 0x1F: case 0xFF:  // alarm release
            set_gpr32(c, 2, (u32)-1);
            break;

        // ---- threads ----
        case 0x20: {  // CreateGuestThread(ee_thread_t*)
            u32 tptr = a0;
            u32 func = bus.read32(tptr + 0x04);
            u32 stack = bus.read32(tptr + 0x08);
            u32 stack_size = bus.read32(tptr + 0x0C);
            u32 gp = bus.read32(tptr + 0x10);
            u32 init_prio = bus.read32(tptr + 0x14);
            u32 attr = bus.read32(tptr + 0x1C);
            u32 id = create_thread(func, init_prio, stack, stack_size, init_prio, attr, gp);
            logf("[kernel] CreateGuestThread id=%u func=%08x prio=%u stack=%08x size=%x gp=%08x attr=%x cur=%u pc=%08x\n",
                 id, func, init_prio, stack, stack_size, gp, attr, current_thread, c.pc);
            set_gpr32(c, 2, id);
            break;
        }
        case 0x21: {  // DeleteGuestThread(id)
            s32 res = -1;
            int i = find_thread(a0);
            if (i >= 0 && a0 != current_thread && threads[(size_t)i].status == kThDormant) {
                threads[(size_t)i].used = false;
                res = 0;
            }
            set_gpr32(c, 2, (u32)res);
            break;
        }
        case 0x22: {  // StartGuestThread(id, arg)
            int i = find_thread(a0);
            if (i < 0 || a0 == current_thread) { set_gpr32(c, 2, (u32)-1); break; }
            GuestThread& t = threads[(size_t)i];
            if (t.status != kThDormant) { set_gpr32(c, 2, (u32)-1); break; }
            t.ctx.gpr[4][0] = sext32to64(a1);
            t.ctx.gpr[2][0] = 0;
            t.ctx.pc = t.entry;
            t.ctx.gpr[30][0] = sext32to64(thread_exit_addr);
            t.status = kThReady;
            logf("[kernel] StartGuestThread id=%u arg=%08x entry=%08x prio=%u cur=%u pc=%08x\n",
                 a0, a1, t.entry, t.priority, current_thread, c.pc);
            set_gpr32(c, 2, 0);
            schedule();
            break;
        }
        case 0x23:  // ExitGuestThread()
        case 0x24: {  // ExitDeleteGuestThread()
            GuestThread* t = current();
            if (t) {
                t->status = kThDormant;
                t->wait_type = 0;
                // Wake/cleanup semaphore waiters if any (shouldn't be waiting while running).
            }
            schedule();
            break;
        }
        case 0x25:  // TerminateGuestThread(id)
        case 0x26: {  // iTerminateGuestThread(id)
            bool resched = (call == 0x25);
            int i = find_thread(a0);
            if (i < 0) { set_gpr32(c, 2, (u32)-1); break; }
            GuestThread& t = threads[(size_t)i];
            if (t.id == current_thread) {
                t.status = kThDormant;
                t.wait_type = 0;
                schedule();
                break;
            }
            if (t.status != kThDormant) {
                if (t.wait_type == 2) {
                    for (auto& sm : semas)
                        if (sm.used && sm.id == t.wait_id)
                            sm.waiters.erase(std::remove(sm.waiters.begin(), sm.waiters.end(), t.id), sm.waiters.end());
                }
                t.status = kThDormant;
                t.wait_type = 0;
            }
            set_gpr32(c, 2, 0);
            if (resched) schedule();
            break;
        }
        case 0x27: case 0x28:  // Disable/EnableDispatchGuestThread (RFU)
            break;
        case 0x29: case 0x2A: {  // ChangeGuestThreadPriority / iChangeGuestThreadPriority(id, prio)
            bool resched = (call == 0x29);
            u32 id = a0 ? a0 : current_thread;
            int i = find_thread(id);
            if (i < 0 || a1 > 127 || threads[(size_t)i].status == kThDormant) {
                set_gpr32(c, 2, (u32)-1);
                break;
            }
            GuestThread& t = threads[(size_t)i];
            u32 old = t.priority;
            t.priority = a1;
            set_gpr32(c, 2, old);
            if (resched) schedule();
            break;
        }
        case 0x2B: case 0x2C: {  // RotateGuestThreadReadyQueue / _iRotateGuestThreadReadyQueue(prio)
            bool resched = (call == 0x2B);
            if (a0 > 127) { set_gpr32(c, 2, (u32)-1); break; }
            GuestThread* t = current();
            if (t && (a0 == 0 || t->priority == a0)) t->last_run = ++run_seq;
            set_gpr32(c, 2, 0);
            if (resched) schedule();
            break;
        }
        case 0x2D: case 0x2E: {  // ReleaseWaitGuestThread / iReleaseWaitGuestThread(id)
            bool resched = (call == 0x2D);
            int i = find_thread(a0);
            if (i < 0) { set_gpr32(c, 2, (u32)-1); break; }
            GuestThread& t = threads[(size_t)i];
            s32 res = -1;
            if (t.status == kThWait) {
                if (t.wait_type == 2) {
                    for (auto& sm : semas)
                        if (sm.used && sm.id == t.wait_id)
                            sm.waiters.erase(std::remove(sm.waiters.begin(), sm.waiters.end(), t.id), sm.waiters.end());
                }
                t.status = kThReady;
                t.wait_type = 0;
                t.wait_id = 0;
                res = 0;
            } else if (t.status == kThWaitSuspend) {
                t.status = kThSuspend;
                t.wait_type = 0;
                res = 0;
            }
            set_gpr32(c, 2, (u32)res);
            if (resched && res >= 0) schedule();
            break;
        }
        case 0x2F:  // GetGuestThreadId / _iGetGuestThreadId
            set_gpr32(c, 2, current_thread);
            break;
        case 0x30: case 0x31: {  // ReferGuestThreadStatus / iReferGuestThreadStatus(id, status)
            u32 id = a0 ? a0 : current_thread;
            int i = find_thread(id);
            if (i < 0 || a1 == 0) { set_gpr32(c, 2, (u32)-1); break; }
            GuestThread& t = threads[(size_t)i];
            EeCpu& tc = (t.id == current_thread) ? cpu : t.ctx;
            bus.write32(a1 + 0x00, t.status);
            bus.write32(a1 + 0x04, t.entry);
            bus.write32(a1 + 0x08, t.stack);
            bus.write32(a1 + 0x0C, t.stack_size);
            bus.write32(a1 + 0x10, t.gp);
            bus.write32(a1 + 0x14, t.init_priority);
            bus.write32(a1 + 0x18, t.priority);
            bus.write32(a1 + 0x1C, t.attr);
            bus.write32(a1 + 0x20, 0);
            bus.write32(a1 + 0x24, t.wait_type);
            bus.write32(a1 + 0x28, t.wait_id);
            bus.write32(a1 + 0x2C, t.wakeup_count);
            (void)tc;
            set_gpr32(c, 2, id);
            break;
        }
        case 0x32: {  // SleepGuestThread()
            GuestThread* t = current();
            set_gpr32(c, 2, 0);
            if (!t) break;
            if (t->wakeup_count > 0) {
                t->wakeup_count--;
                break;
            }
            t->status = kThWait;
            t->wait_type = 1;
            t->wait_id = 0;
            schedule();
            break;
        }
        case 0x33:  // WakeupGuestThread(id)
        case 0x34: {  // iWakeupGuestThread(id)
            bool resched = (call == 0x33);
            int i = find_thread(a0 == 0 ? current_thread : a0);
            if (i < 0) { set_gpr32(c, 2, (u32)-1); break; }
            set_gpr32(c, 2, 0);
            wake_thread(threads[(size_t)i].id, 0);
            if (resched) schedule();
            break;
        }
        case 0x35: case 0x36: {  // CancelWakeupGuestThread(id)
            int i = find_thread(a0 == 0 ? current_thread : a0);
            if (i < 0) { set_gpr32(c, 2, (u32)-1); break; }
            u32 old = threads[(size_t)i].wakeup_count;
            threads[(size_t)i].wakeup_count = 0;
            set_gpr32(c, 2, old);
            break;
        }
        case 0x37: case 0x38: {  // SuspendGuestThread / iSuspendGuestThread(id) (no reschedule, per BIOS bug)
            int i = find_thread(a0 == 0 ? current_thread : a0);
            if (i < 0) { set_gpr32(c, 2, (u32)-1); break; }
            GuestThread& t = threads[(size_t)i];
            if (t.status == kThRun || t.status == kThReady) t.status = kThSuspend;
            else if (t.status == kThWait) t.status = kThWaitSuspend;
            set_gpr32(c, 2, t.id);
            break;
        }
        case 0x39: case 0x3A: {  // ResumeGuestThread / iResumeGuestThread(id)
            bool resched = (call == 0x39);
            int i = find_thread(a0 == 0 ? current_thread : a0);
            if (i < 0) { set_gpr32(c, 2, (u32)-1); break; }
            GuestThread& t = threads[(size_t)i];
            set_gpr32(c, 2, (u32)-1);
            if (t.status == kThSuspend) {
                t.status = kThReady;
                set_gpr32(c, 2, t.id);
                if (resched) { schedule(); break; }
            } else if (t.status == kThWaitSuspend) {
                t.status = kThWait;
                set_gpr32(c, 2, t.id);
            }
            break;
        }
        case 0x3B:  // RFU059
            break;
        case 0x3C: {  // SetupGuestThread(gp, stack, stack_size, args, root)
            GuestThread* t = current();
            if (!t) { set_gpr32(c, 2, 0); break; }
            u32 gp = a0;
            u32 stack = a1;
            u32 stack_size = a2;
            u32 root = gpr32(c, 8);
            u32 sp;
            if (stack == 0xFFFFFFFFu || stack == 0) {
                sp = (kRamEnd - stack_size) & ~15u;
                t->stack = sp;
            } else {
                sp = stack + stack_size;
                t->stack = stack;
            }
            sp &= ~15u;
            t->stack_size = stack_size;
            t->gp = gp;
            c.gpr[28][0] = sext32to64(gp);
            c.gpr[29][0] = sext32to64(sp);
            c.gpr[30][0] = sext32to64(root ? root : thread_exit_addr);
            set_gpr32(c, 2, sp);
            break;
        }
        case 0x3D: {  // SetupHeap(heap, heap_size)
            u32 heap = a0;
            s32 heap_size = (s32)a1;
            GuestThread* t = current();
            u32 limit = 0;
            if (t && t->stack && t->stack_size) limit = t->stack;
            else limit = kRamEnd - 0x40000u;
            if (heap == 0xFFFFFFFFu) {
                heap_end = limit;
            } else if (heap_size < 0) {
                heap_end = limit;
            } else {
                heap_end = heap + (u32)heap_size;
            }
            set_gpr32(c, 2, heap_end);
            break;
        }
        case 0x3E:  // EndOfHeap()
            set_gpr32(c, 2, heap_end);
            break;
        case 0x3F:
            set_gpr32(c, 2, 0);
            break;

        // ---- semaphores ----
        case 0x40: {  // CreateSema(ee_sema_t*)
            u32 sptr = a0;
            u32 init_count = bus.read32(sptr + 0x08);
            u32 max_count = bus.read32(sptr + 0x04);
            u32 attr = bus.read32(sptr + 0x0C);
            if (max_count == 0) max_count = 0x7FFFFFFF;
            if (init_count > max_count) init_count = max_count;
            Sema* free_slot = nullptr;
            for (auto& sm : semas) if (!sm.used) { free_slot = &sm; break; }
            if (!free_slot) {
                semas.emplace_back();
                free_slot = &semas.back();
            }
            Sema& sm = *free_slot;
            sm = Sema{};
            sm.used = true;
            sm.id = next_sema_id++;
            sm.count = init_count;
            sm.max_count = max_count;
            sm.init_count = init_count;
            sm.attr = attr;
            set_gpr32(c, 2, sm.id);
            break;
        }
        case 0x41: case 0x49: {  // DeleteSema / iDeleteSema(id)
            bool resched = (call == 0x41);
            s32 res = -1;
            for (size_t si = 0; si < semas.size(); si++) {
                Sema& sm = semas[si];
                if (!sm.used || sm.id != a0) continue;
                auto waiters = sm.waiters;
                sm.used = false;
                sm.waiters.clear();
                sm.count = 0;
                for (u32 wid : waiters) {
                    int wi = find_thread(wid);
                    if (wi < 0) continue;
                    GuestThread& wt = threads[(size_t)wi];
                    if (wt.id == current_thread) set_gpr32(c, 2, (u32)-1);
                    else set_gpr32(wt.ctx, 2, (u32)-1);
                    if (wt.status == kThWait) { wt.status = kThReady; wt.wait_type = 0; }
                    else if (wt.status == kThWaitSuspend) { wt.status = kThSuspend; wt.wait_type = 0; }
                }
                res = 0;
                break;
            }
            if (res < 0) { set_gpr32(c, 2, (u32)-1); break; }
            set_gpr32(c, 2, 0);
            if (resched) schedule();
            break;
        }
        case 0x42: case 0x43: {  // SignalSema / iSignalSema(id)
            bool resched = (call == 0x42);
            Sema* sm = nullptr;
            for (auto& e : semas) if (e.used && e.id == a0) { sm = &e; break; }
            if (!sm) { set_gpr32(c, 2, (u32)-1); break; }
            // Wake the first waiter (if it is still waiting for this sema).
            bool released = false;
            while (!sm->waiters.empty() && !released) {
                u32 wid = sm->waiters.front();
                sm->waiters.erase(sm->waiters.begin());
                int wi = find_thread(wid);
                if (wi < 0) continue;
                GuestThread& wt = threads[(size_t)wi];
                if (wt.status == kThWait && wt.wait_type == 2) {
                    wt.wait_type = 0;
                    wt.wait_id = 0;
                    wt.status = kThReady;
                    wt.ctx.gpr[2][0] = 0;  // the woken WaitSema returns 0
                    released = true;
                } else if (wt.status == kThWaitSuspend && wt.wait_type == 2) {
                    wt.wait_type = 0;
                    wt.wait_id = 0;
                    wt.status = kThSuspend;
                    wt.ctx.gpr[2][0] = 0;
                    released = true;
                }
            }
            if (released) {
                if (sm->id == 42 || sm->id == 43 || sm->id == 41)
                    logf("[sema] signal %u (call=%x) woke waiter, count=%u\n", sm->id, call, sm->count);
                set_gpr32(c, 2, 0);
                if (resched) schedule();
                break;
            }
            if (sm->count >= sm->max_count) {
                if (sm->id == 42 || sm->id == 43)
                    logf("[sema] signal %u (call=%x) FAILED full count=%u\n", sm->id, call, sm->count);
                set_gpr32(c, 2, (u32)-1);
                break;
            }
            sm->count++;
            if (sm->id == 42 || sm->id == 43)
                logf("[sema] signal %u (call=%x) count->%u\n", sm->id, call, sm->count);
            set_gpr32(c, 2, 0);
            break;
        }
        case 0x44: {  // WaitSema(id)
            Sema* sm = nullptr;
            for (auto& e : semas) if (e.used && e.id == a0) { sm = &e; break; }
            if (!sm) { set_gpr32(c, 2, (u32)-1); break; }
            if (sm->count > 0) {
                sm->count--;
                set_gpr32(c, 2, 0);
                break;
            }
            GuestThread* t = current();
            if (!t) { set_gpr32(c, 2, (u32)-1); break; }
            logf("[kernel] WaitSema(%u): thread %u blocks (in_irq=%d saved=%u idle=%d)\n",
                 a0, t->id, in_irq ? 1 : 0, (u32)irq_saved.size(), idle ? 1 : 0);
            t->status = kThWait;
            t->wait_type = 2;
            t->wait_id = sm->id;
            t->wait_arg = 1;
            set_gpr32(c, 2, 0);  // saved into t->ctx by schedule(); overwritten on wake
            sm->waiters.push_back(t->id);
            schedule();
            break;
        }
        case 0x45: case 0x46: {  // PollSema / iPollSema(id)
            Sema* sm = nullptr;
            for (auto& e : semas) if (e.used && e.id == a0) { sm = &e; break; }
            if (!sm || sm->count == 0) { set_gpr32(c, 2, (u32)-1); break; }
            sm->count--;
            set_gpr32(c, 2, sm->id);
            break;
        }
        case 0x47: case 0x48: {  // ReferSemaStatus / iReferSemaStatus(id, ptr)
            Sema* sm = nullptr;
            for (auto& e : semas) if (e.used && e.id == a0) { sm = &e; break; }
            if (!sm || a1 == 0) { set_gpr32(c, 2, (u32)-1); break; }
            bus.write32(a1 + 0x00, sm->count);
            bus.write32(a1 + 0x04, sm->max_count);
            bus.write32(a1 + 0x08, sm->init_count);
            bus.write32(a1 + 0x0C, (u32)sm->waiters.size());
            bus.write32(a1 + 0x10, sm->attr);
            bus.write32(a1 + 0x14, 0);
            set_gpr32(c, 2, sm->id);
            break;
        }
        case 0x4A:  // SetOsdConfigParam(ptr)
            if (a0) kcfg.osd_config[0] = bus.read32(a0);
            break;
        case 0x4B:  // GetOsdConfigParam(ptr)
            if (a0) bus.write32(a0, kcfg.osd_config[0]);
            break;
        case 0x4C: set_gpr32(c, 2, kcfg.gs_h); break;   // GetGsHParam
        case 0x4D: set_gpr32(c, 2, kcfg.gs_v); break;   // GetGsVParam
        case 0x4E: kcfg.gs_h = a0; break;               // SetGsHParam
        case 0x4F: kcfg.gs_v = a0; break;               // SetGsVParam
        case 0x50: case 0x51: case 0x52: case 0x53:     // event flags (not implemented)
            set_gpr32(c, 2, (u32)-1);
            break;
        case 0x55: case 0x56: case 0x57: case 0x58: {  // TLB entry manipulation: ignore
            // PutTLBEntry / _SetTLBEntry / GetTLBEntry / ProbeTLBEntry
            if (call == 0x57 && a1) bus.write32(a1, 0);
            set_gpr32(c, 2, 0);
            break;
        }
        case 0x59:  // ExpandScratchPad
            set_gpr32(c, 2, 0);
            break;
        case 0x5A: {  // Copy(dest, src, size)
            u32 dst = a0, src = a1, len = a2;
            for (u32 i = 0; i < len; i++) bus.write8(dst + i, bus.read8(src + i));
            set_gpr32(c, 2, dst);
            break;
        }
        case 0x5B:  // GetEntryAddress
            set_gpr32(c, 2, main_pc);
            break;
        case 0x60:  // KSeg0 etc.
            break;
        case 0x61: case 0x62:  // EnableCache/DisableCache
            break;
        case 0x63: case 0x67: {  // GetCop0(i)
            u32 idx = a0 & 31;
            u32 v = idx < 32 ? c.cop0[idx] : 0;
            if (idx == 12) v = c.cop0[12];
            set_gpr32(c, 2, v);
            break;
        }
        case 0x64: case 0x68:  // FlushCache / iFlushCache
            ee_jit_flush();
            break;
        case 0x66:  // CpuConfig
            set_gpr32(c, 2, 0);
            break;
        case 0x6B:  // SifStopDma
            set_gpr32(c, 2, 0);
            break;
        case 0x6C:  // SetCPUTimerHandler(handler)
            cpu_timer_handler = a0;
            break;
        case 0x6D:  // SetCPUTimer(compare)
            cpu_timer = a0;
            break;
        case 0x6E: {  // SetOsdConfigParam2(ptr, size, offset)
            u32 size = a1 & 0xFF;
            u32 off = a2 & 0xFF;
            u8 bytes[4] = {(u8)(kcfg.osd_config2[0]), (u8)(kcfg.osd_config2[0] >> 8),
                           (u8)(kcfg.osd_config2[0] >> 16), (u8)(kcfg.osd_config2[0] >> 24)};
            for (u32 i = 0; i < size && off + i < 4; i++) bus.write8(a0 + i, bytes[off + i]);
            break;
        }
        case 0x6F: {  // GetOsdConfigParam2(ptr, size, offset)
            u32 size = a1 & 0xFF;
            u32 off = a2 & 0xFF;
            u8 bytes[4] = {(u8)(kcfg.osd_config2[0]), (u8)(kcfg.osd_config2[0] >> 8),
                           (u8)(kcfg.osd_config2[0] >> 16), (u8)(kcfg.osd_config2[0] >> 24)};
            for (u32 i = 0; i < size; i++) {
                u8 b = (off + i < 4) ? bytes[off + i] : 0;
                bus.write8(a0 + i, b);
            }
            break;
        }
        case 0x70:  // GsGetIMR()
            set_ret64(c, gs.imr);
            break;
        case 0x71:  // GsPutIMR(u64 imr)
            gs.imr = (a0_64 & 0x1F00ull) | 0x6000ull;
            break;
        case 0x72:  // SetPgifHandler
            break;
        case 0x73:  // SetVSyncFlag(vsync_ptr, csr_ptr)
            vsync_flag_ptr = a0;
            vsync_csr_ptr = a1;
            break;
        case 0x74:  // SetSyscall(index, address)
            // Patch the guest-visible syscall table. libkernel-style startup code installs
            // handlers here (e.g. FindAddress/Copy replacements) and then locates the table
            // base by scanning kernel memory for the addresses it just wrote.
            if (a0 < kSyscallTableSlots)
                bus.write32(kSyscallTableAddr + a0 * 4u, a1);
            break;
        case 0x75: {  // _print(fmt, ...)
            std::string s;
            if (read_cstr(*this, a0, s, 1024)) {
                // The BIOS _print is a raw string output (printf formatting happens in libc).
                if (!s.empty()) {
                    log.append(s);
                    if (recent_prints.size() >= 64) recent_prints.erase(recent_prints.begin());
                    recent_prints.push_back(s);
                    if (log_cb) log_cb(s.c_str());
                    if (log.size() > (1u << 20)) log.erase(0, log.size() - (1u << 19));
                }
            }
            break;
        }
        case 0x76:  // sceSifDmaStat(id): negative = completed
            set_gpr32(c, 2, (u32)-1);
            break;
        case 0x77: {  // sceSifSetDma(trans, len)
            // Walk the SifDmaTransfer_t array {src, dest, size, attr} and feed command
            // packets to the synthetic IOP endpoint. Transfers complete immediately.
            u32 trans = a0, count = a1;
            for (u32 i = 0; i < count && i < 64; i++) {
                u32 base = trans + i * 16u;
                u32 src = bus.read32(base + 0);
                u32 dst = bus.read32(base + 4);
                u32 size = bus.read32(base + 8);
                u32 attr = bus.read32(base + 12);
                sif_iop_receive(src, dst, size, attr);
            }
            set_gpr32(c, 2, sif_dma_id++);
            break;
        }
        case 0x78:  // sceSifSetDChain
            break;
        case 0x79: {  // sceSifSetReg(reg, val)
            if (a0 & 0x80000000u) {
                u32 idx = a0 & 0x7FFFFFFFu;
                if (idx < 32) sif.sysreg[idx] = a1;
            } else {
                switch (a0) {
                    case 1: sif.mscom = a1; break;
                    case 2: sif.smcom = a1; break;
                    case 3: sif.msflag = a1; break;
                    case 4: sif.smflag = a1; break;
                    case 5: sif.ctrl = a1; break;
                    default: break;
                }
            }
            set_gpr32(c, 2, 0);
            break;
        }
        case 0x7A: {  // sceSifGetReg(reg)
            if (a0 == 4u && sif.iop_reset_pending) {
                // The synthetic IOP finishes rebooting as soon as the EE polls SMFLAG.
                sif.smflag = 0x70000u;
                sif.iop_reset_pending = false;
                logf("[sif] IOP boot complete -> SMFLAG=%08x\n", sif.smflag);
            }
            u32 val = 0;
            if (a0 & 0x80000000u) {
                u32 idx = a0 & 0x7FFFFFFFu;
                if (idx < 32) val = sif.sysreg[idx];
            } else {
                switch (a0) {
                    case 1: val = sif.mscom; break;
                    case 2: val = sif.smcom; break;
                    case 3: val = sif.msflag; break;
                    case 4: val = sif.smflag; break;
                    case 5: val = sif.ctrl; break;
                    default: break;
                }
            }
            set_gpr32(c, 2, val);
            break;
        }
        case 0x7B:  // _ExecOSD
            logf("[kernel] _ExecOSD is not supported\n");
            exit_requested = true; halt_cpu = true; exit_code = 0;
            break;
        case 0x7C:  // Deci2Call
            set_gpr32(c, 2, (u32)-1);
            break;
        case 0x7D:  // PSMode
            break;
        case 0x7E:  // MachineType
            set_gpr32(c, 2, 0);
            break;
        case 0x7F:  // GetMemorySize
            set_gpr32(c, 2, kRamSize);
            break;
        case 0x80:  // _GetGsDxDyOffset
            set_gpr32(c, 2, 0);
            break;
        case 0x82:  // _InitTLB
            break;
        case 0x83: {  // FindAddress(start, end, target): first word in [start, end) equal to target
            u32 start = (a0 + 3u) & ~3u;
            u32 end = a1 & ~3u;
            u32 found = 0;
            if (start < end) {
                u32 count = (end - start) >> 2;
                for (u32 i = 0; i < count; i++) {
                    u32 addr = start + (i << 2);
                    if (bus.read32(addr) == a2) { found = addr; break; }
                }
            }
            set_gpr32(c, 2, found);
            break;
        }
        case 0x85:  // SetMemoryMode(mode)
            kcfg.mem_mode = a0;
            break;
        case 0x86:  // GetMemoryMode()
            set_gpr32(c, 2, kcfg.mem_mode);
            break;
        default:
            logf("[kernel] unimplemented syscall %02x at %08x (v1=%08x)\n", call, c.stop_pc, v1);
            set_gpr32(c, 2, (u32)-1);
            break;
    }
}
