// Manta machine core: reset, memory-mapped I/O, interrupts/timers, and the
// EE kernel HLE (cooperative threads, semaphores, syscalls).
#include "system.h"
#include "audio.h"
#include "loader/elf.h"
#include "pfs_pack.h"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace {

// Optional built-in profiler (`MANTA_PROF=1`): accumulates nanoseconds spent in the
// major parts of System::run_slice and prints cumulative shares every 1000 frames.
bool manta_prof_on() {
    static const bool on = [] {
        const char* e = std::getenv("MANTA_PROF");
        return e && e[0] && e[0] != '0';
    }();
    return on;
}
inline u64 prof_ns() {
    return (u64)std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}
u64 g_prof_pend = 0, g_prof_stop = 0, g_prof_ee = 0, g_prof_vblank = 0, g_prof_sched = 0, g_prof_irq = 0;
u64 g_prof_idle = 0, g_prof_total = 0, g_prof_audio = 0, g_prof_pad = 0, g_prof_snd = 0;
u64 g_prof_slices = 0, g_prof_last_frame = ~0ULL, g_prof_steps = 0;
u64 g_prof_checkirq = 0, g_prof_checkirq_cnt = 0, g_prof_sl_full = 0, g_prof_sl_stop = 0, g_prof_sl_irq = 0;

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
    ctx.gpr[31][0] = sext32to64(ra);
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
    slice_cur_budget = 0;
    cop0_count_bias = 0;
    for (auto& ch : dmac) ch = DmacChannel{};
    d_ctrl = d_stat = d_pcr = d_sqwc = d_rbsr = d_rbor = d_stadr = 0;
    d_enable_w = 0;
    for (int i = 0; i < 2; i++) vif_reset(i);
    gif_reset();
    ipu = Ipu{};
    gs_reset();
    audio::reset();
    audio_cycle_acc = 0;
    sif = Sif{};
    sif.iop_ram.assign(Sif::kIopRamSize, 0);
    audio::set_irq_callback([this](int core) { dare_mov_on_spu_irq(core); });
    pad = GuestPadState{};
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
    memset(vcommon_handlers, 0, sizeof(vcommon_handlers));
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
    irq_frames.clear();
    syscall_saved.clear();
    intc_delay = 0;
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
    if (bit >= 32) return;
    const u32 mask = 1u << bit;
    if (!(i_stat & mask)) {
        i_stat |= mask;
        // Hardware interrupt lines are not taken by the CPU instantly. Keep a short
        // delivery window (in instructions) so guest polling loops can observe
        // INTC_STAT before the kernel dispatcher acknowledges (clears) the cause,
        // while still interrupting before a poll helper can execute `di` and
        // suppress the handler entirely.
        constexpr u32 kIntcDelay = 12;
        if (intc_delay < kIntcDelay) intc_delay = kIntcDelay;
    }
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
            // CMPF/OVFF are write-1-to-clear: writing 1 clears, 0 preserves.
            u32 keep = (t.mode & 0xC00u) & ~v;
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
    if (p >= 0x10002000u && p < 0x10002040u) return ipu_read(p - 0x10002000u);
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
    if (p >= 0x10002000u && p < 0x10002040u) { ipu_write(p - 0x10002000u, v); return; }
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
    if (p == 0x1000F000u) { i_stat &= ~v; return; }   // W1C acknowledge
    if (p == 0x1000F010u) { i_mask ^= v; return; }    // write 1 toggles the mask bit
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
    if (p == 0x1000F590u) {
        d_enable_w = v;
        if (!(v & 0x10000u)) ipu_pump();  // IPU DMA resumes when CPND clears
        return;
    }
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
    if (p >= 0x10007010u && p < 0x10007020u) {  // IPU input FIFO
        ipu_in_append(lo, hi);
        ipu_pump();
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
    const bool prof = manta_prof_on();
    u64 t0 = prof ? prof_ns() : 0;
    pad_update_all();
    u64 t1 = prof ? prof_ns() : 0;
    soundsys_vblank();
    u64 t2 = prof ? prof_ns() : 0;
    audio_cycle_acc += vblank_period * 48000ull;
    const int audio_frames = (int)(audio_cycle_acc / 147456000ull);
    audio_cycle_acc %= 147456000ull;
    if (audio_frames > 0) audio::render(audio_frames);
    if (prof) {
        u64 t3 = prof_ns();
        g_prof_pad += t1 - t0;
        g_prof_snd += t2 - t1;
        g_prof_audio += t3 - t2;
    }
    gs.csr |= 0x08ull;  // VSINT flag
    intc_raise(2);      // VBLANK start
    intc_raise(3);      // VBLANK end
    if (vsync_flag_ptr) bus.write32(vsync_flag_ptr, 1);
    if (vsync_csr_ptr) bus.write64(vsync_csr_ptr, gs.csr);
    // Hardware interrupts are generated continuously; the GS VSINT flag is sticky until acked.
}

// Find the next enabled handler matching `dmac`/`cause` in kernel queue order.
// `after_id` == 0 starts at the front; otherwise scanning resumes after that handler.
// Handler IDs stay valid across insert/remove because removed entries keep their slot.
IntcHandler* System::find_irq_handler(bool dmac, u32 cause, u32 after_id, size_t& out_index) {
    size_t start = 0;
    if (after_id != 0) {
        start = handlers.size();
        for (size_t i = 0; i < handlers.size(); i++) {
            if (handlers[i].id == after_id) { start = i + 1; break; }
        }
    }
    for (size_t i = start; i < handlers.size(); i++) {
        IntcHandler& h = handlers[i];
        if (h.used && h.enabled && h.dmac == dmac && h.cause == cause) {
            out_index = i;
            return &h;
        }
    }
    return nullptr;
}

void System::enter_irq_handler(EeCpu& c, bool dmac, u32 cause, IntcHandler& h) {
    IrqFrame frame;
    frame.saved = c;
    frame.dmac = dmac;
    frame.cause = cause;
    frame.last_handler_id = h.id;
    irq_frames.push_back(frame);
    in_irq = true;
    logf("[irq] enter %s %u handler=%08x pc=%08x ra=%08x i_stat=%08x d_stat=%08x\n",
         dmac ? "dmac" : "intc", cause, h.fn, c.pc, gpr32(c, 31), i_stat, d_stat);
    c.stop = 0;
    c.branch_pending = 0;
    c.branch_flag = 0;
    set_gpr32(c, 4, cause);
    set_gpr32(c, 5, h.arg);
    set_gpr32(c, 28, h.gp);
    set_gpr32(c, 31, irq_return_addr);
    c.pc = h.fn;
}

void System::check_irq(EeCpu& c) {
    // Advance the synthetic IOP packet queue / client state machine before checking for
    // pending interrupts, so newly queued IOP->EE packets can be delivered right away.
    sif_iop_pump();
    if (in_irq || !irq_frames.empty()) return;
    if (exit_requested || halt_cpu) return;

    const u32 status = c.cop0[12];
    const bool master = (status & 0x01u) && (status & 0x10000u) &&
                        !(status & 0x02u) && !(status & 0x04u);
    if (!master) return;

    // DMAC channel interrupt (EE INT1 / Cause.IP3): serviced independently of the INTC mask.
    if (status & 0x800u) {
        u32 dmac_pend = d_stat & ((d_stat >> 16) & 0x3FFu) & 0x3FFu;
        while (dmac_pend) {
            u32 ch = 0;
            while (ch < 10 && !(dmac_pend & (1u << ch))) ch++;
            if (ch >= 10) break;
            // The kernel acknowledges the channel in D_STAT before calling handlers.
            d_stat &= ~(1u << ch);
            size_t idx = 0;
            IntcHandler* found = find_irq_handler(true, ch, 0, idx);
            if (!found) {
                dmac_pend = d_stat & ((d_stat >> 16) & 0x3FFu) & 0x3FFu;
                continue;
            }
            enter_irq_handler(c, true, ch, *found);
            return;
        }
    }

    // INTC interrupt (EE INT0 / Cause.IP2).
    if (!(status & 0x400u) || intc_delay > 0) return;
    u32 pend = i_stat & i_mask;
    if (!pend) return;
    u32 bit = 0;
    while (bit < 32 && !(pend & (1u << bit))) bit++;
    if (bit >= 32) return;

    // The kernel's INTC dispatcher acknowledges the cause (W1C) before calling handlers.
    i_stat &= ~(1u << bit);
    size_t idx = 0;
    IntcHandler* found = find_irq_handler(false, bit, 0, idx);
    if (!found) return;  // unhandled enabled interrupt is acknowledged
    enter_irq_handler(c, false, bit, *found);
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

// Queue an RPC bind request from the synthetic IOP to one of the game's EE-side RPC servers
// (PFS.IRX uses SID 0x791, SOUNDSYS.IRX 0x1231). The EE replies with a REND packet carrying
// the server pointers, which we capture in sif_iop_receive.
void System::sif_iop_queue_ee_bind(u32 sid, u32 cd) {
    u32 w[16] = {};
    w[0] = 0x40u;          // psize:8 | dsize:24 (no extra data)
    w[1] = 0;
    w[2] = 0x80000009u;    // SIF_CMD_RPC_BIND
    w[3] = 0;
    w[4] = 6;              // rec_id
    w[5] = sif.pfs_pkt;
    w[6] = sif.pfs_rpc_id++;
    w[7] = cd;
    w[8] = sid;
    sif_iop_send_packet(w, 16);
}

// Send an RPC call from the synthetic IOP to an EE-side server bound earlier. The payload
// is written directly into the EE server buffer (cd->buf) learned from bind.
void System::sif_iop_send_ee_call(u32 cd, u32 sd, u32 buf, u32 rpc_number,
                                  const std::vector<u8>& payload, u32 rmode) {
    if (buf) {
        for (size_t i = 0; i < payload.size(); i++)
            bus.write8(buf + (u32)i, payload[i]);
    }
    u32 w[16] = {};
    w[0] = 0x40u | (((u32)payload.size() & 0xFFFFFFu) << 8);
    w[1] = payload.empty() ? 0u : buf;
    w[2] = 0x8000000Au;    // SIF_CMD_RPC_CALL
    w[3] = 0;
    w[4] = 6;              // rec_id
    w[5] = sif.pfs_pkt;
    w[6] = sif.pfs_rpc_id++;
    w[7] = cd;
    w[8] = rpc_number;
    w[9] = (u32)payload.size();
    w[12] = rmode;
    w[13] = sd;
    sif_iop_send_packet(w, 16);
}

// Opaque IOP address of SOUNDSYS.IRX's SifRpcClientData_t; only has to differ from pfs_cd.
static constexpr u32 kSoundClient = 0x00018c40u;

void System::sif_iop_pump() {
    // Retry binding the synthetic PFS client if the EE server was not registered yet.
    if (sif.pfs_state == 1) {
        if (sif.pfs_retry > 0) {
            sif.pfs_retry--;
        } else if (sif.tx_queue.empty()) {
            sif.pfs_state = 2;
            sif_iop_queue_ee_bind(0x791u, sif.pfs_cd);
        }
    }
    if (sif.snd.state == 1) {
        if (sif.snd.retry > 0) {
            sif.snd.retry--;
        } else if (sif.tx_queue.empty()) {
            sif.snd.state = 2;
            sif_iop_queue_ee_bind(0x1231u, kSoundClient);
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

// ---------------------------------------------------------------------------------------------
// Synthetic FILEIO (SID 0x80000001)
// ---------------------------------------------------------------------------------------------
//
// Older clients call the FILEIO RPCs synchronously and expect the result in the RPC reply.
// Some newer Sony client libraries wrap FILEIO in an async protocol instead: the request
// packet starts with { wake_token, result_ptr, 4 } and the RPC only acknowledges that the
// request was queued. The IOP then fills a completion block in EE RAM (its address is sent
// in the RPC 0xFF version handshake), writes any bulk read data straight into the caller's
// buffer, and raises SIF command CID 0x80000011 so the EE-side handler copies the result
// payload and signals the wake token (a semaphore id).
static void put_u32(std::vector<u8>& out, u32 v);
static u32 get_u32(const u8* p, u32 size, u32 off);
namespace {
std::string dare_norm_key(const std::string& in);
}

static void fio_set32(std::vector<u8>& b, size_t off, u32 v) {
    if (off + 4 > b.size()) return;
    b[off + 0] = (u8)(v & 0xFF);
    b[off + 1] = (u8)((v >> 8) & 0xFF);
    b[off + 2] = (u8)((v >> 16) & 0xFF);
    b[off + 3] = (u8)((v >> 24) & 0xFF);
}

u32 System::fileio_rpc_custom(u32 rpc_number, const u8* send, u32 send_size,
                              std::vector<u8>& reply) {
    if (!send || send_size < 0x14) return 0;
    const u32 token = get_u32(send, send_size, 0);
    const u32 result_ptr = get_u32(send, send_size, 4);
    const u32 result_size_req = get_u32(send, send_size, 8);
    const u32 result_size = (result_size_req && result_size_req <= 4) ? result_size_req : 4u;
    s32 result = -1;

    Sif::PendingFileIo pend;
    pend.block_addr = sif.fileio_completion;
    pend.block.assign(0xa4, 0);

    auto fd_of = [&](u32 fd) -> Sif::FileIoFd* {
        if (fd < 3u) return nullptr;
        u32 idx = fd - 3u;
        if (idx >= sif.fileio_fds.size() || !sif.fileio_fds[idx].used) return nullptr;
        return &sif.fileio_fds[idx];
    };
    auto load_range = [&](const std::string& path, u64 off, u32 size, std::vector<u8>& out) -> bool {
        out.clear();
        if (file_range_loader) return file_range_loader(path, off, size, out);
        if (!file_loader) return false;
        std::vector<u8> whole;
        if (!file_loader(path, whole)) return false;
        size_t a = off < whole.size() ? (size_t)off : whole.size();
        size_t n = std::min<size_t>((size_t)size, whole.size() - a);
        out.assign(whole.begin() + a, whole.begin() + a + n);
        return true;
    };

    if (rpc_number == 0u) {  // open: flags @+0x0c, path @+0x14 (up to 0x400 bytes)
        std::string path;
        for (u32 i = 0; i < 0x400u && 0x14u + i < send_size; i++) {
            char ch = (char)send[0x14u + i];
            if (!ch) break;
            path.push_back(ch);
        }
        const u32 flags = get_u32(send, send_size, 0x0c);
        bool exists = false;
        u64 fsize = 0;
        bool in_image = false;
        u64 image_base = 0;
        if (!path.empty()) {
            if (file_size_loader && file_size_loader(path, fsize)) {
                exists = true;
            } else if (file_range_loader) {
                std::vector<u8> probe;
                exists = file_range_loader(path, 0, 1, probe);
                if (exists) fsize = probe.size();
            } else if (file_loader) {
                std::vector<u8> whole;
                exists = file_loader(path, whole);
                if (exists) fsize = whole.size();
            }
            // The game opens level/menu resources with ordinary FILEIO paths (e.g.
            // "cdrom0:\\PAL\\LE_CLEAR\\0_0\\EN_0_C.FBZ;1") that live inside the DI archive
            // loaded through DARE. Serve such paths from the loaded image.
            if (!exists && sif.dare.loaded) {
                const std::string key = dare_norm_key(path);
                for (const auto& e : sif.dare.entries) {
                    if (e.path == key && e.zipped > 0) {
                        exists = true;
                        fsize = e.zipped;
                        in_image = true;
                        image_base = e.offset;
                        break;
                    }
                }
            }
        }
        if (!exists) {
            result = -2;  // ENOENT
            logf("[fileio] open \"%s\" FAILED\n", path.c_str());
        } else {
            size_t slot = sif.fileio_fds.size();
            for (size_t i = 0; i < sif.fileio_fds.size(); i++) {
                if (!sif.fileio_fds[i].used) { slot = i; break; }
            }
            if (slot == sif.fileio_fds.size()) sif.fileio_fds.emplace_back();
            auto& f = sif.fileio_fds[slot];
            f.used = true;
            f.path = path;
            f.pos = 0;
            f.size = fsize;
            f.flags = flags;
            f.in_image = in_image;
            f.image_base = image_base;
            result = (s32)(3u + slot);
            logf("[fileio] open \"%s\" flags=%08x -> fd=%d size=%llu%s\n",
                 path.c_str(), flags, result, (unsigned long long)fsize,
                 in_image ? " (DI image)" : "");
        }
    } else if (rpc_number == 1u) {  // close: fd @+0x0c
        u32 fd = get_u32(send, send_size, 0x0c);
        if (Sif::FileIoFd* f = fd_of(fd)) {
            f->used = false;
            result = 0;
            logf("[fileio] close fd=%u\n", fd);
        } else {
            result = -9;  // EBADF
        }
    } else if (rpc_number == 2u) {  // read: fd @+0x0c, ptr @+0x10, size @+0x14
        const u32 fd = get_u32(send, send_size, 0x0c);
        const u32 ptr = get_u32(send, send_size, 0x10);
        const s32 rsize = (s32)get_u32(send, send_size, 0x14);
        Sif::FileIoFd* f = fd_of(fd);
        if (!f) {
            result = -9;
        } else if (rsize < 0) {
            result = -22;
        } else if (rsize == 0) {
            result = 0;
        } else {
            u32 want = (u32)rsize;
            if (want > 0x1000000u) want = 0x1000000u;  // sanity cap (16 MB per request)
            std::vector<u8> data;
            bool ok = true;
            u32 got = 0;
            if (f->size && f->pos >= f->size) {
                got = 0;
            } else {
                if (f->size && (u64)want > f->size - f->pos) want = (u32)(f->size - f->pos);
                if (f->in_image) {
                    ok = dare_read_range(sif.dare.image_path, f->image_base + f->pos, want, data);
                } else {
                    ok = load_range(f->path, f->pos, want, data);
                }
                if (ok) {
                    if (data.size() > (size_t)want) data.resize(want);
                    got = (u32)data.size();
                    f->pos += got;
                }
            }
            if (!ok) {
                result = -5;  // EIO
            } else {
                result = (s32)got;
                // Split the transfer around 64-byte alignment: the unaligned head/tail go
                // into the completion block's read_data, the aligned middle is written
                // straight into EE memory like the IOP driver's SIF DMA.
                u32 head_len = 0, main_len = 0, tail_len = 0;
                if (want < 64u) {
                    head_len = want;
                } else {
                    const u32 mis = ptr & 0x3Fu;
                    head_len = mis ? (64u - mis) : 0u;
                    if (head_len > want) head_len = want;
                    main_len = (want - head_len) & ~63u;
                    tail_len = want - head_len - main_len;
                }
                u32 h = std::min(got, head_len);
                u32 m = (got > h) ? std::min(got - h, main_len) : 0u;
                u32 t = (got > h + m) ? std::min(got - h - m, tail_len) : 0u;
                if (h) memcpy(pend.block.data() + 0x24, data.data(), h);              // buf1
                if (t) memcpy(pend.block.data() + 0x64, data.data() + h + m, t);     // buf2
                fio_set32(pend.block, 0x14, h);
                fio_set32(pend.block, 0x18, t);
                fio_set32(pend.block, 0x1c, ptr);
                fio_set32(pend.block, 0x20, ptr + h + main_len);
                if (m) {
                    pend.data_dest = ptr + h;
                    pend.data.assign(data.begin() + h, data.begin() + h + m);
                }
                logf("[fileio] read fd=%u ptr=%08x size=%u -> %u (head %u main %u tail %u)\n",
                     fd, ptr, want, got, h, m, t);
            }
        }
    } else if (rpc_number == 4u) {  // lseek: fd @+0x0c, offset @+0x10, whence @+0x14
        const u32 fd = get_u32(send, send_size, 0x0c);
        const s32 off = (s32)get_u32(send, send_size, 0x10);
        const s32 whence = (s32)get_u32(send, send_size, 0x14);
        Sif::FileIoFd* f = fd_of(fd);
        if (!f) {
            result = -9;
        } else {
            s64 base = 0;
            if (whence == 0) base = 0;
            else if (whence == 1) base = (s64)f->pos;
            else if (whence == 2) base = (s64)f->size;
            else base = -1;
            s64 np = (base < 0) ? -1 : base + off;
            if (np < 0) {
                result = -22;
            } else {
                f->pos = (u64)np;
                result = (s32)np;
                logf("[fileio] lseek fd=%u off=%d whence=%d -> %d\n", fd, off, whence, result);
            }
        }
    } else {
        result = -1;  // unsupported operation: complete with an error instead of hanging
        logf("[fileio] unhandled op %u (send=%u)\n", rpc_number, send_size);
    }

    fio_set32(pend.block, 0, token);
    fio_set32(pend.block, 4, rpc_number);  // opcode; 2 = read_data dispatch in the handler
    fio_set32(pend.block, 8, result_ptr);
    fio_set32(pend.block, 0x0c, result_size);
    fio_set32(pend.block, 0x10, (u32)result);

    if (pend.block_addr) {
        sif.fileio_pending.push_back(std::move(pend));
    } else {
        logf("[fileio] no completion block address (missing RPC 0xFF handshake)\n");
    }
    put_u32(reply, 1u);  // non-zero: request accepted, guest waits on the wake token
    return 1u;
}

void System::fileio_process_pending() {
    for (size_t i = 0; i < sif.fileio_pending.size();) {
        auto& p = sif.fileio_pending[i];
        if (p.delay > 0) {
            p.delay--;
            i++;
            continue;
        }
        if (p.data_dest && !p.data.empty()) {
            for (size_t k = 0; k < p.data.size(); k++)
                bus.write8(p.data_dest + (u32)k, p.data[k]);
        }
        if (p.block_addr && !p.block.empty()) {
            for (size_t k = 0; k < p.block.size(); k++)
                bus.write8(p.block_addr + (u32)k, p.block[k]);
        }
        // Trigger the EE-side FILEIO completion handler (CID 0x80000011).
        sif_iop_send_cmd(0x80000011u, nullptr, 0);
        sif.fileio_pending.erase(sif.fileio_pending.begin() + (long)i);
    }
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
                // Mirrors PFS.IRX's completion notification to the EE-side server.
                sif_iop_send_ee_call(sif.pfs_cd, sif.pfs_sd, sif.pfs_buf, p.ee_rpc, {}, 1);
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

// ---------------------------------------------------------------------------------------------
// Synthetic PADMAN (XPADMAN-compatible) RPC service and pad DMA buffers
// ---------------------------------------------------------------------------------------------
//
// The new libpad interface binds SID 0x80000100 and sends command buffers (128 bytes, both
// request and reply) over RPC 1. It then polls a 256-byte double buffer in EE RAM that the
// IOP pad driver fills via SIF DMA once per vblank (struct pad_data_new x2).
void System::pad_update_slot(int port, int slot) {
    if (port < 0 || port >= 2 || slot < 0 || slot >= 4) return;
    PadSlot& ps = pad.slots[port][slot];
    if (!ps.area) return;

    u8 buf[128] = {};
    u16 pressed = (u16)(pad.buttons | pad.movie_buttons);
    u16 btns = (u16)~pressed;  // controller buttons are active-low
    buf[0] = 0;                // ok / data[0] (padman writes 0)
    buf[1] = ps.mode;          // controller id: 0x41 digital, 0x73 analog, 0x79 with pressure
    buf[2] = (u8)(btns & 0xFF);
    buf[3] = (u8)(btns >> 8);
    buf[4] = pad.rx;
    buf[5] = pad.ry;
    buf[6] = pad.lx;
    buf[7] = pad.ly;
    // Pressure bytes: right, left, up, down, triangle, circle, cross, square, L1, R1, L2, R2.
    static const u16 kPressureMask[12] = {
        0x0020, 0x0080, 0x0010, 0x0040, 0x1000, 0x2000,
        0x4000, 0x8000, 0x0400, 0x0800, 0x0100, 0x0200,
    };
    if (ps.mode == 0x79)
        for (int i = 0; i < 12; i++) buf[8 + i] = (pressed & kPressureMask[i]) ? 0xFF : 0;

    u32 f = ps.frame;
    auto wr = [&buf](u32 off, u32 v) {
        buf[off + 0] = (u8)(v & 0xFF);
        buf[off + 1] = (u8)((v >> 8) & 0xFF);
        buf[off + 2] = (u8)((v >> 16) & 0xFF);
        buf[off + 3] = (u8)((v >> 24) & 0xFF);
    };
    wr(32, 0);                 // actDirData[0]
    wr(36, 0);                 // actDirData[1]
    wr(40, 0);                 // actAlignData[0]
    wr(44, 0);                 // actAlignData[1]
    wr(88, f);                 // frame
    wr(92, 0);                 // findPadRetries
    wr(96, 32);                // length (padButtonStatus size)
    buf[100] = 2;              // modeConfig: mode table read, configuration supported
    buf[101] = ps.mode;        // modeCurId
    buf[102] = 3;              // model: DualShock 2 (scePadInfoPressMode needs >= 2)
    buf[103] = 1;              // buttonDataReady
    buf[104] = 2;              // nrOfModes
    buf[105] = ps.mode != 0x41;  // modeCurOffs: index of the current mode in the table
    buf[106] = 2;              // nrOfActuators
    buf[107] = 0;              // numActComb
    buf[108] = 0;              // val_c6
    buf[109] = ps.mode != 0x41;  // mode: 0 digital, 1 analog
    buf[110] = 3;              // lock
    buf[111] = 0;              // actDirSize
    buf[112] = 6;              // state: PAD_STATE_STABLE
    buf[113] = 0;              // reqState: PAD_RSTAT_COMPLETE
    buf[114] = 1;              // currentTask: polling (libpad refuses mode queries otherwise)
    buf[115] = 0;              // runTask
    buf[116] = 0;              // stat70bit
    buf[121] = 0xFF;           // buttonMask, little-endian: 18 readable buttons/pressures
    buf[122] = 0xFF;
    buf[123] = 0x03;

    // padman alternates halves: even stored frames go to the second half, odd to the first.
    u32 off = (f & 1u) ? 0u : 128u;
    for (u32 i = 0; i < 128; i++) bus.write8(ps.area + off + i, buf[i]);
    ps.frame = f + 1;
}

void System::pad_update_all() {
    // Skip video playback: whenever the IPU executes commands, tap Start (which PSS
    // players use to skip) for a few frames every 30 frames until it goes quiet.
    pad.movie_buttons = 0;
    if (pad.skip_movies) {
        const u64 f = gs.frame_count;
        if (ipu.commands != pad.movie_last_cmds) {
            pad.movie_last_cmds = ipu.commands;
            pad.movie_until = f + 30;
        }
        if (f <= pad.movie_until && f >= pad.movie_next_tap) {
            pad.movie_next_tap = f + 30;
            pad.movie_hold_until = f + 4;
        }
        if (f <= pad.movie_hold_until) pad.movie_buttons = 0x0008;  // Start
    }
    for (int port = 0; port < 2; port++)
        for (int slot = 0; slot < 4; slot++)
            if (pad.slots[port][slot].area) pad_update_slot(port, slot);
}

u32 System::sif_pad_rpc(u32 sid, u32 rpc_number, const u8* send, u32 send_size,
                        std::vector<u8>& reply) {
    (void)sid;
    if (rpc_number != 1u) {
        logf("[pad] unhandled RPC number %u\n", rpc_number);
        return 0;
    }
    std::vector<u8> out(128, 0);
    u32 copy = std::min<u32>(send_size, 128u);
    if (send) memcpy(out.data(), send, copy);
    auto set = [&out](u32 idx, u32 v) {
        out[idx * 4 + 0] = (u8)(v & 0xFF);
        out[idx * 4 + 1] = (u8)((v >> 8) & 0xFF);
        out[idx * 4 + 2] = (u8)((v >> 16) & 0xFF);
        out[idx * 4 + 3] = (u8)((v >> 24) & 0xFF);
    };
    u32 cmd = get_u32(send, send_size, 0);
    switch (cmd) {
    case 0x01: {  // OPEN: data[1]=port, data[2]=slot, data[4]=padArea
        u32 port = get_u32(send, send_size, 4);
        u32 slot = get_u32(send, send_size, 8);
        u32 area = get_u32(send, send_size, 16);
        if (port < 2 && slot < 4 && area != 0) {
            PadSlot& ps = pad.slots[port][slot];
            ps.area = area;
            ps.frame = 0;
            ps.mode = 0x41;
            pad_update_slot((int)port, (int)slot);
            pad_update_slot((int)port, (int)slot);
            set(3, 1);  // padPortOpen returns 1
            set(5, 0x000B0000u + port * 0x1000u + slot * 0x100u);  // opaque IOP padBuf
            logf("[pad] open port=%u slot=%u area=%08x -> 1\n", port, slot, area);
        } else {
            set(3, 0);
            logf("[pad] open port=%u slot=%u area=%08x FAILED\n", port, slot, area);
        }
        break;
    }
    case 0x03: {  // INFO_ACT: result at data[5]
        set(5, 0);
        break;
    }
    case 0x04: {  // INFO_COMB: result at data[5]
        set(5, 0);
        break;
    }
    case 0x05: {  // INFO_MODE: data[3]=infoMode, data[4]=index, result at data[5]
        u32 mode = get_u32(send, send_size, 12);
        u32 index = get_u32(send, send_size, 16);
        u32 port = get_u32(send, send_size, 4), slot = get_u32(send, send_size, 8);
        u32 id = (port < 2 && slot < 4) ? pad.slots[port][slot].mode : 0;
        u32 res = 0;
        if (mode == 1) res = id;              // PAD_MODECURID
        else if (mode == 2) res = id;         // PAD_MODECUREXID
        else if (mode == 3) res = id != 0x41; // PAD_MODECUROFFS
        else if (mode == 4) res = index == 0 ? 4 : (index == 1 ? 7 : 0);  // PAD_MODETABLE (0=digital 4, 1=analog 7)
        set(5, res);
        logf("[pad] info_mode mode=%u index=%u -> %08x\n", mode, index, res);
        break;
    }
    case 0x06: {  // SET_MMODE: result at data[5]
        u32 port = get_u32(send, send_size, 4), slot = get_u32(send, send_size, 8);
        u32 offs = get_u32(send, send_size, 12);
        if (port < 2 && slot < 4) pad.slots[port][slot].mode = offs == 1 ? 0x73 : 0x41;
        set(5, 1);
        logf("[pad] set_mainmode port=%u slot=%u mode=%u lock=%u -> 1\n",
             port, slot, offs, get_u32(send, send_size, 16));
        break;
    }
    case 0x07: {  // SET_ACTDIR: result at data[5]
        set(5, 1);
        break;
    }
    case 0x08: {  // SET_ACTALIGN: result at data[5]
        set(5, 1);
        logf("[pad] set_actalign port=%u slot=%u -> 1\n",
             get_u32(send, send_size, 4), get_u32(send, send_size, 8));
        break;
    }
    case 0x09: {  // GET_BTNMASK: result at data[3]
        set(3, 0x3FFFF);
        break;
    }
    case 0x0A: {  // SET_BTNINFO: data[3]=mask (0xFFF = pressure on, 0 = off), result at data[4]
        u32 port = get_u32(send, send_size, 4), slot = get_u32(send, send_size, 8);
        u32 mask = get_u32(send, send_size, 12);
        if (port < 2 && slot < 4) pad.slots[port][slot].mode = mask ? 0x79 : 0x73;
        set(4, 1);
        logf("[pad] set_btninfo port=%u slot=%u mask=%03x -> 1\n", port, slot, mask);
        break;
    }
    case 0x0B: {  // SET_VREF: result at data[7]
        set(7, 1);
        break;
    }
    case 0x0C: {  // GET_PORTMAX: result at data[3]
        set(3, 2);
        break;
    }
    case 0x0D: {  // GET_SLOTMAX: result at data[3]
        set(3, 4);
        break;
    }
    case 0x0E: {  // CLOSE: data[1]=port, data[2]=slot; result at data[3]
        u32 port = get_u32(send, send_size, 4);
        u32 slot = get_u32(send, send_size, 8);
        if (port < 2 && slot < 4) pad.slots[port][slot] = PadSlot{};
        set(3, 1);
        logf("[pad] close port=%u slot=%u -> 1\n", port, slot);
        break;
    }
    case 0x0F: {  // END: result at data[3]
        set(3, 1);
        break;
    }
    case 0x10: {  // INIT: result at data[3]
        set(3, 1);
        break;
    }
    case 0x12: {  // GET_MODVER: result at data[3]
        set(3, pad.modver);
        logf("[pad] get_modver -> %08x\n", pad.modver);
        break;
    }
    default:
        logf("[pad] unhandled command %08x\n", cmd);
        set(3, 1);
        break;
    }
    reply = std::move(out);
    return 1;
}

// ---------------------------------------------------------------------------------------------
// Synthetic MCSERV (XMCSERV-compatible) RPC service
// ---------------------------------------------------------------------------------------------
namespace {

constexpr u32 kMcAttrReadable = 0x0001;
constexpr u32 kMcAttrWriteable = 0x0002;
constexpr u32 kMcAttrExecutable = 0x0004;
constexpr u32 kMcAttrDupProhibit = 0x0008;
constexpr u32 kMcAttrFile = 0x0010;
constexpr u32 kMcAttrSubdir = 0x0020;
constexpr u32 kMcCreateDir = 0x0040;
constexpr u32 kMcAttrHidden = 0x2000;
constexpr u32 kMcCreateFile = 0x0200;
constexpr u32 kMcAttrMode0400 = 0x0400;
constexpr u32 kMcAttrExists = 0x8000;
constexpr u32 kMcFileMode = kMcAttrReadable | kMcAttrWriteable | kMcAttrExecutable |
                            kMcAttrFile | kMcAttrMode0400 | kMcAttrExists;          // 0x8417
constexpr u32 kMcDirMode = kMcAttrReadable | kMcAttrWriteable | kMcAttrExecutable |
                           kMcAttrSubdir | kMcAttrMode0400 | kMcAttrExists;         // 0x8427
constexpr u32 kMcResNoFormat = 0xFFFFFFFEu;
constexpr u32 kMcResNoEntry = 0xFFFFFFFCu;
constexpr u32 kMcResDeniedPermit = 0xFFFFFFFBu;
constexpr u32 kMcResNotEmpty = 0xFFFFFFFAu;
constexpr u32 kMcResUpLimitHandle = 0xFFFFFFF9u;
constexpr u32 kMcResFailDetect = 0xFFFFFFF4u;

void mc_fill_time(u8* t) {
    // Fixe date: 2026-12-31 12:00:00 (PS2 RTC layout: resv, sec, min, hour, day, month, year).
    memset(t, 0, 8);
    t[0] = 0; t[1] = 0; t[2] = 0; t[3] = 12;
    t[4] = 31; t[5] = 12; t[6] = 0xEA; t[7] = 0x07;
}

std::string mc_lower_ascii(const std::string& s) {
    std::string r = s;
    for (char& c : r)
        if (c >= 'A' && c <= 'Z') c = (char)(c - 'A' + 'a');
    return r;
}

std::string mc_norm_slashes(std::string s) {
    for (char& c : s)
        if (c == '\\') c = '/';
    return s;
}

std::string mc_parent_path(const std::string& p) {
    if (p.empty() || p == "/") return "/";
    size_t slash = p.find_last_of('/');
    if (slash == std::string::npos || slash == 0) return "/";
    return p.substr(0, slash);
}

std::string mc_base_name(const std::string& p) {
    if (p.empty() || p == "/") return std::string();
    size_t slash = p.find_last_of('/');
    return slash == std::string::npos ? p : p.substr(slash + 1);
}

std::string mc_join_path(const std::string& base, const std::string& input) {
    std::string s = mc_norm_slashes(input);
    std::string out;
    if (s.empty() || s[0] != '/') {
        if (base != "/" && !base.empty()) out = base;
    }
    size_t i = 0;
    while (i <= s.size()) {
        size_t j = s.find('/', i);
        if (j == std::string::npos) j = s.size();
        const std::string comp = s.substr(i, j - i);
        if (comp.empty() || comp == ".") {
            // skip
        } else if (comp == "..") {
            if (!out.empty()) {
                const size_t slash = out.find_last_of('/');
                if (slash == std::string::npos || slash == 0) out.clear();
                else out.resize(slash);
            }
        } else {
            out += '/';
            out += comp;
        }
        if (j == s.size()) break;
        i = j + 1;
    }
    return out.empty() ? "/" : out;
}

int mc_find_entry(const System::MemCardState& mc, const std::string& path) {
    if (path == "/") return -2;  // virtual root
    for (size_t i = 0; i < mc.entries.size(); i++)
        if (mc.entries[i].path == path) return (int)i;
    const std::string low = mc_lower_ascii(path);
    for (size_t i = 0; i < mc.entries.size(); i++)
        if (mc_lower_ascii(mc.entries[i].path) == low) return (int)i;
    return -1;
}

std::string mc_canonical_path(const System::MemCardState& mc, const std::string& path, int idx) {
    if (idx == -2) return "/";
    if (idx >= 0 && (size_t)idx < mc.entries.size()) return mc.entries[idx].path;
    return path;
}

bool mc_is_dir_idx(const System::MemCardState& mc, int idx) {
    if (idx == -2) return true;
    return idx >= 0 && (size_t)idx < mc.entries.size() && mc.entries[idx].is_dir;
}

std::vector<int> mc_children_of(const System::MemCardState& mc, const std::string& dir) {
    std::vector<int> out;
    const std::string want = mc_lower_ascii(dir);
    for (size_t i = 0; i < mc.entries.size(); i++) {
        std::string par = mc_parent_path(mc.entries[i].path);
        if (mc_lower_ascii(par) == want) out.push_back((int)i);
    }
    return out;
}

bool mc_glob_match_ci(const char* pat, const char* str) {
    // Iterative wildcard matcher with '*' and '?' (case-insensitive ASCII).
    const char* star = nullptr;
    const char* retry = nullptr;
    while (*str) {
        if (*pat == '*') {
            star = pat++;
            retry = str;
        } else if (*pat == '?' || (*pat && mc_lower_ascii(std::string(1, *pat))[0] ==
                                           mc_lower_ascii(std::string(1, *str))[0])) {
            pat++;
            str++;
        } else if (star) {
            pat = star + 1;
            str = ++retry;
        } else {
            return false;
        }
    }
    while (*pat == '*') pat++;
    return *pat == 0;
}

std::string mc_string_from_send(const u8* send, u32 send_size, u32 off, u32 max_len) {
    std::string s;
    if (!send) return s;
    for (u32 i = 0; i < max_len && off + i < send_size; i++) {
        const char c = (char)send[off + i];
        if (!c) break;
        s.push_back(c);
    }
    return s;
}

void mc_write_ee(System& sys, u32 addr, const u8* data, u32 size) {
    if (!addr || !data || !size) return;
    for (u32 i = 0; i < size; i++) sys.bus.write8(addr + i, data[i]);
}

void mc_read_ee(System& sys, u32 addr, u8* data, u32 size) {
    if (!data || !size) return;
    for (u32 i = 0; i < size; i++) data[i] = addr ? sys.bus.read8(addr + i) : 0;
}

}  // namespace

void System::memcard_ensure_loaded() {
    if (memcard.loaded) return;
    memcard.loaded = true;
    if (!memcard.loader) return;
    std::vector<u8> bytes;
    if (!memcard.loader(bytes) || bytes.size() < 16) return;
    if (memcmp(bytes.data(), "MCM1", 4) != 0) {
        logf("[mc] save file has bad magic, starting with empty card\n");
        return;
    }
    size_t off = 4;
    auto rd32 = [&](u32& v) -> bool {
        if (off + 4 > bytes.size()) return false;
        memcpy(&v, bytes.data() + off, 4);
        off += 4;
        return true;
    };
    u32 ver = 0, fmt = 0, count = 0;
    if (!rd32(ver) || !rd32(fmt) || !rd32(count) || ver != 1 || count > 4096) {
        logf("[mc] save file is corrupt, starting with empty card\n");
        return;
    }
    MemCardState tmp;
    tmp.loaded = true;
    tmp.formatted = fmt != 0;
    tmp.cwd = "/";
    tmp.entries.reserve(count);
    for (u32 i = 0; i < count; i++) {
        MemCardEntry e;
        u32 plen = 0, dir = 0, attr = 0, dlen = 0;
        if (!rd32(plen) || plen == 0 || plen > 1024 || off + plen > bytes.size()) {
            logf("[mc] save file truncated at entry %u\n", i);
            return;
        }
        e.path.assign((const char*)bytes.data() + off, plen);
        off += plen;
        if (!rd32(dir) || !rd32(attr)) return;
        e.is_dir = dir != 0;
        e.attr = attr;
        if (off + 16 > bytes.size()) return;
        memcpy(e.created, bytes.data() + off, 8); off += 8;
        memcpy(e.modified, bytes.data() + off, 8); off += 8;
        if (!rd32(dlen) || dlen > (32u << 20) || off + dlen > bytes.size()) return;
        if (dlen) {
            e.data.assign(bytes.begin() + (long)off, bytes.begin() + (long)(off + dlen));
            off += dlen;
        }
        if (!e.is_dir && !dlen) e.data.clear();
        if (e.path.empty() || e.path[0] != '/') e.path.insert(e.path.begin(), '/');
        e.id = i + 1;
        tmp.entries.push_back(std::move(e));
    }
    tmp.next_id = count + 1;
    // Keep the frontend persistence callbacks: MemCardState holds them next to the card
    // contents, so preserve them across the replacement of the card data.
    auto loader = std::move(memcard.loader);
    auto saver = std::move(memcard.saver);
    memcard = std::move(tmp);
    memcard.loader = std::move(loader);
    memcard.saver = std::move(saver);
    logf("[mc] loaded %u entries\n", count);
}

void System::memcard_persist() {
    if (!memcard.saver) return;
    std::vector<u8> bytes;
    bytes.insert(bytes.end(), {'M', 'C', 'M', '1'});
    put_u32(bytes, 1);
    put_u32(bytes, memcard.formatted ? 1u : 0u);
    put_u32(bytes, (u32)memcard.entries.size());
    for (const auto& e : memcard.entries) {
        put_u32(bytes, (u32)e.path.size());
        bytes.insert(bytes.end(), e.path.begin(), e.path.end());
        put_u32(bytes, e.is_dir ? 1u : 0u);
        put_u32(bytes, e.attr);
        bytes.insert(bytes.end(), e.created, e.created + 8);
        bytes.insert(bytes.end(), e.modified, e.modified + 8);
        put_u32(bytes, (u32)e.data.size());
        bytes.insert(bytes.end(), e.data.begin(), e.data.end());
    }
    memcard.saver(bytes);
}

u32 System::sif_memcard_rpc(u32 rpc_number, const u8* send, u32 send_size,
                            std::vector<u8>& reply) {
    auto stat_reply = [&reply](s32 res) {
        put_u32(reply, (u32)res);
        put_u32(reply, 0x20Au);  // mcserv version (game's libmc requires >= 0x20A)
        put_u32(reply, 0x20Eu);  // mcman version (game's libmc requires >= 0x20E)
    };
    auto slot_ok = [&](u32 port, u32 slot) {
        return sif.mc_present && port < 2 && slot < 4;
    };
    auto card_ready = [&]() -> s32 {
        memcard_ensure_loaded();
        if (!sif.mc_present) return (s32)kMcResFailDetect;
        if (!memcard.formatted) return (s32)kMcResNoFormat;
        return 0;
    };
    auto alloc_handle = [&](u32 entry_idx, u32 pos, bool rd, bool wr, bool is_dir) -> s32 {
        for (size_t i = 0; i < memcard.handles.size(); i++) {
            if (memcard.handles[i].used) continue;
            if (i >= 32) break;
            auto& h = memcard.handles[i];
            h = MemCardHandle{};
            h.used = true;
            h.entry_id = memcard.entries[entry_idx].id;
            h.pos = pos;
            h.readable = rd;
            h.writable = wr;
            h.is_dir = is_dir;
            return (s32)i;
        }
        if (memcard.handles.size() >= 32) return (s32)kMcResUpLimitHandle;
        memcard.handles.emplace_back();
        auto& h = memcard.handles.back();
        h.used = true;
        h.entry_id = memcard.entries[entry_idx].id;
        h.pos = pos;
        h.readable = rd;
        h.writable = wr;
        h.is_dir = is_dir;
        return (s32)(memcard.handles.size() - 1);
    };
    auto find_entry_by_id = [&](u32 id) -> int {
        for (size_t i = 0; i < memcard.entries.size(); i++)
            if (memcard.entries[i].id == id) return (int)i;
        return -1;
    };
    auto handle_valid = [&](s32 fd) -> MemCardHandle* {
        if (fd < 0 || (size_t)fd >= memcard.handles.size()) return nullptr;
        return memcard.handles[(size_t)fd].used ? &memcard.handles[(size_t)fd] : nullptr;
    };
    auto close_handles_for_id = [&](u32 id) {
        for (auto& h : memcard.handles)
            if (h.used && h.entry_id == id) h.used = false;
    };

    // Old MCSERV RPC numbering (ps2sdk libmc falls back to it if XMCSERV is absent).
    // Map it onto the XMCSERV handlers below; the request layouts are identical except GET_INFO.
    switch (rpc_number) {
    case 0x70: rpc_number = 0xFE; break;  // INIT
    case 0x71: rpc_number = 0x02; break;  // OPEN
    case 0x72: rpc_number = 0x03; break;  // CLOSE
    case 0x73: rpc_number = 0x05; break;  // READ
    case 0x74: rpc_number = 0x06; break;  // WRITE
    case 0x75: rpc_number = 0x04; break;  // SEEK
    case 0x76: rpc_number = 0x0D; break;  // GET_DIR
    case 0x77: rpc_number = 0x10; break;  // FORMAT
    case 0x79: rpc_number = 0x0F; break;  // DELETE
    case 0x7B: rpc_number = 0x0C; break;  // CH_DIR
    case 0x7C: rpc_number = 0x0E; break;  // SET_INFO
    case 0x7D: rpc_number = 0x33; break;  // ERASE_BLOCK (stubbed ok)
    case 0x80: rpc_number = 0x11; break;  // UNFORMAT
    default: break;
    }

    auto free_clusters = [&]() -> s32 {
        u32 used = 0;
        for (const auto& e : memcard.entries) {
            if (e.is_dir) used += 1;
            else used += (u32)((e.data.size() + 1023u) / 1024u);
        }
        return used >= 8000u ? 0 : (s32)(8000u - used);
    };

    switch (rpc_number) {
    case 0xFE: {  // XMCSERV CMD_INIT
        memcard_ensure_loaded();
        logf("[mc] init -> 0\n");
        stat_reply(0);
        return 1;
    }
    case 0x01: {  // XMCSERV GET_INFO (new): mcGetInfo2
        const u32 port = get_u32(send, send_size, 4);
        const u32 slot = get_u32(send, send_size, 8);
        const u32 f_size = get_u32(send, send_size, 12);   // formatted requested
        const u32 f_off = get_u32(send, send_size, 16);    // free clusters requested
        const u32 f_orig = get_u32(send, send_size, 20);   // card type requested
        const u32 param = get_u32(send, send_size, 28);
        const bool present = slot_ok(port, slot);
        memcard_ensure_loaded();
        const bool formatted = present && memcard.formatted;
        const s32 type = present ? 2 : 0;  // sceMcTypePS2
        const s32 free_cl = formatted ? free_clusters() : 0;
        if (param) {
            u8 zero[192] = {};
            mc_write_ee(*this, param, zero, sizeof(zero));
            if (f_orig > 0) bus.write32(param + 0, (u32)type);
            if (f_off > 0) bus.write32(param + 4, (u32)free_cl);
            if (f_size > 0) bus.write32(param + 144, formatted ? 1u : 0u);
        }
        const s32 res = present ? (formatted ? 0 : (s32)kMcResNoFormat)
                                : (s32)kMcResFailDetect;
        logf("[mc] getinfo2 port=%u slot=%u type=%d free=%d formatted=%d -> %d\n",
             port, slot, type, free_cl, formatted ? 1 : 0, res);
        stat_reply(res);
        return 1;
    }
    case 0x78: {  // MCSERV GET_INFO (old)
        const u32 port = get_u32(send, send_size, 4);
        const u32 slot = get_u32(send, send_size, 8);
        const u32 f_size = get_u32(send, send_size, 12);   // type requested
        const u32 f_off = get_u32(send, send_size, 16);    // free requested
        const u32 param = get_u32(send, send_size, 28);
        const bool present = slot_ok(port, slot);
        memcard_ensure_loaded();
        const bool formatted = present && memcard.formatted;
        const s32 type = present ? 2 : 0;
        const s32 free_cl = formatted ? free_clusters() : 0;
        if (param) {
            u8 zero[64] = {};
            mc_write_ee(*this, param, zero, sizeof(zero));
            if (f_size > 0) bus.write32(param + 0, (u32)type);
            if (f_off > 0) bus.write32(param + 4, (u32)free_cl);
        }
        const s32 res = present ? (formatted ? 0 : (s32)kMcResNoFormat)
                                : (s32)kMcResFailDetect;
        logf("[mc] getinfo port=%u slot=%u type=%d free=%d -> %d\n",
             port, slot, type, free_cl, res);
        stat_reply(res);
        return 1;
    }
    case 0x02: {  // OPEN / MKDIR
        const u32 port = get_u32(send, send_size, 0);
        const u32 slot = get_u32(send, send_size, 4);
        u32 flags = get_u32(send, send_size, 8);
        const std::string name = mc_string_from_send(send, send_size, 20, 1024);
        const s32 ready = card_ready();
        if (ready) {
            logf("[mc] open \"%s\" flags=%x -> %d (card)\n", name.c_str(), flags, ready);
            stat_reply(ready);
            return 1;
        }
        if (!slot_ok(port, slot) || name.empty()) {
            logf("[mc] open \"%s\" flags=%x -> no entry\n", name.c_str(), flags);
            stat_reply((s32)kMcResNoEntry);
            return 1;
        }
        std::string path = mc_join_path(memcard.cwd, name);
        const bool create_dir = (flags & kMcCreateDir) != 0;
        const bool create_file = (flags & kMcCreateFile) != 0;
        if (create_file) flags |= kMcAttrWriteable;

        int pidx = mc_find_entry(memcard, mc_parent_path(path));
        if (!mc_is_dir_idx(memcard, pidx)) {
            logf("[mc] open \"%s\" flags=%x -> no parent\n", name.c_str(), flags);
            stat_reply((s32)kMcResNoEntry);
            return 1;
        }
        const std::string parent = mc_canonical_path(memcard, mc_parent_path(path), pidx);
        const std::string base = mc_base_name(path);
        if (base.empty() || base == "." || base == "..") {
            stat_reply((s32)kMcResNoEntry);
            return 1;
        }
        path = parent == "/" ? "/" + base : parent + "/" + base;
        int idx = mc_find_entry(memcard, path);

        if (create_dir) {
            if (idx != -1) {
                logf("[mc] mkdir \"%s\" -> exists\n", path.c_str());
                stat_reply((s32)kMcResNoEntry);
                return 1;
            }
            MemCardEntry e;
            e.id = memcard.next_id++;
            e.path = path;
            e.is_dir = true;
            e.attr = kMcDirMode | (flags & kMcAttrHidden);
            mc_fill_time(e.created);
            mc_fill_time(e.modified);
            memcard.entries.push_back(std::move(e));
            memcard_persist();
            logf("[mc] mkdir \"%s\" -> 0\n", path.c_str());
            stat_reply(0);
            return 1;
        }

        if (create_file) {
            if (idx >= 0 && memcard.entries[(size_t)idx].is_dir) {
                stat_reply((s32)kMcResNoEntry);
                return 1;
            }
            if (idx >= 0) {
                MemCardEntry& e = memcard.entries[(size_t)idx];
                close_handles_for_id(e.id);
                e.id = memcard.next_id++;
                e.is_dir = false;
                e.attr = kMcFileMode | (flags & kMcAttrHidden);
                e.data.clear();
                mc_fill_time(e.created);
                mc_fill_time(e.modified);
                idx = (int)mc_find_entry(memcard, e.path);
            } else {
                MemCardEntry e;
                e.id = memcard.next_id++;
                e.path = path;
                e.is_dir = false;
                e.attr = kMcFileMode | (flags & kMcAttrHidden);
                mc_fill_time(e.created);
                mc_fill_time(e.modified);
                memcard.entries.push_back(std::move(e));
                idx = (int)memcard.entries.size() - 1;
            }
        } else if (idx < 0) {
            logf("[mc] open \"%s\" flags=%x -> no entry\n", path.c_str(), flags);
            stat_reply((s32)kMcResNoEntry);
            return 1;
        }

        MemCardEntry& e = memcard.entries[(size_t)idx];
        const bool is_dir = e.is_dir;
        const bool rd = (flags & kMcAttrReadable) != 0;
        const bool wr = (flags & kMcAttrWriteable) != 0;
        if (!create_file) {
            if (wr && !(e.attr & kMcAttrWriteable)) {
                logf("[mc] open \"%s\" flags=%x -> denied (not writeable)\n", path.c_str(), flags);
                stat_reply((s32)kMcResDeniedPermit);
                return 1;
            }
            if (rd && !(e.attr & kMcAttrReadable)) {
                logf("[mc] open \"%s\" flags=%x -> denied (not readable)\n", path.c_str(), flags);
                stat_reply((s32)kMcResDeniedPermit);
                return 1;
            }
        }
        if (!is_dir && wr) {
            for (const auto& h : memcard.handles) {
                if (h.used && h.writable && h.entry_id == e.id) {
                    logf("[mc] open \"%s\" flags=%x -> denied (already open for write)\n",
                         path.c_str(), flags);
                    stat_reply((s32)kMcResDeniedPermit);
                    return 1;
                }
            }
        }
        const s32 fd = alloc_handle((u32)idx, 0, rd && !is_dir, wr && !is_dir, is_dir);
        if (create_file) memcard_persist();
        logf("[mc] open \"%s\" flags=%x fd=%d rd=%d wr=%d size=%zu%s -> %d\n",
             path.c_str(), flags, fd, rd ? 1 : 0, wr ? 1 : 0, e.data.size(),
             is_dir ? " (dir)" : "", fd);
        stat_reply(fd);
        return 1;
    }
    case 0x03: {  // CLOSE
        const s32 fd = (s32)get_u32(send, send_size, 0);
        MemCardHandle* h = handle_valid(fd);
        s32 res = (s32)kMcResDeniedPermit;
        if (h) {
            h->used = false;
            res = 0;
            memcard_persist();
        }
        logf("[mc] close fd=%d -> %d\n", fd, res);
        stat_reply(res);
        return 1;
    }
    case 0x04: {  // SEEK
        const s32 fd = (s32)get_u32(send, send_size, 0);
        const s32 offset = (s32)get_u32(send, send_size, 12);
        const s32 origin = (s32)get_u32(send, send_size, 16);
        MemCardHandle* h = handle_valid(fd);
        if (!h) {
            stat_reply((s32)kMcResDeniedPermit);
            return 1;
        }
        int idx = find_entry_by_id(h->entry_id);
        if (idx < 0) {
            stat_reply((s32)kMcResNoEntry);
            return 1;
        }
        s64 target = 0;
        if (origin == 0) target = offset;
        else if (origin == 2) target = (s64)memcard.entries[(size_t)idx].data.size() + offset;
        else target = (s64)h->pos + offset;
        if (target < 0) target = 0;
        if (target > 0x7FFFFFFF) target = 0x7FFFFFFF;
        h->pos = (u32)target;
        stat_reply((s32)h->pos);
        return 1;
    }
    case 0x05: {  // READ
        const s32 fd = (s32)get_u32(send, send_size, 0);
        const s32 req_size = (s32)get_u32(send, send_size, 12);
        const u32 buffer = get_u32(send, send_size, 24);
        const u32 param = get_u32(send, send_size, 28);
        MemCardHandle* h = handle_valid(fd);
        if (!h || !h->readable || h->is_dir) {
            logf("[mc] read fd=%d size=%d -> denied\n", fd, req_size);
            stat_reply((s32)kMcResDeniedPermit);
            return 1;
        }
        int idx = find_entry_by_id(h->entry_id);
        if (idx < 0) {
            stat_reply((s32)kMcResNoEntry);
            return 1;
        }
        const MemCardEntry& e = memcard.entries[(size_t)idx];
        u32 n = 0;
        if (req_size > 0 && h->pos < e.data.size()) {
            n = std::min<u32>((u32)req_size, (u32)(e.data.size() - h->pos));
            if (buffer) {
                for (u32 i = 0; i < n; i++) bus.write8(buffer + i, e.data[h->pos + i]);
            }
            h->pos += n;
        }
        if (param) {
            u8 zero[192] = {};
            mc_write_ee(*this, param, zero, sizeof(zero));
        }
        logf("[mc] read fd=%d size=%d -> %u (pos=%u/%zu)\n",
             fd, req_size, n, h->pos, e.data.size());
        stat_reply((s32)n);
        return 1;
    }
    case 0x06: {  // WRITE
        const s32 fd = (s32)get_u32(send, send_size, 0);
        const s32 req_size = (s32)get_u32(send, send_size, 12);
        const s32 origin = (s32)get_u32(send, send_size, 20);
        const u32 buffer = get_u32(send, send_size, 24);
        MemCardHandle* h = handle_valid(fd);
        if (!h || !h->writable || h->is_dir) {
            logf("[mc] write fd=%d size=%d origin=%d -> denied\n", fd, req_size, origin);
            stat_reply((s32)kMcResDeniedPermit);
            return 1;
        }
        int idx = find_entry_by_id(h->entry_id);
        if (idx < 0) {
            stat_reply((s32)kMcResNoEntry);
            return 1;
        }
        MemCardEntry& e = memcard.entries[(size_t)idx];
        u32 total = 0;
        if (origin > 0) {
            const u32 lead = std::min<u32>((u32)origin, 16u);
            for (u32 i = 0; i < lead; i++) {
                const u8 v = (send && 32u + i < send_size) ? send[32u + i] : 0;
                const size_t at = (size_t)h->pos + i;
                if (at >= e.data.size()) e.data.resize(at + 1, 0);
                e.data[at] = v;
            }
            h->pos += lead;
            total += lead;
        }
        if (req_size > 0) {
            u32 body = (u32)req_size;
            if (body > (16u << 20)) body = 16u << 20;
            if (buffer) {
                for (u32 i = 0; i < body; i++) {
                    const u8 v = bus.read8(buffer + i);
                    const size_t at = (size_t)h->pos + i;
                    if (at >= e.data.size()) e.data.resize(at + 1, 0);
                    e.data[at] = v;
                }
            } else {
                const size_t at = (size_t)h->pos;
                if (at + body > e.data.size()) e.data.resize(at + body, 0);
            }
            h->pos += body;
            total += body;
        }
        mc_fill_time(e.modified);
        memcard_persist();
        logf("[mc] write fd=%d size=%d origin=%d -> %u (pos=%u size=%zu)\n",
             fd, req_size, origin, total, h->pos, e.data.size());
        stat_reply((s32)total);
        return 1;
    }
    case 0x0A:
    case 0x7A: {  // FLUSH
        const s32 fd = (s32)get_u32(send, send_size, 0);
        MemCardHandle* h = handle_valid(fd);
        const s32 res = h ? 0 : (s32)kMcResDeniedPermit;
        if (h) memcard_persist();
        logf("[mc] flush fd=%d -> %d\n", fd, res);
        stat_reply(res);
        return 1;
    }
    case 0x0C: {  // CHDIR
        const u32 port = get_u32(send, send_size, 0);
        const u32 slot = get_u32(send, send_size, 4);
        const u32 curdir_ptr = get_u32(send, send_size, 16);
        const std::string name = mc_string_from_send(send, send_size, 20, 1024);
        const s32 ready = card_ready();
        if (ready || !slot_ok(port, slot)) {
            stat_reply(ready ? ready : (s32)kMcResFailDetect);
            return 1;
        }
        const std::string path = mc_join_path(memcard.cwd, name);
        const int idx = mc_find_entry(memcard, path);
        s32 res = (s32)kMcResNoEntry;
        if (mc_is_dir_idx(memcard, idx)) {
            memcard.cwd = mc_canonical_path(memcard, path, idx);
            res = 0;
            if (curdir_ptr) {
                u8 out[1024] = {};
                const size_t n = std::min<size_t>(memcard.cwd.size(), 1023);
                memcpy(out, memcard.cwd.data(), n);
                mc_write_ee(*this, curdir_ptr, out, 1024);
            }
        }
        logf("[mc] chdir \"%s\" -> %d cwd=\"%s\"\n", name.c_str(), res, memcard.cwd.c_str());
        stat_reply(res);
        return 1;
    }
    case 0x0D: {  // GET_DIR
        const u32 port = get_u32(send, send_size, 0);
        const u32 slot = get_u32(send, send_size, 4);
        const u32 flags = get_u32(send, send_size, 8);
        s32 maxent = (s32)get_u32(send, send_size, 12);
        const u32 table = get_u32(send, send_size, 16);
        const std::string name = mc_string_from_send(send, send_size, 20, 1024);
        const s32 ready = card_ready();
        if (ready || !slot_ok(port, slot)) {
            stat_reply(ready ? ready : (s32)kMcResFailDetect);
            return 1;
        }
        if (maxent <= 0) {
            logf("[mc] getdir \"%s\" maxent=%d -> 0\n", name.c_str(), maxent);
            stat_reply(0);
            return 1;
        }
        if ((flags & 1u) == 0 || !memcard.enum_valid) {
            const std::string nn = mc_norm_slashes(name);
            const size_t slash = nn.find_last_of('/');
            std::string dir_part = "/";
            std::string pattern = "*";
            if (slash == std::string::npos) {
                pattern = nn.empty() ? "*" : nn;
                dir_part = "";
            } else {
                dir_part = nn.substr(0, slash);
                if (dir_part.empty()) dir_part = "/";
                pattern = nn.substr(slash + 1);
                if (pattern.empty()) pattern = "*";
            }
            const std::string path = mc_join_path(memcard.cwd, dir_part);
            const int idx = mc_find_entry(memcard, path);
            if (!mc_is_dir_idx(memcard, idx)) {
                logf("[mc] getdir \"%s\" flags=%x -> no dir\n", name.c_str(), flags);
                stat_reply((s32)kMcResNoEntry);
                return 1;
            }
            memcard.enum_dir = mc_canonical_path(memcard, path, idx);
            memcard.enum_pattern = pattern;
            memcard.enum_pos = 0;
            memcard.enum_valid = true;
        }
        struct DirItem { std::string name; bool dot; int idx; };
        std::vector<DirItem> items;
        items.push_back(DirItem{".", true, -2});
        items.push_back(DirItem{"..", true, -2});
        for (int ci : mc_children_of(memcard, memcard.enum_dir)) {
            const MemCardEntry& ce = memcard.entries[(size_t)ci];
            if (ce.attr & kMcAttrHidden) continue;  // mcman hides hidden entries
            items.push_back(DirItem{mc_base_name(ce.path), false, ci});
        }
        u32 count = 0;
        while (maxent > 0 && memcard.enum_pos < items.size()) {
            const DirItem& it = items[memcard.enum_pos++];
            if (!mc_glob_match_ci(memcard.enum_pattern.c_str(), it.name.c_str())) continue;
            u8 rec[64] = {};
            if (it.dot) {
                mc_fill_time(rec + 0);
                mc_fill_time(rec + 8);
                const u16 attr = (u16)kMcDirMode;
                memcpy(rec + 20, &attr, 2);
                memcpy(rec + 32, it.name.c_str(), std::min<size_t>(it.name.size(), 31));
            } else {
                const MemCardEntry& e = memcard.entries[(size_t)it.idx];
                memcpy(rec + 0, e.created, 8);
                memcpy(rec + 8, e.modified, 8);
                const u32 sz = e.is_dir ? 0u : (u32)e.data.size();
                memcpy(rec + 16, &sz, 4);
                const u16 attr = (u16)e.attr;
                memcpy(rec + 20, &attr, 2);
                const std::string nm = it.name.substr(0, 31);
                memcpy(rec + 32, nm.c_str(), nm.size());
            }
            if (table) mc_write_ee(*this, table + count * 64u, rec, 64);
            count++;
            maxent--;
        }
        if (memcard.enum_pos >= items.size()) memcard.enum_valid = false;
        logf("[mc] getdir \"%s\" flags=%x maxent=%d -> %u\n", name.c_str(), flags, maxent, count);
        stat_reply((s32)count);
        return 1;
    }
    case 0x0E: {  // SET_INFO / RENAME
        const u32 port = get_u32(send, send_size, 0);
        const u32 slot = get_u32(send, send_size, 4);
        const u32 flags = get_u32(send, send_size, 8);
        const u32 info_ptr = get_u32(send, send_size, 16);
        const std::string name = mc_string_from_send(send, send_size, 20, 1024);
        const s32 ready = card_ready();
        if (ready || !slot_ok(port, slot)) {
            stat_reply(ready ? ready : (s32)kMcResFailDetect);
            return 1;
        }
        const std::string path = mc_join_path(memcard.cwd, name);
        const int idx = mc_find_entry(memcard, path);
        if (idx < 0) {
            logf("[mc] setinfo \"%s\" flags=%x -> no entry\n", name.c_str(), flags);
            stat_reply((s32)kMcResNoEntry);
            return 1;
        }
        u8 info[64] = {};
        mc_read_ee(*this, info_ptr, info, sizeof(info));
        MemCardEntry& e = memcard.entries[(size_t)idx];
        s32 res = 0;
        if (flags & kMcAttrFile) {  // rename (libmc uses flag 0x10)
            std::string newbase;
            for (u32 i = 32; i < 64 && info[i]; i++) newbase.push_back((char)info[i]);
            if (newbase.empty() || newbase == "." || newbase == ".." ||
                newbase.find('/') != std::string::npos || newbase.find('\\') != std::string::npos) {
                res = (s32)kMcResNoEntry;
            } else {
                const std::string parent = mc_parent_path(e.path);
                const std::string newpath = parent == "/" ? "/" + newbase : parent + "/" + newbase;
                const int other = mc_find_entry(memcard, newpath);
                if (other >= 0 && other != idx) {
                    res = (s32)kMcResNoEntry;
                } else {
                    const std::string oldpath = e.path;
                    e.path = newpath;
                    if (e.is_dir) {
                        for (auto& c : memcard.entries) {
                            if (c.path.size() > oldpath.size() &&
                                mc_lower_ascii(c.path.substr(0, oldpath.size())) == mc_lower_ascii(oldpath) &&
                                c.path[oldpath.size()] == '/') {
                                c.path = newpath + c.path.substr(oldpath.size());
                            }
                        }
                    }
                    memcard_persist();
                }
            }
            logf("[mc] rename \"%s\" -> \"%s\" flags=%x -> %d\n", name.c_str(), newbase.c_str(), flags, res);
        } else {
            if (flags == 0xFEED) {
                u16 attr = 0;
                memcpy(&attr, info + 20, 2);
                e.attr = attr;
                memcpy(e.created, info + 0, 8);
                memcpy(e.modified, info + 8, 8);
            } else {
                if (flags & kMcAttrExecutable) {
                    u16 attr = 0;
                    memcpy(&attr, info + 20, 2);
                    e.attr = (e.attr & ~0x180Fu) | (attr & 0x180Fu);
                }
                if (flags & kMcCreateFile) {
                    u16 attr = 0;
                    memcpy(&attr, info + 20, 2);
                    e.attr = (e.attr & ~0x380Fu) | (attr & 0x380Fu);
                }
                if (flags & kMcAttrReadable) memcpy(e.created, info + 0, 8);
                if (flags & kMcAttrWriteable) memcpy(e.modified, info + 8, 8);
            }
            memcard_persist();
            logf("[mc] setinfo \"%s\" flags=%x -> 0\n", name.c_str(), flags);
        }
        stat_reply(res);
        return 1;
    }
    case 0x0F: {  // DELETE
        const u32 port = get_u32(send, send_size, 0);
        const u32 slot = get_u32(send, send_size, 4);
        const std::string name = mc_string_from_send(send, send_size, 20, 1024);
        const s32 ready = card_ready();
        if (ready || !slot_ok(port, slot)) {
            stat_reply(ready ? ready : (s32)kMcResFailDetect);
            return 1;
        }
        const std::string path = mc_join_path(memcard.cwd, name);
        const int idx = mc_find_entry(memcard, path);
        s32 res = (s32)kMcResNoEntry;
        if (idx >= 0) {
            const MemCardEntry& e = memcard.entries[(size_t)idx];
            if (e.is_dir && !mc_children_of(memcard, e.path).empty()) {
                res = (s32)kMcResNotEmpty;
            } else {
                close_handles_for_id(e.id);
                memcard.entries.erase(memcard.entries.begin() + idx);
                memcard_persist();
                res = 0;
            }
        }
        logf("[mc] delete \"%s\" -> %d\n", name.c_str(), res);
        stat_reply(res);
        return 1;
    }
    case 0x10:    // FORMAT
    case 0x11: {  // UNFORMAT
        const u32 port = get_u32(send, send_size, 4);
        const u32 slot = get_u32(send, send_size, 8);
        memcard_ensure_loaded();
        s32 res = (s32)kMcResFailDetect;
        if (slot_ok(port, slot)) {
            memcard.entries.clear();
            memcard.handles.clear();
            memcard.cwd = "/";
            memcard.formatted = rpc_number == 0x10;
            memcard.enum_valid = false;
            memcard_persist();
            res = 0;
        }
        logf("[mc] %s port=%u slot=%u -> %d\n", rpc_number == 0x10 ? "format" : "unformat",
             port, slot, res);
        stat_reply(res);
        return 1;
    }
    case 0x12: {  // GET_ENT_SPACE
        const u32 port = get_u32(send, send_size, 0);
        const u32 slot = get_u32(send, send_size, 4);
        const std::string name = mc_string_from_send(send, send_size, 20, 1024);
        const s32 ready = card_ready();
        if (ready || !slot_ok(port, slot)) {
            stat_reply(ready ? ready : (s32)kMcResFailDetect);
            return 1;
        }
        const std::string path = mc_join_path(memcard.cwd, name);
        const int idx = mc_find_entry(memcard, path);
        s32 res = (s32)kMcResNoEntry;
        if (mc_is_dir_idx(memcard, idx)) {
            const std::string dir = mc_canonical_path(memcard, path, idx);
            const int used = (int)mc_children_of(memcard, dir).size() + 2;
            res = std::max(0, 256 - used);
        }
        logf("[mc] getentspace \"%s\" -> %d\n", name.c_str(), res);
        stat_reply(res);
        return 1;
    }
    case 0x14: {  // CHANGE_PRIORITY
        stat_reply(0);
        return 1;
    }
    case 0x33: {  // CHECK_BLOCK
        stat_reply(0);
        return 1;
    }
    default:
        logf("[mc] unhandled rpc=%u send=%u -> denied\n", rpc_number, send_size);
        stat_reply((s32)kMcResDeniedPermit);
        return 1;
    }
}

// ---------------------------------------------------------------------------------------------
// Synthetic SCREAM / 989snd sound driver (silent)
// ---------------------------------------------------------------------------------------------
//
// SID 0x123456 takes sound commands; the replies are framed as { -1, result[n], -1 } and the
// EE library spins until both markers have arrived. SID 0x123457 loads banks and answers with
// the bare bank handle, where 0 is a failure and -1 means "still loading". RPC 0x32 is a
// batch: u32 count, then count x { u16 command, u16 size, data } padded to 4 bytes. Any other
// RPC number is a single command. No sound is produced, so every command returns 0
// (for "play" that means "no voice was started").
u32 System::sif_scream_rpc(u32 sid, u32 rpc_number, const u8* send, u32 send_size,
                           std::vector<u8>& reply) {
    if (sid == 0x00123457u) {
        logf("[snd] load bank cmd=%02x size=%u\n", rpc_number, send_size);
        put_u32(reply, 0x00100000u + ++sif.snd_banks * 0x10u);  // opaque handle
        return 1;
    }
    u32 count = 1;
    if (sid == 0x00123456u && rpc_number == 0x32u) {
        count = std::min<u32>(get_u32(send, send_size, 0), 0x100u);  // EE queue limit
        u32 off = 4;
        for (u32 i = 0; i < count && off + 4 <= send_size; i++) {
            const u32 head = get_u32(send, send_size, off);
            const u32 size = head >> 16;
            logf("[snd] batch cmd=%02x size=%u arg0=%08x\n", head & 0xFFFFu, size,
                 size >= 4 ? get_u32(send, send_size, off + 4) : 0);
            off += align_up(4 + size, 4);
        }
    } else {
        logf("[snd] sid=%08x cmd=%02x size=%u\n", sid, rpc_number, send_size);
    }
    put_u32(reply, 0xFFFFFFFFu);
    for (u32 i = 0; i < count; i++) put_u32(reply, 0);
    put_u32(reply, 0xFFFFFFFFu);
    return 1;
}

// SOUNDSYS.IRX (SID 0x1234): besides sound banks it forwards libsd calls for the movie player.
// The player keeps a PCM ring in IOP memory filled just ahead of the SPU2 read position, so the
// position has to advance at 48 kHz stereo for a movie to make progress.
//   400 allocate ring {size, zero_size, ...} -> {ring, zeros}
//   402 sceSdBlockTrans {channel, mode, address, size, start}
//   404 sceSdBlockTransStatus -> current IOP address
u32 System::sif_soundsys_rpc(u32 rpc_number, const u8* send, u32 send_size, std::vector<u8>& reply) {
    constexpr u32 kRing = 0x00160000u;       // opaque to the EE, only compared and used as DMA target
    constexpr u32 kModeStop = 2u, kModeMask = 3u, kModeLoop = 0x10u;
    constexpr u64 kBytesPerVblank = 3203u;   // 48000 Hz * 4 bytes / 59.94 Hz
    auto& sd = sif.sd_block;
    switch (rpc_number) {
        case 2:  // initialise; the module then connects to the game's status server
            soundsys_reset();
            sif.snd.state = 1;
            sif.snd.retry = 0;
            break;
        case 11: soundsys_commands(send, send_size); break;
        case 400:
            put_u32(reply, kRing);
            put_u32(reply, kRing + align_up(get_u32(send, send_size, 0), 64));
            break;
        case 402: {
            const u32 ch = get_u32(send, send_size, 0) & 1u;
            const u32 mode = get_u32(send, send_size, 4);
            const u32 addr = get_u32(send, send_size, 8);
            const u32 size = get_u32(send, send_size, 12);
            const u32 start = get_u32(send, send_size, 16);
            if ((mode & kModeMask) == kModeStop && !(mode & kModeLoop)) {
                sd.playing = false;
                audio::sd_block_trans((int)ch, (u16)mode, sif.iop_ram.data(), Sif::kIopRamMask, 0, 0, 0);
            } else {
                sd.base = addr;
                sd.size = size;
                sd.start = (mode & kModeMask) == 3u && start >= sd.base ? start - sd.base : 0;
                sd.since = counter;
                sd.playing = sd.size != 0;
                audio::sd_block_trans((int)ch, (u16)mode, sif.iop_ram.data(), Sif::kIopRamMask,
                                      sd.base, sd.size, start);
            }
            put_u32(reply, 0);
            break;
        }
        case 404: {
            const u32 ch = get_u32(send, send_size, 0) & 1u;
            u32 status = audio::sd_block_trans_status((int)ch);
            if (status) {
                put_u32(reply, status & 0x00FFFFFFu);
            } else {
                u32 pos = 0;
                if (sd.playing)
                    pos = (u32)((sd.start + (counter - sd.since) * kBytesPerVblank / vblank_period) % sd.size) & ~63u;
                put_u32(reply, sd.base + pos);
            }
            break;
        }
        default: break;  // zero-filled reply
    }
    while (reply.size() < 16) put_u32(reply, 0);
    return 1;
}

// SOUNDSYS.IRX command packets and the tables it mirrors into the game. Only the cutscene
// stream is modelled: the game does not start a cutscene until its audio channel reports
// that enough data is buffered. No sound is produced.
namespace {
constexpr u32 kVoiceSize = 0x14, kChannelSize = 0x6c, kSlotSize = 0x28;
constexpr u32 kVoiceCount = 48, kChannelCount = 19, kSlotCount = 4;
constexpr u32 kStreamId = 0x1f40;             // fixed channel id of the cutscene stream
constexpr u32 kStreamRing = 0xea600;          // IOP ring, read from disc in halves
constexpr u32 kSpuRing = 0x7d00;
constexpr u8 kChanFree = 0x01, kChanStream = 0x04, kChanLoading = 0x20;
constexpr u8 kSlotFree = 0x01, kSlotLoading = 0x10;

void tab16(std::vector<u8>& t, u32 o, u32 v) { t[o] = (u8)v; t[o + 1] = (u8)(v >> 8); }
void tab32(std::vector<u8>& t, u32 o, u32 v) { tab16(t, o, v); tab16(t, o + 2, v >> 16); }
u32 tabget16(const std::vector<u8>& t, u32 o) { return t[o] | (t[o + 1] << 8); }

void reset_voice(std::vector<u8>& t, u32 i) {
    const u32 o = i * kVoiceSize;
    std::fill_n(t.begin() + o, kVoiceSize, (u8)0);
    tab16(t, o + 0x00, 0xffff);
    tab16(t, o + 0x02, 0xffff);
    tab16(t, o + 0x0e, 0xffff);
}
void reset_channel(std::vector<u8>& t, u32 i) {
    const u32 o = Sif::SoundSys::kChannels + i * kChannelSize;
    std::fill_n(t.begin() + o, kChannelSize, (u8)0);
    tab32(t, o, 0x00180000u + i * 0xc800u);
    tab16(t, o + 0x10, 0xffff);
    tab16(t, o + 0x12, 0xffff);
    t[o + 0x62] = kChanFree;
}
void reset_slot(std::vector<u8>& t, u32 i) {
    const u32 o = Sif::SoundSys::kSlots + i * kSlotSize;
    std::fill_n(t.begin() + o, kSlotSize, (u8)0);
    tab32(t, o, 0x5010u + i * kSpuRing);
    tab32(t, o + 0x20, 0x5010u + i * kSpuRing);
    tab16(t, o + 0x14, 0xffff);
    t[o + 0x25] = kSlotFree;
}
// Command length in words including the opcode, 0 if the module does not know it.
u32 soundsys_command_words(u32 op) {
    switch (op) {
        case 10: case 401: return 1;
        case 8: case 13: case 21: case 103: case 104: case 203: case 204: case 208: case 501: return 2;
        case 9: return 3;
        case 601: return 4;
        case 15: case 102: case 120: case 202: return 5;
        case 14: return 7;
        case 101: case 201: return 8;
        case 205: return 10;
        case 600: return 18;
        case 100: case 200: return 19;
        case 105: case 206: return 20;
        case 207: return 21;
        default: return 0;
    }
}
}  // namespace

// Size of a file in one of the IOP packs, 0 if none has it.
u32 System::iop_pack_file_size(const std::string& path) {
    std::string name = path;
    for (char& c : name) c = c == '/' ? '\\' : (char)std::tolower((unsigned char)c);
    name.erase(0, std::min(name.find_first_not_of('\\'), name.size()));
    if (!file_range_loader) return 0;
    for (const std::string& pack : sif.iop_packs) {
        std::vector<u8> head;
        if (!file_range_loader(pack, 0, 0x10000u, head)) continue;
        for (const PfsPackEntry& e : pfs_pack_index(head))
            if (e.name == name) return e.size;
    }
    return 0;
}

void System::soundsys_reset() {
    auto& snd = sif.snd;
    snd = {};
    snd.table.assign(Sif::SoundSys::kTableSize, 0);
    for (u32 i = 0; i < kVoiceCount; i++) reset_voice(snd.table, i);
    for (u32 i = 0; i < kChannelCount; i++) reset_channel(snd.table, i);
    for (u32 i = 0; i < kSlotCount; i++) reset_slot(snd.table, i);
    tab32(snd.table, 0xc68, 0x00020000u);  // free IOP memory
}

void System::soundsys_stop_stream() {
    auto& t = sif.snd.table;
    for (u32 i = 0; i < kVoiceCount; i++)
        if (tabget16(t, i * kVoiceSize) == kStreamId) reset_voice(t, i);
    for (u32 i = 0; i < kSlotCount; i++)
        if (tabget16(t, Sif::SoundSys::kSlots + i * kSlotSize + 0x16) == kStreamId) reset_slot(t, i);
    if (tabget16(t, Sif::SoundSys::kChannels + 0x60) == kStreamId) reset_channel(t, 0);
    sif.snd.playing = false;
    sif.snd.load_wait = 0;
}

void System::soundsys_commands(const u8* send, u32 send_size) {
    auto& snd = sif.snd;
    if (snd.table.empty()) soundsys_reset();
    auto& t = snd.table;
    constexpr u32 ch = Sif::SoundSys::kChannels;
    const u32 count = get_u32(send, send_size, 0);
    u32 pos = 4;
    for (u32 n = 0; n < count && pos + 4 <= send_size; n++) {
        const u32 op = get_u32(send, send_size, pos);
        const u32 words = soundsys_command_words(op);
        const u32 a = get_u32(send, send_size, pos + 4);
        if (op == 401 || op == 120) {
            // Movie channels released / channel layout: nothing to track.
        } else if (op == 600) {  // open cutscene stream: handle, name[64]
            std::string name;
            for (u32 i = 0; i < 64 && pos + 8 + i < send_size && send[pos + 8 + i]; i++)
                name.push_back((char)send[pos + 8 + i]);
            const u32 size = iop_pack_file_size(name);
            logf("[snd] cutscene stream \"%s\": %u bytes%s\n", name.c_str(), size,
                 size ? "" : " (not found)");
            if (size > 16 && t[ch + 0x62] == kChanFree) {
                const u32 body = size - 16;
                snd.stream_bytes = size;
                snd.load_wait = 6;
                tab32(t, ch + 0x04, std::min(size, kStreamRing / 2));
                tab32(t, ch + 0x08, size);
                tab32(t, ch + 0x0c, kStreamRing);
                for (u32 i = 0; i < name.size(); i++) t[ch + 0x20 + i] = (u8)name[i];
                tab16(t, ch + 0x60, kStreamId);
                t[ch + 0x62] = kChanStream | kChanLoading;
                t[ch + 0x63] = 3;
                tab32(t, ch + 0x64, body / 32000 * 32000 + 16);
                tab32(t, ch + 0x68, body % 32000 / 2);
            }
        } else if (op == 601) {  // prepare the two voices: handle, pitch, volume
            u32 slot[2], voice[2], ns = 0, nv = 0;
            for (u32 i = 0; i < kSlotCount && ns < 2; i++)
                if (t[Sif::SoundSys::kSlots + i * kSlotSize + 0x25] == kSlotFree) slot[ns++] = i;
            for (u32 i = 0; i < kVoiceCount && nv < 2; i++) {
                const u32 v = (0x2d + i) % kVoiceCount;
                if (t[v * kVoiceSize + 0x10] == 0) voice[nv++] = v;
            }
            if (tabget16(t, ch + 0x60) == kStreamId && ns == 2 && nv == 2) {
                const u32 pitch = get_u32(send, send_size, pos + 8);
                const u32 volume = get_u32(send, send_size, pos + 12);
                for (u32 i = 0; i < 2; i++) {
                    const u32 s = Sif::SoundSys::kSlots + slot[i] * kSlotSize, v = voice[i] * kVoiceSize;
                    tab32(t, s + 0x08, i ? 16000 : 16);
                    tab32(t, s + 0x0c, snd.stream_bytes);
                    tab32(t, s + 0x10, kSpuRing);
                    tab16(t, s + 0x14, 0);
                    tab16(t, s + 0x16, kStreamId);
                    t[s + 0x24] = (u8)voice[i];
                    t[s + 0x25] = 0x44 | kSlotLoading;
                    tab16(t, v + 0x00, kStreamId);
                    tab16(t, v + 0x02, a);
                    tab16(t, v + 0x04, i ? 0 : volume);
                    tab16(t, v + 0x06, i ? volume : 0);
                    tab16(t, v + 0x08, pitch);
                    tab16(t, v + 0x0e, slot[i]);
                    t[v + 0x10] = 5;
                    t[v + 0x11] = 1;
                    tab16(t, ch + 0x10 + i * 2, slot[i]);
                }
                snd.load_wait = 2;
                // Two interleaved mono ADPCM channels, 28 samples per 16-byte block.
                const u64 samples = (u64)(snd.stream_bytes - 16) / 32 * 28;
                snd.play_length = samples * 4096 * 60 / (48000ull * std::max(pitch, 1u)) + 1;
            }
        } else if (op == 208) {  // key on
            for (u32 i = 0; i < kVoiceCount; i++) {
                const u32 v = i * kVoiceSize;
                if (tabget16(t, v + 0x02) != (a & 0xffff) || tabget16(t, v) != kStreamId) continue;
                t[v + 0x10] = (t[v + 0x10] & ~1u) | 2;
                if (!snd.playing) snd.play_vblanks = 0;
                snd.playing = true;
            }
        } else if (op == 21 || op == 104 || op == 204) {  // stop channel by id
            if ((a & 0xffff) == kStreamId) soundsys_stop_stream();
        } else {
            logf("[snd] command %u ignored (arg %08x)\n", op, a);
        }
        if (!words) break;
        pos += words * 4;
    }
    snd.send_table = true;
}

void System::soundsys_vblank() {
    auto& snd = sif.snd;
    if (snd.table.empty()) return;
    auto& t = snd.table;
    constexpr u32 ch = Sif::SoundSys::kChannels;
    if (snd.load_wait > 0 && --snd.load_wait == 0) {
        t[ch + 0x62] &= (u8)~kChanLoading;
        for (u32 i = 0; i < kSlotCount; i++) {
            const u32 s = Sif::SoundSys::kSlots + i * kSlotSize;
            if (tabget16(t, s + 0x16) != kStreamId) continue;
            t[s + 0x25] &= (u8)~kSlotLoading;
            tab32(t, s + 0x18, kSpuRing);
        }
    }
    if (snd.playing) {
        if (++snd.play_vblanks >= snd.play_length) {
            soundsys_stop_stream();
        } else {
            const u64 played = (u64)snd.stream_bytes * snd.play_vblanks / snd.play_length;
            tab32(t, ch + 0x04, (u32)std::min<u64>(snd.stream_bytes, played + kStreamRing / 2));
        }
    }
    // Delivered from here and not from the RPC itself: the game clears its "answer received"
    // flag only after the send returns.
    if (snd.send_table && snd.state == 3) {
        snd.send_table = false;
        sif_iop_send_ee_call(kSoundClient, snd.sd, snd.buf, 10u, t, 1);
    }
}

// ---------------------------------------------------------------------------------------------
// Synthetic DARE_RE.IRX (SID 0x12345678: Ubisoft DI image loader + UbiSound driver)
// ---------------------------------------------------------------------------------------------
//
// DARE is a single IOP module that registers SID 0x12345678. Its EE client library talks:
//   RPC 0 (low):  sound init handshake ("M9.2.9" version string), replies iRet=1 in 64 bytes
//   RPC 0x8001xxxx: system helpers (thread stack, critical sections, async request queue)
//   RPC 0x8002xxxx: DI archive loader (image open/search/read/poll/cancel)
//   RPC 0x8004xxxx: UbiSound / SPU streaming commands
//
// DI archive ("DI Imager Header"): the .IMG starts with a 0x800-byte sector holding a
// header whose dwords are {magic 0x434d6c64, header_end_file_offset, entries_begin,
// entries_end, strings_off, ..., hash_off}. Everything after file offset 0x800 up to
// header_end is the header buffer; the driver subtracts 0x800 from the fields to get
// offsets inside that buffer. Entries are 0x30 bytes:
//   +0x00 name offset (into strings buffer)   +0x04 next sibling index
//   +0x08 parent index                        +0x0c first child index
//   +0x10 flag   +0x14 type   +0x18 zipped size   +0x1c unzipped size
//   +0x20 file data offset (from start of the .IMG file)
// Entry 0 is the root sentinel; paths are derived by walking parent links (e.g.
// "PAL\LE\LANG_AR.FBZ"). diSearchFile returns handle 0x400|entry_index; RPC 0x10 takes
// {handle, EE dest, offset within file data, size, flags} and reads from the archive.

namespace {
std::string dare_norm_key(const std::string& in) {
    std::string p = in;
    for (char& c : p) if (c == '/') c = '\\';
    const size_t colon = p.find(':');
    if (colon != std::string::npos && colon < 16) p.erase(0, colon + 1);
    const size_t semi = p.find(';');
    if (semi != std::string::npos) p.resize(semi);
    std::string out;
    bool sep = false;
    for (char c : p) {
        if (c == '\\') {
            if (!out.empty()) sep = true;
            continue;
        }
        if (sep) { out.push_back('\\'); sep = false; }
        out.push_back((char)std::toupper((unsigned char)c));
    }
    while (!out.empty() && (out.back() == ' ' || out.back() == '.')) out.pop_back();
    return out;
}

std::string dare_disc_path(const std::string& in) {
    std::string p = in;
    const size_t colon = p.find(':');
    if (colon != std::string::npos && colon < 16) p.erase(0, colon + 1);
    const size_t semi = p.find(';');
    if (semi != std::string::npos) p.resize(semi);
    while (!p.empty() && (p.front() == '\\' || p.front() == '/')) p.erase(p.begin());
    while (!p.empty() && (p.back() == ' ' || p.back() == '.' || p.back() == '\\' || p.back() == '/'))
        p.pop_back();
    return p;
}

std::string dare_read_cstr(const u8* send, u32 send_size, u32 off, u32 max_len) {
    std::string out;
    if (!send || off >= send_size) return out;
    const u32 end = std::min<u32>(send_size, off + max_len);
    for (u32 i = off; i < end && send[i]; i++) out.push_back((char)send[i]);
    return out;
}
}  // namespace

bool System::dare_read_range(const std::string& path, u64 offset, u64 size, std::vector<u8>& out) {
    out.clear();
    if (file_range_loader) return file_range_loader(path, offset, size, out);
    if (!file_loader) return false;
    std::vector<u8> whole;
    if (!file_loader(path, whole)) return false;
    if (offset >= whole.size()) return true;
    const size_t avail = whole.size() - (size_t)offset;
    const size_t n = (size_t)std::min<u64>(size, (u64)avail);
    out.assign(whole.begin() + (size_t)offset, whole.begin() + (size_t)offset + n);
    return true;
}

bool System::dare_load_image(const std::string& raw_path) {
    auto& d = sif.dare;
    d = Sif::DareState{};
    if (!file_range_loader && !file_loader) {
        logf("[dare] no file loader available\n");
        return false;
    }
    const std::string disc = dare_disc_path(raw_path);
    std::vector<u8> head;
    if (disc.empty() || !dare_read_range(disc, 0, 0x800, head) || head.size() < 0x30) {
        logf("[dare] open image \"%s\" FAILED\n", disc.c_str());
        return false;
    }
    auto rd = [](const std::vector<u8>& v, size_t o) -> u32 {
        if (o + 4 > v.size()) return 0;
        return (u32)v[o] | ((u32)v[o + 1] << 8) | ((u32)v[o + 2] << 16) | ((u32)v[o + 3] << 24);
    };
    // The first dword is an archive magic/checksum that differs between .IMG files
    // (SCM_P.IMG = 0x434d6c64, SCLM_P.IMG = 0x357a58e4, SC_P.IMG = 0x59d3b006); the header
    // layout below is otherwise identical, so only the layout is validated.
    const u32 magic = rd(head, 0);
    const u32 header_end = rd(head, 4);
    if (header_end < 0x800u || header_end > 0x1000000u) {
        logf("[dare] open image \"%s\": bad header size %08x\n", disc.c_str(), header_end);
        return false;
    }
    std::vector<u8> hdr;
    if (!dare_read_range(disc, 0x800, header_end - 0x800u, hdr) ||
        hdr.size() < header_end - 0x800u) {
        logf("[dare] open image \"%s\": header read failed\n", disc.c_str());
        return false;
    }
    // The driver keeps file offsets in the header sector and subtracts the sector size
    // (0x800) when addressing its header buffer.
    auto field = [](u32 file_off) -> u32 { return file_off >= 0x800u ? file_off - 0x800u : 0u; };
    const u32 entries_begin = field(rd(head, 8));
    const u32 entries_end = field(rd(head, 12));
    const u32 strings_off = field(rd(head, 16));
    if (entries_end <= entries_begin || entries_end > hdr.size() ||
        (entries_end - entries_begin) % 0x30u != 0 || strings_off >= hdr.size()) {
        logf("[dare] open image \"%s\": bad header layout (entries %x..%x, strings %x, hdr %zu)\n",
             disc.c_str(), entries_begin, entries_end, strings_off, hdr.size());
        return false;
    }
    const u32 count = (entries_end - entries_begin) / 0x30u;
    if (count > 0x4000u) {
        logf("[dare] open image \"%s\": too many entries (%u)\n", disc.c_str(), count);
        return false;
    }
    struct RawEntry {
        std::string name;
        u32 parent = 0, flag = 0, type = 0, zipped = 0, unzipped = 0, offset = 0;
    };
    std::vector<RawEntry> raw(count);
    for (u32 i = 0; i < count; i++) {
        const u8* e = hdr.data() + entries_begin + (size_t)i * 0x30u;
        auto rde = [e](u32 o) -> u32 {
            return (u32)e[o] | ((u32)e[o + 1] << 8) | ((u32)e[o + 2] << 16) | ((u32)e[o + 3] << 24);
        };
        const u32 name_off = rde(0);
        raw[i].parent = rde(8);
        raw[i].flag = rde(16);
        raw[i].type = rde(20);
        raw[i].zipped = rde(24);
        raw[i].unzipped = rde(28);
        raw[i].offset = rde(32);
        const size_t p = (size_t)strings_off + name_off;
        if (p < hdr.size()) {
            size_t e2 = p;
            while (e2 < hdr.size() && hdr[e2]) e2++;
            raw[i].name.assign((const char*)hdr.data() + p, e2 - p);
        }
    }
    d.entries.resize(count);
    for (u32 i = 0; i < count; i++) {
        std::vector<std::string> parts;
        u32 cur = i;
        for (int guard = 0; cur != 0 && cur < count && guard < 64; guard++) {
            if (!raw[cur].name.empty()) parts.push_back(raw[cur].name);
            const u32 par = raw[cur].parent;
            if (par == cur) break;
            cur = par;
        }
        std::string full;
        for (size_t k = parts.size(); k-- > 0;) {
            if (!full.empty()) full.push_back('\\');
            full += parts[k];
        }
        auto& e = d.entries[i];
        e.path = dare_norm_key(full);
        e.flag = raw[i].flag;
        e.type = raw[i].type;
        e.zipped = raw[i].zipped;
        e.unzipped = raw[i].unzipped;
        e.offset = raw[i].offset;
        e.handle = 0x400u + i;
    }
    d.loaded = true;
    d.image_path = disc;
    d.image_handle = 3;  // synthetic IOP file fd returned by diGetImageFileHandle()
    logf("[dare] image \"%s\" loaded: magic %08x, %u entries, header %u bytes, data base %06x\n",
         disc.c_str(), magic, count, header_end - 0x800u, rd(head, 0x14));
    return true;
}

// ---------------------------------------------------------------------------------------------
// Universal Sony SDRDRV (libsd RPC, SID 0x80000701) backed by software SPU2
// ---------------------------------------------------------------------------------------------
u32 System::sif_sdr_rpc(u32 rpc_number, const u8* send, u32 send_size, std::vector<u8>& reply) {
    reply.clear();
    if (sif.iop_ram.size() != Sif::kIopRamSize) sif.iop_ram.assign(Sif::kIopRamSize, 0);
    // SDRDRV RPC layout: w[0] is internal client header, arguments start at w[1] (offset 4).
    auto arg = [&](u32 idx) -> u32 { return get_u32(send, send_size, idx * 4u); };
    const u32 fn = rpc_number & 0xFFF0u;
    u32 ret = 0;
    switch (fn) {
    case 0x8000:  // rSdInit(flag)
        audio::sd_init((int)arg(1));
        break;
    case 0x8010:  // rSdSetParam(entry, value)
        audio::sd_set_param((u16)arg(1), (u16)arg(2));
        break;
    case 0x8020:  // rSdGetParam(entry)
        ret = audio::sd_get_param((u16)arg(1));
        break;
    case 0x8030:  // rSdSetSwitch(entry, value)
        audio::sd_set_switch((u16)arg(1), arg(2));
        break;
    case 0x8040:  // rSdGetSwitch(entry)
        ret = audio::sd_get_switch((u16)arg(1));
        break;
    case 0x8050:  // rSdSetAddr(entry, value)
        audio::sd_set_addr((u16)arg(1), arg(2));
        break;
    case 0x8060:  // rSdGetAddr(entry)
        ret = audio::sd_get_addr((u16)arg(1));
        break;
    case 0x8070:  // rSdSetCoreAttr(entry, value)
        audio::sd_set_core_attr((u16)arg(1), (u16)arg(2));
        break;
    case 0x8080:  // rSdGetCoreAttr(entry)
        ret = audio::sd_get_core_attr((u16)arg(1));
        break;
    case 0x80B0:  // rSdProcBatch(batch_iop_addr, rets_ee_addr, num)
    case 0x80C0: {
        const u32 batch_addr = arg(1);
        const u32 rets_ee = arg(2);
        const u32 num = std::min<u32>(arg(3), 1024u);
        std::vector<u8> tmp(num * 8u, 0);
        for (u32 i = 0; i < num * 8u; i++) tmp[i] = sif.iop_ram[(batch_addr + i) & Sif::kIopRamMask];
        std::vector<u32> rets(num, 0);
        ret = audio::sd_proc_batch(tmp.data(), num, sif.iop_ram.data(), Sif::kIopRamMask, rets.data());
        if (rets_ee) {
            for (u32 i = 0; i < num; i++) bus.write32(rets_ee + i * 4u, rets[i]);
        }
        break;
    }
    case 0x80D0: {  // rSdVoiceTrans(ch, mode, iop_addr, spu_addr, size)
        const int ch = (int)(arg(1) & 1u);
        const u16 mode = (u16)arg(2);
        const u32 iop_addr = arg(3);
        const u32 spu_addr = arg(4);
        const u32 sz = arg(5);
        ret = audio::sd_voice_trans(ch, mode, sif.iop_ram.data(), Sif::kIopRamMask, iop_addr, spu_addr, sz);
        break;
    }
    case 0x80E0: {  // rSdBlockTrans(ch, mode, iop_addr, size, start_addr)
        const int ch = (int)(arg(1) & 1u);
        const u16 mode = (u16)arg(2);
        const u32 iop_addr = arg(3);
        const u32 sz = arg(4);
        const u32 start_addr = arg(5);
        ret = (u32)audio::sd_block_trans(ch, mode, sif.iop_ram.data(), Sif::kIopRamMask,
                                         iop_addr, sz, start_addr);
        break;
    }
    case 0x80F0:  // rSdVoiceTransStatus(ch, flag) -> 1 (transfer complete)
        ret = 1u;
        break;
    case 0x8100:  // rSdBlockTransStatus(ch, flag)
        ret = audio::sd_block_trans_status((int)(arg(1) & 1u));
        break;
    default:
        break;
    }
    put_u32(reply, ret);
    return 1;
}

// ---------------------------------------------------------------------------------------------
// DARE_RE.IRX movie player (ssMov*) & SFX/stream voice stack (backed by audio::sd_*)
// ---------------------------------------------------------------------------------------------
namespace {

u16 dare_db_to_linear(s32 db_16_16) {
    // 0 dB (0) -> 0x3FFF; <= -96 dB -> 0.
    if (db_16_16 >= 0) return 0x3FFFu;
    const double db = (double)db_16_16 / 65536.0;
    if (db <= -96.0) return 0u;
    const double lin = std::pow(10.0, db / 20.0) * 16383.0;
    return (u16)std::clamp((int)std::lround(lin), 0, 0x3FFF);
}

void dare_apply_param(Sif::DareVoice& v, const u8* param) {
    if (!param) return;
    auto rd32 = [](const u8* p, u32 o) -> u32 {
        return (u32)p[o] | ((u32)p[o + 1] << 8) | ((u32)p[o + 2] << 16) | ((u32)p[o + 3] << 24);
    };
    const u32 pitch_mul = rd32(param, 0x00);
    const s32 vol_db = (s32)rd32(param, 0x04);
    const u8 pan = param[0x08];
    const u8 direct_lr = param[0x10];
    u16 vl = 0x3FFFu, vr = 0x3FFFu;
    if (direct_lr) {
        vl = (u16)std::min<u32>(rd32(param, 0x14), 0x3FFFu);
        vr = (u16)std::min<u32>(rd32(param, 0x18), 0x3FFFu);
    } else {
        const u16 lin = dare_db_to_linear(vol_db);
        // Pan: 0 = hard left, 64 = center, 127 = hard right (clamp gracefully for 0..255).
        const double pf = (pan <= 127) ? ((double)pan / 127.0) : ((double)pan / 255.0);
        const double gl = std::min(1.0, 2.0 * (1.0 - pf));
        const double gr = std::min(1.0, 2.0 * pf);
        vl = (u16)std::clamp((int)std::lround((double)lin * gl), 0, 0x3FFF);
        vr = (u16)std::clamp((int)std::lround((double)lin * gr), 0, 0x3FFF);
    }
    const u64 p64 = ((u64)pitch_mul * (u64)v.base_pitch) >> 20;  // (16.16 * base) >> 16 >> 4
    const u16 pitch = (u16)std::clamp<u64>(p64 ? p64 : 0x1000u, 1u, 0x3FFFu);
    v.last_pitch = pitch;
    for (u32 ch = 0; ch < v.channels && ch < 2u; ++ch) {
        if (v.hw_voice[ch] < 0) continue;
        const u16 vc = (u16)((v.core & 1) | ((v.hw_voice[ch] & 0x1F) << 1));
        audio::sd_set_param((u16)(0x0200u | vc), v.paused ? 0u : pitch);
        if (v.channels == 2u) {
            audio::sd_set_param((u16)(0x0000u | vc), ch == 0 ? vl : 0u);
            audio::sd_set_param((u16)(0x0100u | vc), ch == 1 ? vr : 0u);
        } else {
            audio::sd_set_param((u16)(0x0000u | vc), vl);
            audio::sd_set_param((u16)(0x0100u | vc), vr);
        }
    }
}

void dare_mark_invalid(Sif::DareState& d, u32 ee_id) {
    if (d.invalid_reset) {
        d.invalid_count = 0;
        d.invalid_reset = false;
    }
    if (d.invalid_count < 24u) {
        d.invalid_ids[d.invalid_count++] = ee_id;
    }
}

}  // namespace

void System::dare_mov_init() {
    auto& m = sif.dare.mov;
    m = Sif::DareMov{};
    m.initialized = true;
    logf("[dare] snd mov init\n");
}

void System::dare_mov_create(u32 size, u32 ring0, u32 ring1, u32 spu_size,
                             u32 spu0, u32 spu1, s16 voice0, s16 voice1) {
    auto& m = sif.dare.mov;
    m.initialized = true;
    m.size = size;
    m.ring[0] = ring0;
    m.ring[1] = ring1;
    m.spu_size = spu_size;
    m.chunk = spu_size >> 1;
    m.spu[0] = spu0;
    m.spu[1] = spu1;
    m.voice[0] = voice0;
    m.voice[1] = voice1;
    m.volume = 0;
    m.state = 0;
    dare_mov_reset();
    logf("[dare] mov create size=%x ring=%x/%x spu_size=%x spu=%x/%x voices=%d/%d\n",
         size, ring0, ring1, spu_size, spu0, spu1, voice0, voice1);
}

void System::dare_mov_destroy() {
    dare_mov_stop(0);
    sif.dare.mov.initialized = false;
}

void System::dare_mov_reset() {
    auto& m = sif.dare.mov;
    m.spu_off = 0;
    m.ring_off = 0;
    m.irq_off = -1;
    m.end = -1;
    m.total_sent = 0;
}

void System::dare_mov_set_end(u32 end) {
    sif.dare.mov.end = (s32)end;
}

void System::dare_mov_start(u32 pitch, u32 volume) {
    auto& m = sif.dare.mov;
    if (!m.initialized || m.state != 0 || !m.chunk || !m.size) return;
    if (sif.iop_ram.size() != Sif::kIopRamSize) sif.iop_ram.assign(Sif::kIopRamSize, 0);
    m.spu_off = 0;
    m.ring_off = 0;
    m.total_sent = 0;
    m.volume = (s32)volume;

    // Upload initial full double-buffer (2 halves = spu_size) from IOP ring into SPU2 RAM
    // with hardware PS-ADPCM loop flags: half 0 starts with 6 then 2, half 1 has 2 ending with 3.
    std::vector<u8> tmp(m.spu_size, 0);
    for (int s = 0; s < 2; ++s) {
        for (u32 i = 0; i < m.spu_size; ++i)
            tmp[i] = sif.iop_ram[(m.ring[s] + (i % m.size)) & Sif::kIopRamMask];
        for (u32 off = 0; off + 16u <= m.chunk; off += 16u)
            tmp[off + 1u] = (off == 0) ? 6u : 2u;
        for (u32 off = m.chunk; off + 16u <= m.spu_size; off += 16u)
            tmp[off + 1u] = (off + 16u == m.spu_size) ? 3u : 2u;
        audio::sd_set_addr((u16)(0x1E00u | (s & 1)), m.spu[s]);
        audio::voice_transfer(s & 1, tmp.data(), m.spu_size);
    }
    m.ring_off = (m.spu_size) % m.size;
    m.total_sent = m.spu_size;
    m.spu_off = 0;
    m.irq_off = (s32)m.chunk;

    const u16 vol = (u16)std::min<u32>(volume, 0x3FFFu);
    for (int s = 0; s < 2; ++s) {
        const u16 vc = (u16)m.voice[s];
        audio::sd_set_param((u16)(0x0200u | vc), (u16)(pitch & 0x3FFFu));
        audio::sd_set_addr((u16)(0x2000u | vc), m.spu[s]);
        audio::sd_set_param((u16)(0x0000u | vc), s == 0 ? vol : 0u);
        audio::sd_set_param((u16)(0x0100u | vc), s == 1 ? vol : 0u);
        audio::sd_set_param((u16)(0x0300u | vc), 0x000Fu);
        audio::sd_set_param((u16)(0x0400u | vc), 0x1FC0u);
    }
    const int c0 = m.voice[0] & 1;
    audio::sd_set_addr((u16)(0x1F00u | c0), m.spu[0] + (u32)m.irq_off);
    audio::sd_set_core_attr((u16)(0x0004u | c0), 1u);  // IRQ enable

    u32 kon[2] = {};
    for (int s = 0; s < 2; ++s) {
        const int c = m.voice[s] & 1;
        const int v = (m.voice[s] >> 1) & 0x1F;
        if (v < 24) kon[c] |= 1u << v;
    }
    for (int c = 0; c < 2; ++c)
        if (kon[c]) audio::sd_set_switch((u16)(0x1500u | c), kon[c]);
    m.state = 1;
    m.kicks++;
}

void System::dare_mov_stop(u32 arg) {
    (void)arg;
    auto& m = sif.dare.mov;
    if (!m.initialized) return;
    const int c0 = m.voice[0] & 1;
    audio::sd_set_core_attr((u16)(0x0004u | c0), 0u);
    u32 koff[2] = {};
    for (int s = 0; s < 2; ++s) {
        const int c = m.voice[s] & 1;
        const int v = (m.voice[s] >> 1) & 0x1F;
        if (v < 24) koff[c] |= 1u << v;
    }
    for (int c = 0; c < 2; ++c)
        if (koff[c]) audio::sd_set_switch((u16)(0x1600u | c), koff[c]);
    m.state = 0;
}

void System::dare_mov_on_spu_irq(int core) {
    auto& m = sif.dare.mov;
    audio::sd_set_core_attr((u16)(0x0004u | (core & 1)), 0u);
    if (!m.initialized || m.state != 1 || !m.chunk || !m.size) return;
    if ((m.voice[0] & 1) != core) return;
    m.irqs++;

    const bool hit_end = (m.end >= 0 && m.ring_off <= (u32)m.end && (m.ring_off + m.chunk) >= (u32)m.end);
    std::vector<u8> tmp(m.chunk, 0);
    for (int s = 0; s < 2; ++s) {
        for (u32 i = 0; i < m.chunk; ++i)
            tmp[i] = sif.iop_ram[(m.ring[s] + ((m.ring_off + i) % m.size)) & Sif::kIopRamMask];
        if (hit_end) {
            for (u32 off = 0; off + 32u <= m.chunk; off += 16u) tmp[off + 1u] = 0u;
            if (m.chunk >= 32u) tmp[m.chunk - 31u] = 1u;
            if (m.chunk >= 16u) {
                std::memset(tmp.data() + m.chunk - 16u, 0, 16u);
                tmp[m.chunk - 15u] = 7u;
            }
        } else if (m.spu_off == 0) {
            for (u32 off = 0; off + 16u <= m.chunk; off += 16u)
                tmp[off + 1u] = (off == 0) ? 6u : 2u;
        } else {
            for (u32 off = 0; off + 16u <= m.chunk; off += 16u)
                tmp[off + 1u] = (off + 16u == m.chunk) ? 3u : 2u;
        }
        audio::sd_set_addr((u16)(0x1E00u | (s & 1)), m.spu[s] + m.spu_off);
        audio::voice_transfer(s & 1, tmp.data(), m.chunk);
    }
    m.ring_off = (m.ring_off + m.chunk) % m.size;
    m.total_sent += m.chunk;
    m.spu_off = (m.spu_off == 0) ? m.chunk : 0u;
    if (hit_end) {
        m.end = -1;
        m.state = 0;
        return;
    }
    m.irq_off = (m.spu_off == 0) ? (s32)m.chunk : 0;
    audio::sd_set_addr((u16)(0x1F00u | core), m.spu[0] + (u32)m.irq_off);
    audio::sd_set_core_attr((u16)(0x0004u | core), 1u);
}

void System::dare_exec_stack(const u8* send, u32 send_size) {
    if (!send || send_size < 4u) return;
    auto& d = sif.dare;
    auto rd32 = [&](u32 off) -> u32 { return get_u32(send, send_size, off); };
    auto find_voice = [&](u32 ee_id) -> Sif::DareVoice* {
        for (auto& v : d.voices)
            if (v.used && v.ee_id == ee_id) return &v;
        return nullptr;
    };
    auto hw_voice_used = [&](int core, int hv) -> bool {
        if (d.mov.initialized && d.mov.state != 0) {
            for (int s = 0; s < 2; ++s)
                if ((d.mov.voice[s] & 1) == core && ((d.mov.voice[s] >> 1) & 0x1F) == hv) return true;
        }
        for (const auto& v : d.voices) {
            if (!v.used || v.core != core) continue;
            for (u32 c = 0; c < v.channels && c < 2u; ++c)
                if (v.hw_voice[c] == hv) return true;
        }
        return false;
    };
    auto release_voice = [&](Sif::DareVoice& v, bool mark_invalid) {
        u32 koff = 0;
        for (u32 c = 0; c < v.channels && c < 2u; ++c)
            if (v.hw_voice[c] >= 0) koff |= 1u << v.hw_voice[c];
        if (koff) audio::sd_set_switch((u16)(0x1600u | (v.core & 1)), koff);
        const u32 id = v.ee_id;
        v = Sif::DareVoice{};
        if (mark_invalid) dare_mark_invalid(d, id);
    };

    u32 pos = 0;
    while (pos + 4u <= send_size) {
        const u32 cmd = rd32(pos);
        pos += 4u;
        if (cmd == 0u) break;
        switch (cmd) {
        case 1u: {  // SND_fn_vExecRequestPlay (0x3c bytes)
            if (pos + 0x3cu > send_size) return;
            const u32 ee_id = rd32(pos + 0x00);
            const u32 flags = rd32(pos + 0x04);
            const u32 base_pitch = rd32(pos + 0x0c);
            const u32 channels = std::clamp<u32>(rd32(pos + 0x10), 1u, 2u);
            const u32 sample_count = rd32(pos + 0x14);
            const u32 spu_size = rd32(pos + 0x18);
            const u32 spu_addr = rd32(pos + 0x1c);
            const u8* param = send + pos + 0x20;
            pos += 0x3cu;

            // Find free slot and free SPU2 hardware voices on one core.
            Sif::DareVoice* slot = nullptr;
            for (auto& v : d.voices) if (!v.used) { slot = &v; break; }
            int chosen_core = -1, hv[2] = {-1, -1};
            if (slot) {
                for (int core = 0; core < 2 && chosen_core < 0; ++core) {
                    int found = 0;
                    for (int h = 0; h < 24 && found < (int)channels; ++h) {
                        if (!hw_voice_used(core, h)) hv[found++] = h;
                    }
                    if (found == (int)channels) chosen_core = core;
                }
            }
            if (!slot || chosen_core < 0) {
                dare_mark_invalid(d, ee_id);
                break;
            }
            *slot = Sif::DareVoice{};
            slot->used = true;
            slot->ee_id = ee_id;
            slot->flags = flags;
            slot->base_pitch = base_pitch ? base_pitch : 0x10000u;
            slot->channels = channels;
            slot->sample_count = sample_count;
            slot->spu_size = spu_size;
            slot->spu_addr = spu_addr;
            slot->core = chosen_core;
            slot->hw_voice[0] = hv[0];
            slot->hw_voice[1] = (channels == 2u) ? hv[1] : -1;

            dare_apply_param(*slot, param);
            u32 kon = 0;
            for (u32 c = 0; c < channels; ++c) {
                const u16 vc = (u16)((chosen_core & 1) | ((hv[c] & 0x1F) << 1));
                const u32 addr = spu_addr + c * (spu_size >> 1);
                audio::sd_set_addr((u16)(0x2000u | vc), addr);
                audio::sd_set_param((u16)(0x0300u | vc), 0x000Fu);
                audio::sd_set_param((u16)(0x0400u | vc), 0x1FC0u);
                kon |= 1u << hv[c];
            }
            audio::sd_set_switch((u16)(0x1500u | (chosen_core & 1)), kon);
            if (d.misc_logs < 48) {
                d.misc_logs++;
                logf("[dare] play ee_id=%08x spu=%06x size=%x ch=%u pitch=%x core=%d v=%d/%d\n",
                     ee_id, spu_addr, spu_size, channels, base_pitch, chosen_core, hv[0], hv[1]);
            }
            break;
        }
        case 2u: {  // SND_fn_vExecRequestSetParam (0x20 bytes)
            if (pos + 0x20u > send_size) return;
            const u32 ee_id = rd32(pos);
            const u8* param = send + pos + 4u;
            pos += 0x20u;
            if (auto* v = find_voice(ee_id)) {
                if (!v->paused && !audio::voice_active(v->core, v->hw_voice[0]))
                    release_voice(*v, true);
                else
                    dare_apply_param(*v, param);
            }
            break;
        }
        case 3u: {  // SND_fn_vExecRequestTestIsPlaying (4 bytes)
            if (pos + 4u > send_size) return;
            const u32 ee_id = rd32(pos);
            pos += 4u;
            if (auto* v = find_voice(ee_id)) {
                if (!v->paused && !audio::voice_active(v->core, v->hw_voice[0]))
                    release_voice(*v, true);
            }
            break;
        }
        case 4u: {  // SND_fn_vExecRequestStop (4 bytes)
            if (pos + 4u > send_size) return;
            const u32 ee_id = rd32(pos);
            pos += 4u;
            if (auto* v = find_voice(ee_id)) release_voice(*v, false);
            break;
        }
        case 5u: {  // SND_fn_vExecRequestPauseOne (4 bytes)
            if (pos + 4u > send_size) return;
            const u32 ee_id = rd32(pos);
            pos += 4u;
            if (auto* v = find_voice(ee_id)) {
                v->paused = true;
                for (u32 c = 0; c < v->channels && c < 2u; ++c)
                    if (v->hw_voice[c] >= 0)
                        audio::sd_set_param((u16)(0x0200u | (v->core & 1) | ((v->hw_voice[c] & 0x1F) << 1)), 0u);
            }
            break;
        }
        case 6u: {  // SND_fn_vExecRequestResumeOne (4 bytes)
            if (pos + 4u > send_size) return;
            const u32 ee_id = rd32(pos);
            pos += 4u;
            if (auto* v = find_voice(ee_id)) {
                v->paused = false;
                for (u32 c = 0; c < v->channels && c < 2u; ++c)
                    if (v->hw_voice[c] >= 0)
                        audio::sd_set_param((u16)(0x0200u | (v->core & 1) | ((v->hw_voice[c] & 0x1F) << 1)), v->last_pitch);
            }
            break;
        }
        case 7u: {  // SND_fn_vExecRequestSetEffect (0x18 bytes)
            if (pos + 0x18u > send_size) return;
            pos += 0x18u;
            break;
        }
        case 8u: {  // SND_fn_vExecRequestGetPos (4 bytes)
            if (pos + 4u > send_size) return;
            const u32 ee_id = rd32(pos);
            pos += 4u;
            if (auto* v = find_voice(ee_id)) v->report_pos = true;
            break;
        }
        default:
            return;
        }
    }
}

void System::dare_prepare_voices_data(std::vector<u8>& out) {
    auto& d = sif.dare;
    // Reap voices whose hardware SPU2 playback has ended since last poll.
    for (auto& v : d.voices) {
        if (v.used && !v.paused && v.hw_voice[0] >= 0 && !audio::voice_active(v.core, v.hw_voice[0])) {
            const u32 id = v.ee_id;
            v = Sif::DareVoice{};
            dare_mark_invalid(d, id);
        }
    }
    // Layout of g_stVoicesDataReturned (292 = 0x124 bytes):
    //   +0x00: u32 num_invalid
    //   +0x04..+0x63: u32 invalid_ids[24]
    //   +0x64..+0x123: 24 x { u32 ee_id, u32 pos }
    out.assign(0x124u, 0);
    auto wr32 = [&](u32 off, u32 val) {
        out[off + 0] = (u8)(val & 0xFFu);
        out[off + 1] = (u8)((val >> 8) & 0xFFu);
        out[off + 2] = (u8)((val >> 16) & 0xFFu);
        out[off + 3] = (u8)((val >> 24) & 0xFFu);
    };
    const u32 ninv = std::min<u32>(d.invalid_count, 24u);
    wr32(0x00, ninv);
    for (u32 i = 0; i < ninv; ++i) wr32(0x04u + i * 4u, d.invalid_ids[i]);
    d.invalid_reset = true;

    u32 idx = 0;
    for (const auto& v : d.voices) {
        if (!v.used || idx >= 24u) continue;
        wr32(0x64u + idx * 8u, v.ee_id);
        if (v.report_pos && v.hw_voice[0] >= 0) {
            const u32 nax = audio::voice_nax_bytes(v.core, v.hw_voice[0]);
            const u32 ch_bytes = v.channels == 2u ? (v.spu_size >> 1) : v.spu_size;
            u32 delta = (nax >= v.spu_addr) ? (nax - v.spu_addr) : 0u;
            if (ch_bytes && delta > ch_bytes) delta = ch_bytes;
            const u32 samples = (delta / 16u) * 28u;
            wr32(0x68u + idx * 8u, samples);
        }
        idx++;
    }
}

u32 System::sif_dare_rpc(u32 rpc_number, const u8* send, u32 send_size,
                         std::vector<u8>& reply) {
    reply.clear();
    auto& d = sif.dare;
    auto rd = [&](u32 off) -> u32 { return get_u32(send, send_size, off); };

    // Direct handlers selected by SND_fn_pvRPC_IOPServerFunc for rpc numbers < 8.
    if (rpc_number < 0x10000u) {
        switch (rpc_number) {
        case 0: {  // SND_fn_eInitSfx + version handshake
            char ver[9] = {};
            if (send) {
                for (u32 i = 0; i < 8 && i < send_size && send[i]; i++) ver[i] = (char)send[i];
            }
            audio::sd_init(0);
            for (auto& v : d.voices) v = Sif::DareVoice{};
            d.invalid_count = 0;
            d.invalid_reset = false;
            logf("[dare] sound init version \"%s\"\n", ver);
            put_u32(reply, 1u);  // SND_E_INIT_OK
            return 1;
        }
        case 1:  // shutdown
            for (auto& v : d.voices) {
                if (v.used && v.hw_voice[0] >= 0) {
                    u32 koff = 1u << v.hw_voice[0];
                    if (v.channels == 2u && v.hw_voice[1] >= 0) koff |= 1u << v.hw_voice[1];
                    audio::sd_set_switch((u16)(0x1600u | (v.core & 1)), koff);
                }
                v = Sif::DareVoice{};
            }
            logf("[dare] sound shutdown\n");
            return 1;
        case 2:  // SND_fn_lGetNbVoiceWishedSfx -> 24 voices
            put_u32(reply, 24u);
            return 1;
        case 3:  // SND_fn_vPostInitEngineConfSfx
            logf("[dare] snd post-init conf %08x\n", rd(0));
            return 1;
        case 4:  // SND_fn_vPostDesInitEngineConfSfx
            return 1;
        case 5:  // QueryMaxFreeMemSize -> 1 MiB
            put_u32(reply, 0x00100000u);
            return 1;
        case 6:  // SND_fn_pstGetVoicesData (+ optional fn_vTransferStack)
            dare_prepare_voices_data(reply);
            if (send && send_size > 0) dare_exec_stack(send, send_size);
            return 1;
        case 7:  // fn_vTransferStack (no reply)
            if (send && send_size > 0) dare_exec_stack(send, send_size);
            return 1;
        default:
            return 0;
        }
    }

    const u32 family = rpc_number & 0x0fff0000u;
    const u32 cmd = rpc_number & 0xffffu;
    if (family == 0x00010000u) {
        if (cmd == 0x0006u && send_size >= 16u) {
            // Direct DI archive -> SPU2 RAM upload: {handle, offset, spu_addr, size}.
            const u32 handle = rd(0), offset = rd(4), spu_addr = rd(8), size = rd(12);
            if (d.loaded && handle >= 0x400u && (handle - 0x400u) < d.entries.size() && size > 0) {
                const auto& e = d.entries[handle - 0x400u];
                std::vector<u8> data;
                if (dare_read_range(d.image_path, e.offset + (u64)offset, size, data)) {
                    if (data.size() < size) data.resize(size, 0);
                    audio::sd_set_addr(0x1E00u, spu_addr);
                    audio::voice_transfer(0, data.data(), size);
                    if (d.misc_logs < 32) {
                        d.misc_logs++;
                        logf("[dare] spu load \"%s\" off=%x -> spu=%06x size=%x\n",
                             e.path.c_str(), offset, spu_addr, size);
                    }
                }
            }
            return 1;
        }
        if (cmd == 0x0008u && send_size >= 12u) {
            // ssSysIOPToEE(ee_dst, iop_src, size).
            const u32 ee_dst = rd(0), iop_src = rd(4), size = std::min<u32>(rd(8), 0x100000u);
            if (sif.iop_ram.size() == Sif::kIopRamSize) {
                for (u32 i = 0; i < size; ++i)
                    bus.write8(ee_dst + i, sif.iop_ram[(iop_src + i) & Sif::kIopRamMask]);
            }
            return 1;
        }
        if (d.misc_logs < 16) {
            d.misc_logs++;
            logf("[dare] sys cmd %04x send=%u arg0=%08x\n", cmd, send_size, rd(0));
        }
        return (cmd >= 3u && cmd <= 8u) ? 1u : 0u;
    }
    if (family == 0x00040000u) {
        // UbiSound / SPU movie-stream commands (recv_snd_cmd).
        switch (cmd) {
        case 0x0001: {  // master volume (MVOLL/MVOLR on cores 0 and 1)
            const u16 vol = (u16)(rd(0) & 0xFFFFu);
            for (u16 c = 0; c < 2; ++c) {
                audio::sd_set_param((u16)(0x0980u | c), vol);
                audio::sd_set_param((u16)(0x0A80u | c), vol);
            }
            return 1;
        }
        case 0x0100:
            dare_mov_init();
            return 1;
        case 0x0101:
            if (send_size >= 28u) {
                const u32 v01 = rd(24);
                dare_mov_create(rd(0), rd(4), rd(8), rd(12), rd(16), rd(20),
                                (s16)(v01 & 0xFFFFu), (s16)(v01 >> 16));
            }
            return 1;
        case 0x0102:
            dare_mov_destroy();
            return 1;
        case 0x0103:
            dare_mov_set_end(rd(0));
            return 1;
        case 0x0104:
            dare_mov_start(rd(0), rd(4));
            return 1;
        case 0x0105:
            dare_mov_stop(rd(0));
            return 1;
        case 0x0106:
            dare_mov_reset();
            return 1;
        case 0x0107:
            put_u32(reply, d.mov.total_sent);  // ssMovGetTotalSent
            return 1;
        default:
            logf("[dare] unhandled snd cmd %04x send=%u\n", cmd, send_size);
            return 1;
        }
    }
    if (family != 0x00020000u) {
        logf("[dare] unhandled rpc %08x send=%u\n", rpc_number, send_size);
        return 0;
    }

    auto find_by_path = [&](const std::string& raw) -> Sif::DareEntry* {
        if (!d.loaded) return nullptr;
        const std::string key = dare_norm_key(raw);
        for (auto& e : d.entries)
            if (!e.path.empty() && e.path == key) return &e;
        return nullptr;
    };
    auto find_by_handle = [&](u32 h) -> Sif::DareEntry* {
        if (!d.loaded || h < 0x400u) return nullptr;
        const u32 idx = h - 0x400u;
        if (idx >= d.entries.size()) return nullptr;
        return &d.entries[idx];
    };

    switch (cmd) {
    case 0x0001: {  // diSetVerbose
        d.verbose = rd(0);
        return 1;
    }
    case 0x0002: {  // diLoadImage(path) -> image handle (header size? real returns IOP fd)
        const std::string path = dare_read_cstr(send, send_size, 0, 0x400);
        if (d.loaded) {
            const std::string disc = dare_disc_path(path);
            if (disc == d.image_path) {
                put_u32(reply, d.image_handle);
                logf("[dare] diLoadImage \"%s\" already loaded\n", path.c_str());
                return 1;
            }
            logf("[dare] diLoadImage \"%s\" FAILED: \"%s\" still loaded\n",
                 path.c_str(), d.image_path.c_str());
            put_u32(reply, 0xffffffffu);
            return 1;
        }
        logf("[dare] diLoadImage \"%s\"\n", path.c_str());
        if (dare_load_image(path)) put_u32(reply, d.image_handle);
        else put_u32(reply, 0xffffffffu);
        return 1;
    }
    case 0x0003: {  // diResetFileCache + diUnloadImage
        logf("[dare] diUnloadImage \"%s\"\n", d.image_path.c_str());
        d = Sif::DareState{};
        return 1;
    }
    case 0x0004: {  // diSearchFile(path) -> handle 0x400|index or -1
        const std::string path = dare_read_cstr(send, send_size, 0, 0x400);
        Sif::DareEntry* e = find_by_path(path);
        put_u32(reply, e ? e->handle : 0xffffffffu);
        if (e)
            logf("[dare] diSearchFile \"%s\" -> %08x (entry %u: zipped=%u unzipped=%u offset=%llu flag=%u)\n",
                 path.c_str(), e->handle, e->handle - 0x400u, e->zipped, e->unzipped,
                 (unsigned long long)e->offset, e->flag);
        else
            logf("[dare] diSearchFile \"%s\" NOT FOUND\n", path.c_str());
        return 1;
    }
    case 0x0005: {  // diSearchFile + metadata: {handle, unzipped, offset, zipped, flag}
        const std::string path = dare_read_cstr(send, send_size, 0, 0x400);
        Sif::DareEntry* e = find_by_path(path);
        if (!e) {
            logf("[dare] diSearchInfo \"%s\" NOT FOUND\n", path.c_str());
            reply.assign(20, 0);
            fio_set32(reply, 0, 0xffffffffu);
            return 1;
        }
        put_u32(reply, e->handle);
        put_u32(reply, e->unzipped);
        put_u32(reply, (u32)e->offset);
        put_u32(reply, e->zipped);
        put_u32(reply, e->flag);
        logf("[dare] diSearchInfo \"%s\" -> handle=%08x unzipped=%u offset=%u zipped=%u flag=%u\n",
             path.c_str(), e->handle, e->unzipped, (u32)e->offset, e->zipped, e->flag);
        return 1;
    }
    case 0x0010: {  // async read request: {handle, EE dest, file offset, size, flags} -> req id
        if (send_size < 20) {
            logf("[dare] read request too short (%u)\n", send_size);
            put_u32(reply, 0xffffffffu);
            return 1;
        }
        const u32 handle = rd(0);
        const u32 dest = rd(4);
        const u32 offset = rd(8);
        u32 size = rd(12);
        const u32 flags = rd(16);
        Sif::DareEntry* e = find_by_handle(handle);
        if (!e) {
            logf("[dare] read invalid handle %08x (off=%u size=%u)\n", handle, offset, size);
            put_u32(reply, 0xffffffffu);
            return 1;
        }
        const u64 zipped = (u64)e->zipped;
        u64 req = size;
        if ((u64)offset >= zipped) {
            req = 0;
        } else if ((u64)offset + (u64)size > zipped) {
            req = zipped - (u64)offset;
            req = (req + 15ull) & ~15ull;  // server rounds clamped reads up to 16
        }
        if (req > 0x4000000ull) req = 0x4000000ull;
        std::vector<u8> data;
        const bool ok = dare_read_range(d.image_path, e->offset + (u64)offset, req, data);
        if (!ok) {
            logf("[dare] read \"%s\" off=%u size=%u FAILED\n", e->path.c_str(), offset, size);
            put_u32(reply, 0xffffffffu);
            return 1;
        }
        if (data.size() < req) data.resize((size_t)req, 0);
        for (u64 k = 0; k < req; k++) bus.write8(dest + (u32)k, data[(size_t)k]);
        const u32 id = d.next_req++;
        put_u32(reply, id);
        logf("[dare] read \"%s\" off=%u size=%u -> req=%u dest=%08x flags=%u (%llu bytes)\n",
             e->path.c_str(), offset, size, id, dest, flags, (unsigned long long)req);
        return 1;
    }
    case 0x0011: {  // poll request -> {done (nonzero = finished/invalid), out_word}
        const u32 req = rd(0);
        put_u32(reply, 1u);
        put_u32(reply, 0u);
        if (d.poll_logs < 8) {
            d.poll_logs++;
            logf("[dare] poll req=%d -> done\n", (s32)req);
        }
        return 1;
    }
    case 0x0012: {  // cancel/wait request (no reply)
        if (d.cancel_logs < 8) {
            d.cancel_logs++;
            logf("[dare] cancel req=%d wait=%u\n", (s32)rd(0), rd(4));
        }
        return 1;
    }
    case 0x0013: {  // prefetch stream: start/reset by path (no reply)
        const std::string path = dare_read_cstr(send, send_size, 0, 0x400);
        if (d.misc_logs < 16) {
            d.misc_logs++;
            logf("[dare] prefetch start \"%s\"\n", path.c_str());
        }
        return 1;
    }
    case 0x0014:  // prefetch stop
    case 0x0016:
    case 0x0022:
        if (d.misc_logs < 16) {
            d.misc_logs++;
            logf("[dare] misc rpc %04x send=%u\n", cmd, send_size);
        }
        return 1;
    case 0x0015:
    case 0x0017:
    case 0x0020:
    case 0x0021:
        if (d.misc_logs < 16) {
            d.misc_logs++;
            logf("[dare] misc rpc %04x send=%u arg0=%08x arg1=%08x\n",
                 cmd, send_size, rd(0), rd(4));
        }
        return 1;
    default:
        logf("[dare] unhandled DI rpc %04x send=%u\n", cmd, send_size);
        return 0;
    }
}

// Minimal synthetic IOP RPC server responses. Filled in per service as games need them.
u32 System::sif_iop_rpc_call(u32 sid, u32 rpc_number, const u8* send, u32 send_size,
                             std::vector<u8>& reply) {
    reply.clear();
    logf("[sif] RPC call sid=%08x rpc=%u send=%u bytes\n", sid, rpc_number, send_size);
    if (sid == 0x80000100u || sid == 0x80000101u) {
        return sif_pad_rpc(sid, rpc_number, send, send_size, reply);
    }
    if (sid == 0x80000701u) {
        return sif_sdr_rpc(rpc_number, send, send_size, reply);
    }
    if (sid == 0x12345678u) {
        return sif_dare_rpc(rpc_number, send, send_size, reply);
    }
    if (sid == 0x80000400u || sid == 0x80000480u) {
        return sif_memcard_rpc(rpc_number, send, send_size, reply);
    }
    if (sid == 0x00123456u || sid == 0x00123457u) {
        return sif_scream_rpc(sid, rpc_number, send, send_size, reply);
    }
    if (send && send_size) {
        std::string hex;
        for (u32 i = 0; i < send_size && i < 64; i++) {
            char b[4];
            std::snprintf(b, sizeof(b), "%02x", send[i]);
            hex += b;
        }
        logf("[sif]   payload: %s\n", hex.c_str());
    }
    if (sid == 0x00001234u && (rpc_number == 2u || rpc_number == 11u || (rpc_number >= 400u && rpc_number <= 405u))) {
        return sif_soundsys_rpc(rpc_number, send, send_size, reply);
    }
    if (sid == 0x80000001u && rpc_number == 255u) {
        // FILEIO version handshake: returns the four-character IOP version. Extended
        // clients also pass the EE address of their completion block in the request.
        if (send && send_size >= 4) {
            u32 addr = get_u32(send, send_size, 0) & 0x01FFFFFFu;
            if (addr >= 0x100000u && addr < kRamSize) {
                sif.fileio_completion = addr;
                logf("[fileio] completion block @ %08x\n", addr);
            }
        }
        reply.insert(reply.end(), sif.iop_version, sif.iop_version + 4);
        return 1;
    }
    if (sid == 0x80000001u) {
        // Extended async FILEIO packets are wider than the standard synchronous argument
        // structs (open 0x418 vs 0x110, close 0x14 vs 4, read 0x20 vs 0x10, lseek 0x1c vs 0xc).
        const bool custom = (rpc_number == 0u && send_size > 0x110u) ||
                            (rpc_number == 1u && send_size >= 0x14u) ||
                            (rpc_number == 2u && send_size >= 0x20u) ||
                            (rpc_number == 4u && send_size >= 0x1cu);
        if (custom) return fileio_rpc_custom(rpc_number, send, send_size, reply);
    }
    if (sid == 0x80000003u) {
        // IOP system service: IOP heap allocator used by games (e.g. Splinter Cell's
        // sound renderer requests a 64 KiB buffer through rpc 1). The returned address
        // is an opaque IOP pointer that is only handed back to other RPCs.
        if (rpc_number == 1u) {
            const u32 size = get_u32(send, send_size, 0);
            const u32 rounded = std::max<u32>(64u, (size + 63u) & ~63u);
            const u32 addr = sif.iop_heap_next;
            sif.iop_heap_next += rounded;
            logf("[sif] IOP heap alloc %u -> %08x\n", size, addr);
            put_u32(reply, addr);
            return 1;
        }
        if (rpc_number == 2u) {
            logf("[sif] IOP heap free %08x\n", get_u32(send, send_size, 0));
            put_u32(reply, 1u);
            return 1;
        }
        if (rpc_number == 4u) {
            put_u32(reply, 1u);
            return 1;
        }
    }
    if (sid == 0x80000006u && rpc_number == 255u) {
        // IOP firmware version as four ASCII characters ("2800" = IOPRP280.IMG).
        reply.insert(reply.end(), sif.iop_version, sif.iop_version + 4);
        return 1;
    }
    if (sid == 0x80000006u && rpc_number == 0u) {
        // LOADFILE module load: _lf_module_load_arg has the path at +8; reply is
        // {result (module ID), modres}. IOP modules are synthetic, so loading always
        // succeeds and returns a positive ID.
        std::string mod;
        for (u32 i = 0; send && i < send_size && i < 0x100u; i++) {
            char ch = (char)send[8 + i];
            if (!ch) break;
            mod.push_back(ch);
        }
        u32 id = sif.next_module_id++;
        logf("[sif] LOADFILE module \"%s\" -> id=%u\n", mod.c_str(), id);
        put_u32(reply, id);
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
    if (sid == 0x00000791u && rpc_number == 3u) {
        // PFS.IRX "open IOP pack": "cdrom0:\\NAME.PAK;1".
        std::string p;
        for (u32 i = 0; send && i < send_size && i < 0x60u && send[i]; i++) p.push_back((char)send[i]);
        if (const size_t c = p.find(':'); c != std::string::npos) p.erase(0, c + 1);
        logf("[pfs] IOP pack opened \"%s\"\n", p.c_str());
        if (std::find(sif.iop_packs.begin(), sif.iop_packs.end(), p) == sif.iop_packs.end())
            sif.iop_packs.push_back(p);
        return 1u;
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
    if (sid == 0x00000791u && rpc_number == 9u) {
        // PFS.IRX bank/pack query/load notification: defer EE rpc 10 callback a few slices
        // so the guest's submit path finishes clearing its completion flag first.
        std::string p;
        for (u32 i = 0; send && i < send_size && i < 0x40u && send[i]; i++) p.push_back((char)send[i]);
        logf("[pfs] rpc 9 \"%s\"\n", p.c_str());
        Sif::PendingPfsRead pend;
        pend.ctrl = 0;
        pend.status = 0;
        pend.ee_rpc = 10u;
        pend.delay = 4;
        sif.pfs_pending.push_back(std::move(pend));
        return 1u;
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
    // Transfers without SIF_DMA_ERT carry raw EE -> IOP memory copies (audio rings,
    // ADPCM buffers, libsd batch data) as well as RPC extra payloads.
    if (!(attr & 0x40u)) {
        if (size > 0 && size <= 0x400000u) {
            if (sif.iop_ram.size() != Sif::kIopRamSize) sif.iop_ram.assign(Sif::kIopRamSize, 0);
            if (size <= 0x100000u) {
                sif.extra.resize(size);
                for (u32 i = 0; i < size; i++) {
                    const u8 b = bus.read8(src + i);
                    sif.extra[i] = b;
                    sif.iop_ram[(dst + i) & Sif::kIopRamMask] = b;
                }
                sif.extra_dst = dst;
                sif.extra_size = size;
            } else {
                for (u32 i = 0; i < size; i++)
                    sif.iop_ram[(dst + i) & Sif::kIopRamMask] = bus.read8(src + i);
            }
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

    if (cid == 0x80000000u) {  // SIF_CMD_CHANGE_ADDR: relocate the EE command buffer
        u32 addr = (psize >= 20) ? bus.read32(src + 16) : 0;
        logf("[sif] SIF_CMD_CHANGE_ADDR %08x -> %08x\n", sif.ee_pktbuf, addr);
        if (addr) sif.ee_pktbuf = addr;
    } else if (cid == 0x80000002u) {  // SIF_CMD_INIT_CMD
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
                sif_iop_send_ee_call(sif.pfs_cd, sif.pfs_sd, sif.pfs_buf, 11u, payload, 1);
            } else {
                sif.pfs_state = 1;
                sif.pfs_retry = 16;
            }
        } else if (req_cid == 0x80000009u && req[7] == kSoundClient) {
            sif.snd.state = req[9] ? 3 : 1;
            sif.snd.retry = 16;
            sif.snd.sd = req[9];
            sif.snd.buf = req[10];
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
        // The LOADFILE version is the four-character version of the reset image:
        // IOPRP242.IMG -> "2420", IOPRP280.IMG -> "2800".
        {
            std::string low = arg;
            for (char& ch : low) ch = (char)std::tolower((unsigned char)ch);
            const size_t p = low.find("ioprp");
            if (p != std::string::npos) {
                size_t d = p + 5;
                if (d + 3 <= low.size() && std::isdigit((unsigned char)low[d]) &&
                    std::isdigit((unsigned char)low[d + 1]) && std::isdigit((unsigned char)low[d + 2])) {
                    sif.iop_version[0] = arg[d];
                    sif.iop_version[1] = arg[d + 1];
                    sif.iop_version[2] = arg[d + 2];
                    sif.iop_version[3] = '0';
                    sif.iop_version[4] = 0;
                    logf("[sif] IOP version -> \"%s\"\n", sif.iop_version);
                }
            }
        }
        sif.rpc_servers.clear();
        sif.tx_queue.clear();
        sif.pfs_state = 0;
        sif.pfs_retry = 0;
        sif.pfs_pending.clear();
        sif.pfs_pack_path.clear();
        sif.iop_packs.clear();
        sif.snd = {};
        sif.dare = Sif::DareState{};
        audio::reset();
        audio_cycle_acc = 0;
        sif.iop_ram.assign(Sif::kIopRamSize, 0);
        sif.ee_pktbuf = 0;
        sif.fileio_completion = 0;
        sif.fileio_fds.clear();
        sif.fileio_pending.clear();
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
    // ExecPS2 starts a fresh program: user-installed interrupt handlers from the previous
    // program must not survive (their code/data may be gone). The kernel resets INTC state.
    handlers.clear();
    memset(vcommon_handlers, 0, sizeof(vcommon_handlers));
    irq_frames.clear();
    in_irq = false;
    i_stat = 0;
    i_mask = 0;
    intc_delay = 0;
    for (auto& ch : dmac) ch = DmacChannel{};
    d_ctrl = d_stat = d_pcr = d_sqwc = d_rbsr = d_rbor = d_stadr = 0;
    d_enable_w = 0;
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
    irq_frames.clear();
    next_thread_id = 2;
    stack_alloc = kRamEnd - 0x40000u;
    heap_end = 0;
    next_vblank = counter + vblank_period;
}

void System::exec_ps2(u32 entry, u32 gp, int argc, u32 argv_ptr) {
    std::vector<std::string> args;
    int n = std::max(0, std::min(argc, 16));
    args.reserve((size_t)n);
    for (int i = 0; i < n; i++) {
        u32 p = argv_ptr ? bus.read32(argv_ptr + (u32)i * 4) : 0;
        std::string s;
        if (p) read_cstr(*this, p, s, 1024);
        args.push_back(std::move(s));
    }
    exec_ps2_args(entry, gp, args);
}

void System::exec_ps2_args(u32 entry, u32 gp, const std::vector<std::string>& args) {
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
    int argc = std::min((int)args.size(), 16);
    if (argc < 0) argc = 0;
    bus.write32(base + 0, 0);
    bus.write32(base + 4, (u32)argc);
    u32 str_ptr = base + 0x200u;
    const u32 str_limit = base + 0x3000u;
    for (int i = 0; i < argc; i++) {
        std::string s = args[(size_t)i];
        if (s.size() > 1023) s.resize(1023);
        if (str_ptr + (u32)s.size() + 1 > str_limit) {
            bus.write32(base + 8 + (u32)i * 4, 0);
            continue;
        }
        bus.write32(base + 8 + (u32)i * 4, str_ptr);
        for (size_t k = 0; k < s.size(); k++) bus.write8(str_ptr + (u32)k, (u8)s[k]);
        bus.write8(str_ptr + (u32)s.size(), 0);
        str_ptr = align_up(str_ptr + (u32)s.size() + 1, 4);
    }
    for (int i = argc; i < 16; i++) bus.write32(base + 8 + (u32)i * 4, 0);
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
        if (vcommon_handlers[13]) {
            c.cop0[14] = stop_pc;                             // EPC = trapping instruction
            c.cop0[12] |= 2u;                                 // EXL = 1
            c.cop0[13] = (c.cop0[13] & ~0x7Cu) | (13u << 2);  // ExcCode = 13 (Trap)
            c.branch_pending = 0;
            c.pc = vcommon_handlers[13];
        } else {
            logf("[ee] TRAP at %08x\n", stop_pc);
            halt_cpu = true;
        }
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
    // Status bits when the handler saves its context. Since no guest code was running
    // to poll the flag, deliver the event without the usual INTC latency.
    u32 orig = cpu.cop0[12];
    cpu.cop0[12] = orig | 0x10C01u;  // IE, EIE, IM2 (INTC), IM3 (DMAC)
    intc_delay = 0;
    check_irq(cpu);
    if (in_irq && !irq_frames.empty()) irq_frames.back().saved.cop0[12] = orig;
    else cpu.cop0[12] = orig;
}

void System::run_slice() {
    if (exit_requested || halt_cpu) return;
    const bool prof = manta_prof_on();
    u64 t_start = prof ? prof_ns() : 0;
    u64 t_p0 = t_start;
    fileio_process_pending();
    pfs_process_pending();
    u64 t_p1 = prof ? prof_ns() : 0;
    if (prof) g_prof_pend += t_p1 - t_p0;
    if (cpu.stop) {
        handle_stop();
        if (prof) g_prof_stop += prof_ns() - t_p1;
        if (exit_requested || halt_cpu) return;
    }

    if (idle && !in_irq) {
        u64 ti = prof ? prof_ns() : 0;
        idle_tick();
        if (prof) g_prof_idle += prof_ns() - ti;
        if (in_irq) {
            // A handler was entered: run it on the current slice.
        } else {
            if (prof) g_prof_total += prof_ns() - t_start;
            return;
        }
    }

    EeCpu& c = cpu;
    u32 budget = slice_budget ? slice_budget : 0x4000;
    slice_cur_budget = budget;
    c.slice_left = budget;
    u64 te0 = prof ? prof_ns() : 0;

#if defined(__aarch64__) || defined(_M_ARM64) || ((defined(__x86_64__) || defined(_M_X64)) && !defined(MANTA_A64_EMITTER))
    // The JIT cannot honour per-instruction debug hooks: fall back to the interpreter
    // when a PC hook, a memory watchpoint or the PC history ring is active.
    if (ee_jit_ready() && !c.stop && !pc_hook && !g_watch_budget && !ee_pc_hist_active()) {
        ee_jit_run(c, budget);
        // If the JIT could not translate the block (oversize block), fall back to the
        // interpreter for the remainder of this slice. The fallback must keep the same
        // interrupt-delivery countdown as the interpreter-only path, otherwise a pending
        // INTC line is never taken and guest poll loops spin forever.
        if (!c.stop && c.slice_left > 0) {
            u32 left = c.slice_left;
            if (left > budget) left = budget;
            for (u32 i = 0; i < left && !c.stop; i++) {
                ee_step(c);
                if (c.slice_left) c.slice_left--;
                if (intc_delay && --intc_delay == 0 && !c.stop) {
                    check_irq(c);
                    if (in_irq) break;
                }
            }
        }
        if (prof) g_prof_steps += (u64)(budget - c.slice_left);
    } else
#endif
    {
        u32 n = 0;
        bool hit_irq = false;
        for (u32 i = 0; i < budget && !c.stop; i++) {
            ee_step(c);
            n++;
            if (c.slice_left) c.slice_left--;
            if (intc_delay && --intc_delay == 0 && !c.stop) {
                u64 q0 = prof ? prof_ns() : 0;
                check_irq(c);
                if (prof) { g_prof_checkirq += prof_ns() - q0; g_prof_checkirq_cnt++; }
                if (in_irq) { hit_irq = true; break; }
            }
        }
        if (prof) {
            g_prof_steps += n;
            if (hit_irq) g_prof_sl_irq++; else if (c.stop) g_prof_sl_stop++; else g_prof_sl_full++;
        }
    }

    u32 executed = budget;
    slice_cur_budget = 0;
    c.slice_left = 0;
    insns_run += executed;
    if (prof) g_prof_ee += prof_ns() - te0;

    if (c.stop) {
        u64 ts0 = prof ? prof_ns() : 0;
        handle_stop();
        if (prof) g_prof_stop += prof_ns() - ts0;
        if (exit_requested || halt_cpu) return;
    }

    // Time base: approximate bus cycles for timers and vblank generation.
    timers_tick(executed * 2);
    if (counter >= next_vblank) {
        u64 tv0 = prof ? prof_ns() : 0;
        vblank();
        if (prof) g_prof_vblank += prof_ns() - tv0;
        next_vblank = counter + vblank_period;
    }

    // Preempt at timeslice end if another thread of equal or higher priority is ready.
    u64 tsched0 = prof ? prof_ns() : 0;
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
    u64 tirq0 = prof ? prof_ns() : 0;
    if (prof) g_prof_sched += tirq0 - tsched0;
    if (!exit_requested && !halt_cpu) check_irq(cpu);
    if (prof) {
        u64 t_end = prof_ns();
        g_prof_irq += t_end - tirq0;
        g_prof_total += t_end - t_start;
        g_prof_slices++;
        static const u64 prof_step = [] {
            const char* e = std::getenv("MANTA_PROF_STEP");
            u64 v = e ? std::strtoull(e, nullptr, 10) : 0;
            return v ? v : 1000ull;
        }();
        if (gs.frame_count != g_prof_last_frame && (gs.frame_count % prof_step) == 0) {
            g_prof_last_frame = gs.frame_count;
            auto ms = [](u64 ns) { return (double)ns / 1e6; };
            std::fprintf(stderr,
                "[prof] frames=%llu slices=%llu steps=%llu total=%.1fms pend=%.0f stop=%.0f ee=%.0f (%.1f MIPS) vblank=%.0f (pad=%.0f snd=%.0f audio=%.0f) sched=%.0f irq=%.0f idle=%.0f\n",
                (unsigned long long)gs.frame_count, (unsigned long long)g_prof_slices,
                (unsigned long long)g_prof_steps, ms(g_prof_total), ms(g_prof_pend), ms(g_prof_stop), ms(g_prof_ee),
                g_prof_ee ? (double)g_prof_steps / (double)g_prof_ee * 1e3 : 0.0, ms(g_prof_vblank),
                ms(g_prof_pad), ms(g_prof_snd), ms(g_prof_audio), ms(g_prof_sched), ms(g_prof_irq), ms(g_prof_idle));
            std::fprintf(stderr, "[prof2] checkirq=%.0fms cnt=%llu slices_full=%llu slices_stop=%llu slices_irq=%llu\n",
                ms(g_prof_checkirq), (unsigned long long)g_prof_checkirq_cnt,
                (unsigned long long)g_prof_sl_full, (unsigned long long)g_prof_sl_stop, (unsigned long long)g_prof_sl_irq);
            std::fflush(stderr);
            ee_opmix_dump();
        }
    }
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
             call, current_thread, c.stop_pc, gpr32(c, 31), a0, a1, (u32)irq_frames.size());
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
        case 0x05: {  // ExceptionEpilogue: return from (or chain) a guest interrupt handler
            logf("[irq] syscall 05 from pc=%08x ra=%08x frames=%u in_irq=%d d_stat=%08x\n",
                 c.stop_pc, gpr32(c, 31), (u32)irq_frames.size(), in_irq ? 1 : 0, d_stat);
            if (!irq_frames.empty()) {
                IrqFrame frame = irq_frames.back();
                irq_frames.pop_back();
                const s32 ret = (s32)gpr32(c, 2);
                if (ret >= 0) {
                    // Non-negative return continues the handler chain for the same cause.
                    size_t next_idx = 0;
                    IntcHandler* next = find_irq_handler(frame.dmac, frame.cause, frame.last_handler_id, next_idx);
                    if (next) {
                        frame.last_handler_id = next->id;
                        irq_frames.push_back(frame);
                        in_irq = true;
                        logf("[irq] chain %s %u -> handler=%08x (id=%u)\n",
                             frame.dmac ? "dmac" : "intc", frame.cause, next->fn, next->id);
                        c.stop = 0;
                        c.stop_pc = 0;
                        c.branch_pending = 0;
                        c.branch_flag = 0;
                        set_gpr32(c, 4, frame.cause);
                        set_gpr32(c, 5, next->arg);
                        set_gpr32(c, 28, next->gp);
                        set_gpr32(c, 31, irq_return_addr);
                        c.pc = next->fn;
                        break;
                    }
                }
                // Last handler (or negative return): restore the interrupted context.
                cpu = frame.saved;
                cpu.sys = this;
                cpu.stop = 0;
                cpu.stop_pc = 0;
                cpu.slice_left = 0;
                in_irq = !irq_frames.empty();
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
            // Snapshot the caller's argument strings before loading the next ELF,
            // whose segments may overwrite the caller's memory.
            // The PS2 kernel passes the executable path as argv[0] to the new program
            // and shifts the caller-supplied arguments to argv[1..argc].
            std::vector<std::string> args;
            args.push_back(path);
            int log_argc = a2 ? std::max(0, std::min((int)a1, 16)) : 0;
            int keep = std::min(log_argc, 15);  // path + 15 args = sargs argv[16]
            for (int i = 0; i < log_argc; i++) {
                u32 p = bus.read32(a2 + (u32)i * 4);
                if (!p) {
                    logf("[kernel]   argv[%d]=null\n", i);
                    if (i < keep) args.emplace_back();
                    continue;
                }
                std::string s;
                read_cstr(*this, p, s, 256);
                logf("[kernel]   argv[%d]=\"%s\"\n", i, s.c_str());
                if (i < keep) args.push_back(std::move(s));
            }
            std::vector<u8> data;
            if (file_loader && file_loader(path, data)) {
                u32 entry = 0, gp = 0;
                if (elf_load_image(*this, data.data(), data.size(), entry, gp)) {
                    exec_ps2_args(entry, gp, args);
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
            logf("[kernel] ExecPS2(entry=%08x, gp=%08x, argc=%d)\n", entry, gp, argc);
            if (entry == 0) {
                // The kernel treats a null entry point as the default ELF entry.
                logf("[kernel] ExecPS2: null entry\n");
                exit_requested = true; halt_cpu = true; exit_code = -1;
                break;
            }
            std::vector<std::string> args;
            int n = a3 ? std::max(0, std::min(argc, 16)) : 0;
            args.reserve((size_t)n);
            for (int i = 0; i < n; i++) {
                u32 p = bus.read32(a3 + (u32)i * 4);
                std::string s;
                if (p) read_cstr(*this, p, s, 1024);
                args.push_back(std::move(s));
            }
            exec_ps2_args(entry, gp, args);
            break;
        }
        case 0x0A:  // AddSbusIntcHandler (not emulated beyond returning a handle)
            set_gpr32(c, 2, 1);
            break;
        case 0x0B: case 0x0C: break;
        case 0x0D: case 0x0F: break;
        case 0x0E: {  // SetVCommonHandler(cause, handler) -> previous handler
            if (a0 < 16) {
                const u32 old = vcommon_handlers[a0];
                vcommon_handlers[a0] = a1;
                logf("[kernel] SetVCommonHandler cause=%u handler=%08x (prev=%08x)\n", a0, a1, old);
                set_gpr32(c, 2, old ? old : 0x80000080u);
            } else {
                set_gpr32(c, 2, 0);
            }
            break;
        }
        case 0x10: case 0x12: {  // AddIntcHandler / AddDmacHandler(cause, handler, next, arg, flag)
            const bool dmac = (call == 0x12);
            logf("[intc] Add%sHandler cause=%u handler=%08x next=%08x arg=%08x gp=%08x pc=%08x ra=%08x\n",
                 dmac ? "Dmac" : "Intc", a0 & 31, a1, a2, gpr32(c, 8), gpr32(c, 28),
                 c.stop_pc, gpr32(c, 31));
            IntcHandler h;
            h.fn = a1;
            h.cause = a0 & 31;
            h.arg = a3;
            h.gp = gpr32(c, 28);
            h.flag = gpr32(c, 8);
            h.used = true;
            h.dmac = dmac;
            h.enabled = true;
            h.id = 1;
            for (auto& e : handlers) if (e.id >= h.id) h.id = e.id + 1;
            // Handler queue order: next == 0 pushes to the front, next == -1 (0xFFFF_FFFF)
            // pushes to the back, any other value inserts before that handler ID.
            if (a2 == 0) {
                handlers.insert(handlers.begin(), h);
            } else if ((s32)a2 == -1) {
                handlers.push_back(h);
            } else {
                size_t pos = handlers.size();
                for (size_t i = 0; i < handlers.size(); i++) {
                    if (handlers[i].used && handlers[i].id == a2 && handlers[i].dmac == dmac) {
                        pos = i;
                        break;
                    }
                }
                handlers.insert(handlers.begin() + (ptrdiff_t)pos, h);
            }
            set_gpr32(c, 2, h.id);
            break;
        }
        case 0x11: case 0x13: {  // RemoveIntcHandler / RemoveDmacHandler(cause, id)
            const bool dmac = (call == 0x13);
            s32 res = -1;
            for (auto& h : handlers) {
                if (h.used && h.dmac == dmac && h.cause == (a0 & 31) && h.id == a1) {
                    h.used = false;
                    // The kernel returns the number of handlers still registered for the cause.
                    s32 remain = 0;
                    for (auto& e : handlers)
                        if (e.used && e.dmac == dmac && e.cause == (a0 & 31)) remain++;
                    res = remain;
                    break;
                }
            }
            set_gpr32(c, 2, (u32)res);
            break;
        }
        case 0x14: case 0x1A: {  // _EnableIntc / _iEnableIntc
            u32 bit = 1u << (a0 & 31);
            bool was = (i_mask & bit) != 0;
            logf("[intc] EnableIntc %u (was=%d) pc=%08x ra=%08x\n", a0 & 31, was ? 1 : 0, c.stop_pc, gpr32(c, 31));
            i_mask |= bit;
            set_gpr32(c, 2, was ? 0 : 1);
            break;
        }
        case 0x15: case 0x1B: {  // _DisableIntc / _iDisableIntc
            u32 bit = 1u << (a0 & 31);
            bool was = (i_mask & bit) != 0;
            logf("[intc] DisableIntc %u (was=%d) pc=%08x ra=%08x\n", a0 & 31, was ? 1 : 0, c.stop_pc, gpr32(c, 31));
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
        case 0x5C: case 0x5D: case 0x5E: case 0x5F: {  // Enable/DisableIntcHandler / DmacHandler
            const bool enable = (call == 0x5C || call == 0x5E);
            const bool dmac = (call == 0x5E || call == 0x5F);
            s32 res = -1;
            bool matched = false;
            // The kernel API takes a handler ID; some SDK wrappers pass the cause value,
            // so fall back to matching all handlers of that cause when no ID matches.
            for (auto& h : handlers) {
                if (h.used && h.dmac == dmac && h.id == a0) {
                    res = h.enabled ? 1 : 0;
                    h.enabled = enable;
                    matched = true;
                    break;
                }
            }
            if (!matched) {
                for (auto& h : handlers) {
                    if (h.used && h.dmac == dmac && h.cause == a0) {
                        if (res < 0) res = h.enabled ? 1 : 0;
                        h.enabled = enable;
                        matched = true;
                    }
                }
            }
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
            t.ctx.gpr[31][0] = sext32to64(thread_exit_addr);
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
            c.gpr[31][0] = sext32to64(root ? root : thread_exit_addr);
            // a3 points to the Sony-runtime `_args` buffer: s32 argc followed by
            // char* argv[]. Copy the current program's saved argv there (the kernel
            // leaves the strings themselves in place).
            const u32 args_buf = a3;
            if (args_buf) {
                const u32 src_argc = bus.read32(args_addr + 4);
                const u32 n = std::min<u32>(src_argc, 32);
                bus.write32(args_buf, n);
                for (u32 i = 0; i < n; i++)
                    bus.write32(args_buf + 4 + i * 4, bus.read32(args_addr + 8 + i * 4));
                bus.write32(args_buf + 4 + n * 4, 0);
            }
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
                 a0, t->id, in_irq ? 1 : 0, (u32)irq_frames.size(), idle ? 1 : 0);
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
        case 0x64: case 0x68:  // FlushCache / iFlushCache(operation)
            // Modes (ps2sdk kernel.h): 0 = WRITEBACK_DCACHE, 1 = INVALIDATE_DCACHE,
            // 2 = INVALIDATE_ICACHE, 3 = INVALIDATE_CACHE (both). The EE D-cache is not
            // modeled (guest stores land directly in RAM), so data-cache operations cannot
            // change the instruction stream. Only the modes that invalidate the I-cache (2, 3)
            // may expose newly written code (overlays, self-modifying code) and must drop
            // translated blocks.
            // Games call FlushCache(0) extremely often (every DMA/IOP hand-off), so flushing
            // the whole JIT cache on those calls thrashed it (hundreds of thousands of
            // blocks recompiled per second).
            if (a0 & 2u) ee_jit_flush();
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
