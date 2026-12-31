// EE DMA controller (synchronous model). Transfers complete immediately when started.
#include "../system.h"

namespace {

constexpr u32 kChBase[10] = {
    0x0000,  // 0 VIF0
    0x1000,  // 1 VIF1
    0x2000,  // 2 GIF
    0x3000,  // 3 IPU from
    0x3400,  // 4 IPU to
    0x4000,  // 5 SIF0
    0x4400,  // 6 SIF1
    0x4800,  // 7 SIF2
    0x5000,  // 8 SPR from
    0x5400,  // 9 SPR to
};

constexpr u32 CHCR_DIR = 1u << 0;
constexpr u32 CHCR_MOD = 3u << 2;
constexpr u32 CHCR_ASP = 3u << 4;
constexpr u32 CHCR_TTE = 1u << 6;
constexpr u32 CHCR_TIE = 1u << 7;
constexpr u32 CHCR_STR = 1u << 8;

// DMAC addresses: bit 31 selects scratchpad, otherwise RAM (segment bits are ignored).
static u32 dma_phys(u32 a) {
    if (a & 0x80000000u) return 0x70000000u | (a & 0x3FFFu);
    return a & 0x01FFFFFFu;
}

static void dma_read(System& s, u32 addr, u64& lo, u64& hi) {
    u32 pa = dma_phys(addr);
    u8* p = s.bus.host_ptr(pa, 16);
    if (p) {
        lo = rd64(p);
        hi = rd64(p + 8);
        return;
    }
    lo = hi = 0;
}

struct DmaContext {
    System& s;
    int ch;
    DmacChannel& c;
    u32 irq_tag = 0;
    bool tag_irq = false;
    u32 total_qwc = 0;

    DmaContext(System& sys, int channel) : s(sys), ch(channel), c(sys.dmac[channel]) {}

    bool is_spr() const { return ch == 8 || ch == 9; }
    bool reverse_dir() const { return (c.chcr & CHCR_DIR) == 0; }

    // TTE (Tag Transfer Enable): on VIF0/VIF1 the upper 64 bits of a chain-mode DMA tag are
    // fed to the VIF as VIFcode words before the tag's QWC payload. GIF DMA ignores TTE on
    // real hardware (games like Splinter Cell run GIF chains with TTE=1 and an empty upper
    // tag word; injecting that word desynchronises the GIFtag stream).
    void transfer_tag_hi(u64 tag_hi) {
        if (ch == 0 || ch == 1) {
            s.vif_push32(ch, (u32)tag_hi);
            s.vif_push32(ch, (u32)(tag_hi >> 32));
        }
    }

    // Transfer `qwc` quadwords between memory (starting at `addr`) and the peripheral.
    u32 transfer_data(u32 addr, u32 qwc) {
        if (qwc == 0) return 0;
        total_qwc += qwc;
        if (is_spr()) {
            u32 sadr = c.sadr & 0x3FFF;
            for (u32 i = 0; i < qwc; i++) {
                u32 a = addr + i * 16;
                u32 sa = (sadr + i * 16) & 0x3FFF;
                if (ch == 8) {
                    // scratchpad -> memory
                    u32 pa = dma_phys(a);
                    u8* p = s.bus.host_ptr(pa, 16);
                    u64 lo = rd64(s.bus.scratch + sa);
                    u64 hi = rd64(s.bus.scratch + ((sa + 8) & 0x3FFF));
                    if (p) { wr64(p, lo); wr64(p + 8, hi); }
                    else s.bus.write128(pa, lo, hi);
                } else {
                    // memory -> scratchpad
                    u64 lo = 0, hi = 0;
                    dma_read(s, a, lo, hi);
                    wr64(s.bus.scratch + sa, lo);
                    wr64(s.bus.scratch + ((sa + 8) & 0x3FFF), hi);
                }
            }
            c.sadr = (sadr + qwc * 16) & 0x3FFF;
            return qwc;
        }
        for (u32 i = 0; i < qwc; i++) {
            u32 a = addr + i * 16;
            switch (ch) {
                case 0: {  // VIF0
                    u64 lo, hi;
                    dma_read(s, a, lo, hi);
                    s.vif_push128(0, lo, hi);
                    break;
                }
                case 1: {  // VIF1
                    u64 lo, hi;
                    dma_read(s, a, lo, hi);
                    // DIR=1 (from memory): memory -> VIF1. DIR=0: VIF1 -> memory (not
                    // modelled; complete immediately).
                    if (!reverse_dir()) s.vif_push128(1, lo, hi);
                    break;
                }
                case 2: {  // GIF
                    u64 lo, hi;
                    if (reverse_dir()) break;  // GS -> memory via GIF FIFO not modelled
                    dma_read(s, a, lo, hi);
                    s.gif_push_qword(lo);
                    s.gif_push_qword(hi);
                    break;
                }
                default:
                    // SIF: serviced by the HLE layer; consume silently.
                    break;
            }
        }
        return qwc;
    }

    // Process a DMAtag. Returns the next action.
    //   ret_val: 0 = keep chaining, 1 = chain ended
    int process_tag(u32& madr, u32& tadr, u32& qwc_out, u64 tag_lo, u64 tag_hi) {
        u32 qwc = (u32)(tag_lo & 0xFFFF);
        u32 id = (u32)((tag_lo >> 28) & 7);
        {
            auto& d = s.dma_dbg[s.dma_dbg_seq++ & 31];
            d.ch = (u32)ch; d.tadr = tadr; d.madr = madr; d.qwc = qwc; d.id = id;
            d.lo = tag_lo; d.hi = tag_hi;
        }
        bool irq = ((tag_lo >> 31) & 1) != 0;
        // The high dword of the DMAtag is the byte address (bit 31 selects scratchpad);
        // the following 64 bits (tag_hi) are only consumed as data when TTE is enabled.
        u32 addr = (u32)(tag_lo >> 32);
        c.chcr = (c.chcr & 0x0000FFFFu) | (((u32)(tag_lo >> 16) & 0xFFFFu) << 16);
        if (irq) irq_tag = 1;

        bool end = false;
        switch (id) {
            case 0:  // refe
                madr = addr;
                tadr = tadr + 16;
                end = true;
                break;
            case 1:  // cnt
                madr = tadr + 16;
                // Next tag sits right after the data.
                tadr = madr + qwc * 16;
                break;
            case 2:  // next
                madr = tadr + 16;
                tadr = addr;
                break;
            case 3:  // ref
            case 4:  // refs
                madr = addr;
                tadr = tadr + 16;
                break;
            case 5: {  // call
                madr = tadr + 16;
                u32 asp = (c.chcr >> 4) & 3;
                if (asp == 0) c.asr0 = madr + qwc * 16;
                else c.asr1 = madr + qwc * 16;
                c.chcr = (c.chcr & ~CHCR_ASP) | (((asp + 1) & 3) << 4);
                tadr = addr;
                break;
            }
            case 6: {  // ret
                madr = tadr + 16;
                u32 asp = (c.chcr >> 4) & 3;
                if (asp == 1) {
                    tadr = c.asr0;
                    c.chcr = (c.chcr & ~CHCR_ASP) | (0u << 4);
                } else if (asp == 2) {
                    tadr = c.asr1;
                    c.chcr = (c.chcr & ~CHCR_ASP) | (1u << 4);
                } else {
                    end = true;
                }
                break;
            }
            case 7:  // end
            default:
                madr = tadr + 16;
                end = true;
                break;
        }
        qwc_out = qwc;
        if (irq && (c.chcr & CHCR_TIE)) end = true;
        return end ? 1 : 0;
    }
};

}  // namespace

void System::dmac_finish(int ch) {
    DmacChannel& c = dmac[ch];
    c.chcr &= ~CHCR_STR;
    // DMAC completion is delivered on the EE's separate DMAC interrupt line (INT1);
    // System::check_irq picks pending channels up directly from D_STAT.
    if (ch < 10) d_stat |= (1u << ch);
    dma_transfers++;
}

// The IPU channels are flow controlled: a transfer stays active until the unit has consumed or
// produced every quadword. MADR/QWC/TADR track the progress because libmpeg stops the channels
// and restarts them later from the saved registers.
bool System::ipu_dma_pull(u64& lo, u64& hi) {
    DmacChannel& c = dmac[4];
    if (!(c.chcr & CHCR_STR) || !(d_ctrl & 1) || (d_enable_w & 0x10000u)) return false;
    const bool chain = ((c.chcr >> 2) & 3) == 1;
    for (int guard = 0; c.qwc == 0; guard++) {
        if (!chain || guard >= 4096) { dmac_finish(4); return false; }
        u64 tag_lo = 0, tag_hi = 0;
        dma_read(*this, c.tadr, tag_lo, tag_hi);
        DmaContext ctx(*this, 4);
        const bool end = ctx.process_tag(c.madr, c.tadr, c.qwc, tag_lo, tag_hi) != 0;
        if (end && c.qwc == 0) { dmac_finish(4); return false; }
    }
    dma_read(*this, c.madr, lo, hi);
    c.madr += 16;
    if (--c.qwc == 0) {
        // CHCR.TAG still holds the current tag, also after a stop and restart.
        const u32 id = (c.chcr >> 28) & 7u;
        const bool irq_end = (c.chcr & CHCR_TIE) && (c.chcr & 0x80000000u);
        if (!chain || id == 0 || id == 7 || irq_end) dmac_finish(4);
    }
    return true;
}

void System::ipu_dma_drain() {
    DmacChannel& c = dmac[3];
    if (!(c.chcr & CHCR_STR) || !(d_ctrl & 1) || (d_enable_w & 0x10000u)) return;
    u64 lo, hi;
    while (c.qwc && ipu_out_pop(lo, hi)) {
        bus.write128(dma_phys(c.madr), lo, hi);
        c.madr += 16;
        c.qwc--;
    }
    if (!c.qwc) dmac_finish(3);
}

void System::dmac_run_channel(int ch) {
    if (ch < 0 || ch >= 10) return;
    if (ch == 3 || ch == 4) { ipu_pump(); return; }
    DmacChannel& c = dmac[ch];
    if (!(c.chcr & CHCR_STR)) return;
    if (!(d_ctrl & 1)) return;  // DMA master disabled

    DmaContext ctx(*this, ch);
    u32 mod = (c.chcr >> 2) & 3;
    u32 madr = c.madr;
    bool done = false;

    if (mod == 0) {  // normal
        u32 qwc = c.qwc & 0xFFFF;
        ctx.transfer_data(madr, qwc);
        madr += qwc * 16;
        c.qwc = 0;
        done = true;
    } else if (mod == 2) {  // interleaved: model as normal transfer of QWC
        u32 qwc = c.qwc & 0xFFFF;
        ctx.transfer_data(madr, qwc);
        madr += qwc * 16;
        c.qwc = 0;
        done = true;
    } else {  // chain (mod == 1, or 3 treated as chain)
        u32 tadr = c.tadr;
        u32 guard = 0;
        while (!done && guard++ < 4096) {
            u64 tag_lo = 0, tag_hi = 0;
            dma_read(*this, tadr, tag_lo, tag_hi);
            u32 qwc = 0;
            bool end = ctx.process_tag(madr, tadr, qwc, tag_lo, tag_hi) != 0;
            static int dbg_c2 = 0;
            if (ch == 2 && dbg_c2 < 48) {
                dbg_c2++;
                std::fprintf(stderr, "[dbgdma2] tadr=%08x madr=%08x qwc=%x tag=%016llx %016llx\n",
                             tadr, madr, qwc, (unsigned long long)tag_lo, (unsigned long long)tag_hi);
            }
            if (c.chcr & CHCR_TTE) ctx.transfer_tag_hi(tag_hi);
            ctx.transfer_data(madr, qwc);
            madr += qwc * 16;
            if (end) done = true;
        }
        if (guard >= 4096) {
            logf("[dma] channel %d: chain tag loop limit reached (tadr=%08x)\n", ch, tadr);
            done = true;
        }
        c.tadr = tadr;
        c.qwc = 0;
        c.madr = madr;
    }

    if (mod == 0 || mod == 2) {
        c.madr = madr;
    }
    // Transfer-complete interrupt condition.
    if (ctx.tag_irq || (c.chcr & CHCR_TIE)) c.chcr |= CHCR_TIE;
    dmac_finish(ch);
}

u32 System::dmac_read(u32 off) {
    if (off >= 0x6000u) {
        switch (off - 0x6000u) {
            case 0x00: return d_ctrl;
            case 0x10: return d_stat;
            case 0x20: return d_pcr;
            case 0x30: return d_sqwc;
            case 0x40: return d_rbsr;
            case 0x50: return d_rbor;
            case 0x60: return d_stadr;
            default: return 0;
        }
    }
    for (int ch = 0; ch < 10; ch++) {
        u32 base = kChBase[ch];
        if (off < base || off >= base + 0x100) continue;
        u32 reg = off - base;
        DmacChannel& c = dmac[ch];
        switch (reg & ~3u) {
            case 0x00: return c.chcr;
            case 0x10: return c.madr;
            case 0x20: return c.qwc;
            case 0x30: return c.tadr;
            case 0x40: return c.asr0;
            case 0x50: return c.asr1;
            case 0x80: return c.sadr;
            default: return 0;
        }
    }
    return 0;
}

void System::dmac_write(u32 off, u32 v) {
    if (off >= 0x6000u) {
        switch (off - 0x6000u) {
            case 0x00: {
                d_ctrl = v;
                if (d_ctrl & 1) {
                    for (int ch = 0; ch < 10; ch++) {
                        if (dmac[ch].chcr & CHCR_STR) dmac_run_channel(ch);
                    }
                }
                break;
            }
            case 0x10: {
                // Status bits: write 1 to clear. Mask bits: write 1 to toggle.
                d_stat &= ~(v & 0x3FFu);
                u32 toggle = ((v >> 16) & 0x3FFu) << 16;
                d_stat ^= toggle;
                break;
            }
            case 0x20: d_pcr = v; break;
            case 0x30: d_sqwc = v; break;
            case 0x40: d_rbsr = v; break;
            case 0x50: d_rbor = v; break;
            case 0x60: d_stadr = v; break;
            default: break;
        }
        return;
    }
    for (int ch = 0; ch < 10; ch++) {
        u32 base = kChBase[ch];
        if (off < base || off >= base + 0x100) continue;
        u32 reg = off - base;
        DmacChannel& c = dmac[ch];
        switch (reg & ~3u) {
            case 0x00: {
                bool start = (v & CHCR_STR) != 0;
                if (start && (c.chcr & CHCR_STR)) {
                    // Already running: ignore updates while busy.
                    break;
                }
                c.chcr = v;
                if (start) dmac_run_channel(ch);
                break;
            }
            case 0x10: c.madr = v; break;
            case 0x20: c.qwc = v & 0xFFFF; break;
            case 0x30: c.tadr = v; break;
            case 0x40: c.asr0 = v; break;
            case 0x50: c.asr1 = v; break;
            case 0x80: c.sadr = v & 0x3FFF; break;
            default: break;
        }
        return;
    }
}
