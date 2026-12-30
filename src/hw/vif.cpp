// Vector Interface units (VIF0 / VIF1): register file, word-stream command
// decoder, UNPACK decompressor and MPG/DIRECT direct paths.
//
// The VIF is modelled as a stream of 32-bit words (as on real hardware and in
// PCSX2): commands are one word, data phases consume a whole number of words.
// UNPACK data is accumulated in a buffer and decompressed once the complete
// data block has arrived.
#include "../system.h"
#include <algorithm>

namespace {

// Bytes of source data per vector for each UNPACK format (VN/VL nibble).
const u8 kGsize[16] = {
    4, 2, 1, 0,     // S-32, S-16, S-8, -
    8, 4, 2, 0,     // V2-32, V2-16, V2-8, -
    12, 6, 3, 0,    // V3-32, V3-16, V3-8, -
    16, 8, 4, 2,    // V4-32, V4-16, V4-8, V4-5
};

inline u32 rd32le(const u8* p) { return (u32)p[0] | ((u32)p[1] << 8) | ((u32)p[2] << 16) | ((u32)p[3] << 24); }
inline u16 rd16le(const u8* p) { return (u16)((u32)p[0] | ((u32)p[1] << 8)); }
inline void wr32le(u8* p, u32 v) { p[0] = (u8)v; p[1] = (u8)(v >> 8); p[2] = (u8)(v >> 16); p[3] = (u8)(v >> 24); }

void vif_irq(Vif& v, int idx, System& s) {
    v.stat |= (1u << 11);   // INT
    v.state = Vif::ST_CMD;
    if (!(v.err & 1)) {     // MII masks the interrupt
        v.stat |= (1u << 10);  // VIS
        s.intc_raise(4 + idx);
    }
}

// MSCAL/MSCALF/MSCNT latch ITOP and TOP for the program and swap the VU1 double buffer.
void vif_start_vu1(Vif& v) {
    v.itop = v.itops;
    v.top = v.tops;
    v.stat ^= 1u << 7;  // DBF
    v.tops = (v.stat & (1u << 7)) ? (v.base + v.ofst) & 0x3FFu : v.base;
}

// Decode one source item (gsize bytes) into four raw 32-bit components.
void decode_item(const u8* src, u32 gsize, u32 fmt, bool uns, u32 out[4]) {
    int vn = (int)((fmt >> 2) & 3);
    int vl = (int)(fmt & 3);
    out[0] = out[1] = out[2] = out[3] = 0;

    if (vn == 3 && vl == 3) {  // V4-5
        u32 d = rd16le(src);
        out[0] = (d & 0x1F) << 3;
        out[1] = ((d >> 5) & 0x1F) << 3;
        out[2] = ((d >> 10) & 0x1F) << 3;
        out[3] = ((d >> 15) & 1) << 7;
        return;
    }

    auto comp = [&](int i) -> u32 {
        const u8* p = src + (size_t)i * (vl == 0 ? 4u : vl == 1 ? 2u : 1u);
        switch (vl) {
            case 0: return rd32le(p);
            case 1: {
                u16 v = rd16le(p);
                return uns ? (u32)v : (u32)(s32)(s16)v;
            }
            default: {
                u8 v = p[0];
                return uns ? (u32)v : (u32)(s32)(s8)v;
            }
        }
    };

    switch (vn) {
        case 0: {  // S
            u32 v = comp(0);
            out[0] = out[1] = out[2] = out[3] = v;
            break;
        }
        case 1: {  // V2: hardware writes x,y,x,y
            u32 x = comp(0), y = comp(1);
            out[0] = x; out[1] = y; out[2] = x; out[3] = y;
            break;
        }
        case 2: {  // V3 (behaves as V4 with indeterminate W)
            out[0] = comp(0); out[1] = comp(1); out[2] = comp(2); out[3] = 0;
            break;
        }
        default: {  // V4
            out[0] = comp(0); out[1] = comp(1); out[2] = comp(2); out[3] = comp(3);
            break;
        }
    }
    (void)gsize;
}

}  // namespace

void System::vif_reset(int idx) {
    if (idx < 0 || idx > 1) return;
    vif[idx] = Vif{};
    vif[idx].cycle = 0x0101;  // sane default; normal code writes STCYCL anyway
}

void System::vif_reset_regs(int idx) {
    // FBRST RST: reset internal state and most registers, preserving ROW/COL.
    Vif& v = vif[idx];
    u32 r[4], c[4];
    for (int i = 0; i < 4; i++) { r[i] = v.row[i]; c[i] = v.col[i]; }
    v = Vif{};
    v.cycle = 0x0101;
    for (int i = 0; i < 4; i++) { v.row[i] = r[i]; v.col[i] = c[i]; }
}

u32 System::vif_read(int idx, u32 off) {
    if (idx < 0 || idx > 1) return 0;
    const Vif& v = vif[idx];
    switch (off & ~0xFu) {
        case 0x000: return v.stat & ~3u;  // VPS=0 (idle) in our synchronous model
        case 0x020: return v.err;
        case 0x030: return v.mark;
        case 0x040: return v.cycle;
        case 0x050: return v.mode;
        case 0x060: return v.num;
        case 0x070: return v.mask;
        case 0x080: return v.code;
        case 0x090: return v.itops;
        case 0x0A0: return idx ? v.base : 0;
        case 0x0B0: return idx ? v.ofst : 0;
        case 0x0C0: return idx ? v.tops : 0;
        case 0x0D0: return v.itop;
        case 0x0E0: return idx ? v.top : 0;
        case 0x0F0: return v.mskpath3;
        case 0x100: return v.row[0];
        case 0x110: return v.row[1];
        case 0x120: return v.row[2];
        case 0x130: return v.row[3];
        case 0x140: return v.col[0];
        case 0x150: return v.col[1];
        case 0x160: return v.col[2];
        case 0x170: return v.col[3];
        default: return 0;
    }
}

void System::vif_write(int idx, u32 off, u32 val) {
    if (idx < 0 || idx > 1) return;
    Vif& v = vif[idx];
    switch (off & ~0xFu) {
        case 0x000:
            // Only FDR (bit 23, VIF1 FIFO direction) is writable in STAT.
            if (idx == 1) v.stat = (v.stat & ~(1u << 23)) | (val & (1u << 23));
            break;
        case 0x010: {  // FBRST
            if (val & 0x1) vif_reset_regs(idx);
            if (val & 0x2) v.stat |= (1u << 9);    // FBK -> VFS
            if (val & 0x4) v.stat |= (1u << 8);    // STP -> VSS
            if (val & 0x8) {
                v.stat &= ~0x3F00u;                // STC clears stall/irq flags
                // Re-kick any DMA waiting on the unit (we are synchronous).
            }
            break;
        }
        case 0x020: v.err = val & 7u; break;
        case 0x030: v.mark = val & 0xFFFFu; v.stat &= ~(1u << 6); break;
        case 0x040: v.cycle = val & 0xFFFFu; break;
        case 0x050: v.mode = val & 3u; break;
        case 0x060: break;  // NUM is read-only
        case 0x070: v.mask = val; break;
        case 0x080: break;  // CODE read-only
        case 0x090: break;  // ITOPS read-only
        case 0x0A0: if (idx == 1) v.base = val & 0x3FFu; break;
        case 0x0B0: if (idx == 1) v.ofst = val & 0x3FFu; break;
        case 0x0C0: if (idx == 1) v.tops = val & 0x3FFu; break;
        case 0x0D0: v.itop = val & 0x3FFu; break;
        case 0x0E0: if (idx == 1) v.top = val & 0x3FFu; break;
        case 0x0F0: v.mskpath3 = val & 1u; break;
        case 0x100: v.row[0] = val; break;
        case 0x110: v.row[1] = val; break;
        case 0x120: v.row[2] = val; break;
        case 0x130: v.row[3] = val; break;
        case 0x140: v.col[0] = val; break;
        case 0x150: v.col[1] = val; break;
        case 0x160: v.col[2] = val; break;
        case 0x170: v.col[3] = val; break;
        default: break;
    }
}

void System::vif_push128(int idx, u64 lo, u64 hi) {
    vif_push32(idx, (u32)lo);
    vif_push32(idx, (u32)(lo >> 32));
    vif_push32(idx, (u32)hi);
    vif_push32(idx, (u32)(hi >> 32));
}

// Run the UNPACK decompressor over the accumulated data buffer.
static void vif_unpack_run(System& s, int idx, Vif& v) {
    u32 fmt = v.unpack_fmt & 0xFu;
    u32 gsize = kGsize[fmt];
    if (!gsize) return;

    u8* mem = s.vu_data_mem(idx);
    u32 mem_size = s.vu_mem_size(idx, false);
    u32 mem_mask = mem_size - 16;

    u32 addr = v.unpack_addr & mem_mask;
    u32 cl = v.unpack_cl;
    u32 wl = v.unpack_wl;
    if (wl == 0) wl = 256;
    bool fill = cl < wl;

    u32 src_len = v.data_have;
    if (src_len > sizeof(v.data_buf)) src_len = (u32)sizeof(v.data_buf);

    u32 items_per_cycle = fill ? (cl ? cl : 1) : 1;
    u32 item_pos = 0;
    u32 cur_item_off = 0;
    u32 count = v.unpack_count;
    u32 mask = v.mask;
    bool do_mask = v.unpack_mask;
    u32 mode = v.mode & 3u;

    for (u32 i = 0; i < count; i++) {
        u32 slot = i % wl;  // position within the write cycle
        u32 item_off;
        if (fill) {
            if (slot < cl) {
                item_off = item_pos++ * gsize;
                cur_item_off = item_off;
            } else {
                item_off = cur_item_off;  // fill: repeat last consumed item
            }
        } else {
            item_off = i * gsize;
            cur_item_off = item_off;
        }
        (void)items_per_cycle;

        // Build the source item (zero padded past the end of the buffer).
        u8 tmp[16];
        memset(tmp, 0, sizeof(tmp));
        if (item_off < src_len) {
            u32 n = src_len - item_off;
            if (n > gsize) n = gsize;
            if (n > sizeof(tmp)) n = sizeof(tmp);
            memcpy(tmp, v.data_buf + item_off, n);
        }

        u32 raw[4];
        decode_item(tmp, gsize, fmt, v.unpack_uns, raw);

        u32 dest[4] = {0, 0, 0, 0};
        bool keep[4] = {false, false, false, false};
        u32 clp = slot < 3 ? slot : 3;
        for (int c = 0; c < 4; c++) {
            int n = 0;
            if (do_mask) {
                u32 shift = (slot < 3 ? slot : 3) * 8 + (u32)c * 2;
                n = (int)((mask >> shift) & 3u);
            }
            if (n == 0) {
                switch (mode) {
                    case 1: dest[c] = raw[c] + v.row[c]; break;
                    case 2: v.row[c] = v.row[c] + raw[c]; dest[c] = v.row[c]; break;
                    case 3: v.row[c] = raw[c]; dest[c] = raw[c]; break;
                    default: dest[c] = raw[c]; break;
                }
            } else if (n == 1) {
                dest[c] = v.row[c];
            } else if (n == 2) {
                dest[c] = v.col[clp];
            } else {
                keep[c] = true;
            }
        }

        u8* dst = mem + (addr & mem_mask);
        for (int c = 0; c < 4; c++) {
            if (!keep[c]) wr32le(dst + c * 4, dest[c]);
        }

        addr += 16;
        if (fill) {
            addr &= mem_mask;
        } else {
            if ((i + 1) % wl == 0) {
                if (cl > wl) addr += (cl - wl) * 16;
                addr &= mem_mask;
            }
        }
    }
}

void System::vif_push32(int idx, u32 w) {
    if (idx < 0 || idx > 1) return;
    Vif& v = vif[idx];

    switch (v.state) {
        case Vif::ST_UNPACK: {
            // Accumulate raw bytes of the UNPACK data block.
            if (v.data_have + 4 <= sizeof(v.data_buf)) {
                wr32le(v.data_buf + v.data_have, w);
            }
            v.data_have += 4;
            v.data_pos++;
            if (--v.data_left == 0) {
                vif_unpack_run(*this, idx, v);
                v.data_have = 0;
                v.state = Vif::ST_CMD;
                v.num = 0;
                if (v.cmd & 0x80000000u) {
                    v.cmd &= 0x7FFFFFFFu;
                    vif_irq(v, idx, *this);
                }
            }
            return;
        }
        case Vif::ST_MPG: {
            u32 mask = idx ? 0x3FFFu : 0xFFFu;
            u32 off = (v.mpg_addr + v.data_pos * 4) & mask;
            u8* mem = vu_code_mem(idx);
            mem[off] = (u8)w;
            mem[(off + 1) & mask] = (u8)(w >> 8);
            mem[(off + 2) & mask] = (u8)(w >> 16);
            mem[(off + 3) & mask] = (u8)(w >> 24);
            v.data_pos++;
            if (--v.data_left == 0) {
                v.state = Vif::ST_CMD;
                v.num = 0;
                if (v.cmd & 0x80000000u) {
                    v.cmd &= 0x7FFFFFFFu;
                    vif_irq(v, idx, *this);
                }
            }
            return;
        }
        case Vif::ST_DIRECT: {
            u32 pos = v.data_pos & 3u;
            v.direct_words[pos] = w;
            v.data_pos++;
            if (pos == 3) {
                // DIRECT transfers 128-bit quadwords in memory order: the first
                // two 32-bit words form the low 64 bits, the next two the high 64.
                if (idx == 1) {
                    u64 lo = (u64)v.direct_words[0] | ((u64)v.direct_words[1] << 32);
                    u64 hi = (u64)v.direct_words[2] | ((u64)v.direct_words[3] << 32);
                    gif_push_qword(lo);
                    gif_push_qword(hi);
                }
            }
            if (--v.data_left == 0) {
                v.state = Vif::ST_CMD;
                if (v.cmd & 0x80000000u) {
                    v.cmd &= 0x7FFFFFFFu;
                    vif_irq(v, idx, *this);
                }
            }
            return;
        }
        case Vif::ST_ROW:
        case Vif::ST_COL: {
            v.row_words[v.data_pos & 3u] = w;
            v.data_pos++;
            if (--v.data_left == 0) {
                u32* dst = (v.state == Vif::ST_ROW) ? v.row : v.col;
                for (int i = 0; i < 4; i++) dst[i] = v.row_words[i];
                v.state = Vif::ST_CMD;
                if (v.cmd & 0x80000000u) {
                    v.cmd &= 0x7FFFFFFFu;
                    vif_irq(v, idx, *this);
                }
            }
            return;
        }
        case Vif::ST_STMASK: {
            v.mask = w;
            v.state = Vif::ST_CMD;
            if (v.cmd & 0x80000000u) {
                v.cmd &= 0x7FFFFFFFu;
                vif_irq(v, idx, *this);
            }
            return;
        }
        default: break;
    }

    // ---- Command phase: one 32-bit VIFcode ----
    v.cmd = w;
    v.code = w;
    u32 cmdbyte = (w >> 24) & 0xFFu;
    u32 op = cmdbyte & 0x7Fu;
    u32 num = (w >> 16) & 0xFFu;
    u32 imm = w & 0xFFFFu;
    bool has_irq = (cmdbyte & 0x80u) != 0;

    auto finish = [&]() {
        if (has_irq) vif_irq(v, idx, *this);
    };

    // UNPACK: 0x60-0x7F (low nibble = format, bit 4 = masking)
    if (op >= 0x60) {
        u32 fmt = op & 0xFu;
        u32 gsize = kGsize[fmt];
        if (!gsize) {
            v.stat |= (1u << 13);  // ER1 invalid command
            finish();
            return;
        }
        u32 nvec = num ? num : 256u;
        u32 cl = v.cycle & 0xFFu;
        u32 wl = (v.cycle >> 8) & 0xFFu;
        if (cl == 0 && wl == 0) { cl = 1; wl = 1; }
        if (wl == 0) wl = 256;
        bool fill = cl < wl;
        u32 items = fill ? (cl * (nvec / wl) + std::min(nvec % wl, cl)) : nvec;
        u32 words = (items * gsize + 3) / 4;

        u32 addr = imm;
        if (idx == 1 && (imm & 0x8000u)) addr = (addr + v.tops) & 0x3FFu;
        v.unpack_fmt = fmt;
        v.unpack_addr = (addr << 4) & (idx ? 0x3FF0u : 0xFF0u);
        v.unpack_count = nvec;
        v.unpack_items = items;
        v.unpack_mask = (op & 0x10u) != 0;
        v.unpack_uns = (imm & 0x4000u) != 0;
        v.unpack_cl = cl;
        v.unpack_wl = wl;
        v.num = num;
        v.data_left = words;
        v.data_pos = 0;
        v.data_total = words;
        v.data_have = 0;
        if (words == 0) {
            finish();
            return;
        }
        v.state = Vif::ST_UNPACK;
        return;
    }

    switch (op) {
        case 0x00:  // NOP
            break;
        case 0x01:  // STCYCL
            v.cycle = imm;
            break;
        case 0x02:  // OFFSET (VIF1)
            if (idx == 1) {
                v.ofst = imm & 0x3FFu;
                v.stat &= ~(1u << 7);  // DBF = 0
                v.tops = v.base;
            }
            break;
        case 0x03:  // BASE (VIF1)
            if (idx == 1) v.base = imm & 0x3FFu;
            break;
        case 0x04:  // ITOP
            v.itops = imm & 0x3FFu;
            break;
        case 0x05:  // STMOD
            v.mode = imm & 3u;
            break;
        case 0x06:  // MSKPATH3 (VIF1)
            if (idx == 1) v.mskpath3 = (imm >> 15) & 1u;
            break;
        case 0x07:  // MARK
            v.mark = imm;
            v.stat |= (1u << 6);  // MRK
            break;
        case 0x10:  // FLUSHE
        case 0x11:  // FLUSH
        case 0x13:  // FLUSHA
            break;  // VU runs synchronously; nothing to wait for
        case 0x14:  // MSCAL
        case 0x15:  // MSCALF
            if (idx == 1) {
                v.stat |= (1u << 2);  // VEW
                vif_start_vu1(v);
                vu_exec_micro(1, imm & 0xFFFFu, 0);
                v.stat &= ~(1u << 2);
            }
            break;
        case 0x17:  // MSCNT
            if (idx == 1) {
                v.stat |= (1u << 2);
                vif_start_vu1(v);
                vu_exec_micro(1, 0xFFFFFFFFu, 0);
                v.stat &= ~(1u << 2);
            }
            break;
        case 0x20:  // STMASK (next word)
            v.data_left = 1;
            v.data_pos = 0;
            v.state = Vif::ST_STMASK;
            return;
        case 0x30:  // STROW (next 4 words)
        case 0x31:  // STCOL (next 4 words)
            v.data_left = 4;
            v.data_pos = 0;
            v.state = (op == 0x30) ? Vif::ST_ROW : Vif::ST_COL;
            return;
        case 0x4A: {  // MPG
            u32 words = num ? (u32)num * 2u : 512u;
            u32 addr = (imm * 8u) & (idx ? 0x3FFFu : 0xFFFu);
            v.mpg_addr = addr;
            v.data_left = words;
            v.data_pos = 0;
            v.data_total = words;
            v.num = num;
            v.state = Vif::ST_MPG;
            return;
        }
        case 0x50:  // DIRECT (VIF1)
        case 0x51: {  // DIRECTHL (VIF1)
            u32 qwords = imm ? imm : 65536u;
            v.data_left = qwords * 4u;
            v.data_pos = 0;
            v.data_total = v.data_left;
            v.state = Vif::ST_DIRECT;
            return;
        }
        default:
            v.stat |= (1u << 13);  // ER1 invalid command
            break;
    }
    finish();
}

void System::vif_process(int idx) {
    // The decoder is driven synchronously by vif_push32(); nothing buffered.
    (void)idx;
}
