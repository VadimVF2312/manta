// GIF (Graphics Interface): register block and packet/tag decoder.
// Accepts a stream of 64-bit qwords (from GIF DMA, VIF DIRECT, VU XGKICK or
// EE writes to the GIF FIFO) and dispatches GS register writes.
#include "../system.h"

namespace {

inline void gif_finish_packet(Gif& g) {
    g.in_packet = false;
    g.have_data_lo = false;
    g.reg_pos = 0;
    g.loop_left = 0;
    g.cnt = 0;
    g.stat &= ~0x00000E00u;  // path idle
    g.stat &= ~(1u << 9);
}

// Handle one 128-bit PACKED data quadword for register descriptor `reg`.
void gif_packed_write(System& s, u32 reg, const u32 w[4]) {
    if (s.gs.frame_count >= 196 && s.gs.frame_count <= 203 && reg != 0x0E)
        s.logf("[gif] PK f=%llu reg=%02x w=%08x %08x %08x %08x\n",
               (unsigned long long)s.gs.frame_count, reg, w[0], w[1], w[2], w[3]);
    switch (reg) {
        case 0x0:  // PRIM
            s.gs_write_reg(0x00, w[0] & 0x7FFu);
            break;
        case 0x1: {  // RGBAQ (Q unchanged)
            u64 q = s.gs.rgbaq & 0xFFFFFFFF00000000ull;
            u64 rgba = (u64)(w[0] & 0xFFu) | ((u64)(w[1] & 0xFFu) << 8) |
                       ((u64)(w[2] & 0xFFu) << 16) | ((u64)(w[3] & 0xFFu) << 24);
            s.gs_write_reg(0x01, rgba | q);
            break;
        }
        case 0x2: {  // STQ: S=w0, T=w1, Q=w2
            u64 st = (u64)w[0] | ((u64)w[1] << 32);
            s.gs_write_reg(0x02, st);
            u64 q = (u64)w[2] << 32;
            s.gs_write_reg(0x01, (s.gs.rgbaq & 0xFFFFFFFFull) | q);
            break;
        }
        case 0x3: {  // UV: U=w0[13:0], V=w1[13:0]
            u64 uv = (u64)(w[0] & 0x3FFFu) | ((u64)(w[1] & 0x3FFFu) << 32);
            s.gs_write_reg(0x03, uv);
            break;
        }
        case 0x4: {  // XYZF2 / XYZF3
            u32 x = w[0] & 0xFFFFu;
            u32 y = w[1] & 0xFFFFu;
            u32 z = (w[2] >> 4) & 0xFFFFFFu;
            u32 f = (w[3] >> 4) & 0xFFu;
            bool disable = ((w[3] >> 15) & 1u) != 0;
            u64 data = (u64)x | ((u64)y << 16) | ((u64)z << 32) | ((u64)f << 56);
            s.gs_write_reg(disable ? 0x0C : 0x04, data);
            break;
        }
        case 0x5: {  // XYZ2 / XYZ3
            u32 x = w[0] & 0xFFFFu;
            u32 y = w[1] & 0xFFFFu;
            u32 z = w[2];
            bool disable = ((w[3] >> 15) & 1u) != 0;
            u64 data = (u64)x | ((u64)y << 16) | ((u64)z << 32);
            s.gs_write_reg(disable ? 0x0D : 0x05, data);
            break;
        }
        case 0x0A: {  // FOG (F is in bits 100-107 = w3 bits 4-11)
            u64 f = (w[3] >> 4) & 0xFFu;
            s.gs_write_reg(0x0A, f);
            break;
        }
        case 0x0E: {  // A+D: data = w0,w1 ; register address = w2[7:0]
            u64 data = (u64)w[0] | ((u64)w[1] << 32);
            u32 addr = w[2] & 0xFFu;
            if (s.gs.frame_count >= 196 && s.gs.frame_count <= 203)
                s.logf("[gif] AD f=%llu addr=%02x data=%016llx w2=%08x w3=%08x\n",
                       (unsigned long long)s.gs.frame_count, addr,
                       (unsigned long long)data, w[2], w[3]);
            if (addr != 0x0F) s.gs_write_reg(addr, data);
            break;
        }
        case 0x0F:  // NOP
            break;
        default: {
            u64 data = (u64)w[0] | ((u64)w[1] << 32);
            s.gs_write_reg(reg, data);
            break;
        }
    }
}

}  // namespace

void System::gif_reset() {
    gif = Gif{};
    gif.stat = 0;
}

void System::gif_tag(u64 lo, u64 hi) {
    Gif& g = gif;
    g.tag[0] = (u32)lo;
    g.tag[1] = (u32)(lo >> 32);
    g.tag[2] = (u32)hi;
    g.tag[3] = (u32)(hi >> 32);

    g.nloop = (u32)(lo & 0x7FFFu);
    g.eop = (u32)((lo >> 15) & 1u);
    g.pre = (u32)((lo >> 46) & 1u);
    g.prim = (u32)((lo >> 47) & 0x7FFu);
    g.flg = (u32)((lo >> 58) & 3u);
    g.nreg = (u32)((lo >> 60) & 0xFu);
    if (g.nreg == 0) g.nreg = 16;

    for (int i = 0; i < 16; i++) g.reg_list[i] = (u32)((hi >> (i * 4)) & 0xFu);
    if (gs.frame_count >= 196 && gs.frame_count <= 203)
        logf("[gif] tag f=%llu nloop=%u eop=%u pre=%u prim=%03x flg=%u nreg=%u regs=%016llx\n",
             (unsigned long long)gs.frame_count, g.nloop, g.eop, g.pre, g.prim, g.flg, g.nreg,
             (unsigned long long)hi);

    // The GS Q register is initialised to 1.0f when a GIFtag is read.
    gs.rgbaq = (gs.rgbaq & 0xFFFFFFFFull) | (0x3F800000ull << 32);

    g.have_data_lo = false;
    g.reg_pos = 0;
    g.in_packet = false;
    g.cnt = g.nloop;

    if (g.nloop == 0) {
        // NLOOP == 0: all fields except EOP are ignored.
        gif_finish_packet(g);
        return;
    }

    if (g.pre) gs_write_reg(0x00, g.prim & 0x7FFu);

    if (g.flg == 0 || g.flg == 1) {
        g.loop_left = g.nloop;
        g.in_packet = true;
        g.stat |= (1u << 9) | (3u << 10);  // output active, PATH3
    } else {
        // IMAGE: NLOOP 128-bit quadwords = 2*NLOOP 64-bit qwords, each is a HWREG write.
        g.loop_left = g.nloop * 2;
        g.in_packet = true;
        g.stat |= (1u << 9) | (3u << 10);
    }
}

void System::gif_push_qword(u64 q) {
    Gif& g = gif;

    if (g.drop_qword) {
        g.drop_qword = false;
        return;
    }

    if (!g.in_packet) {
        if (!g.have_tag_lo) {
            g.tag_lo = q;
            g.have_tag_lo = true;
            return;
        }
        g.have_tag_lo = false;
        gif_tag(g.tag_lo, q);
        return;
    }

    switch (g.flg) {
        case 0: {  // PACKED: two qwords per register slot
            if (!g.have_data_lo) {
                g.data_lo = q;
                g.have_data_lo = true;
                return;
            }
            u32 w[4] = {(u32)g.data_lo, (u32)(g.data_lo >> 32), (u32)q, (u32)(q >> 32)};
            g.have_data_lo = false;
            u32 reg = g.reg_list[g.reg_pos & 15];
            gif_packed_write(*this, reg, w);
            g.reg_pos++;
            if (g.reg_pos >= (int)g.nreg) {
                g.reg_pos = 0;
                if (g.loop_left) g.loop_left--;
                g.cnt = g.loop_left;
                if (g.loop_left == 0) gif_finish_packet(g);
            }
            break;
        }
        case 1: {  // REGLIST: one doubleword per register
            u32 reg = g.reg_list[g.reg_pos & 15];
            gif_reg_write(reg, q);
            g.reg_pos++;
            if (g.reg_pos >= (int)g.nreg) {
                g.reg_pos = 0;
                if (g.loop_left) g.loop_left--;
                g.cnt = g.loop_left;
                if (g.loop_left == 0) {
                    bool odd = ((g.nreg * g.nloop) & 1u) != 0;
                    gif_finish_packet(g);
                    if (odd) g.drop_qword = true;  // trailing pad half-quadword
                }
            }
            break;
        }
        default: {  // IMAGE / IMAGE2: one 64-bit HWREG write per qword
            gs_write_reg(0x54, q);
            if (g.loop_left) g.loop_left--;
            if (g.loop_left == 0) gif_finish_packet(g);
            break;
        }
    }
}

void System::gif_reg_write(u32 reg, u64 data) {
    if (gs.frame_count >= 196 && gs.frame_count <= 203)
        logf("[gif] RL f=%llu reg=%02x data=%016llx\n",
             (unsigned long long)gs.frame_count, reg & 0xFFu, (unsigned long long)data);
    gs_write_reg(reg & 0xFFu, data);
}

u32 System::gif_read(u32 off) {
    switch (off & ~0xFu) {
        case 0x000: return gif.ctrl;
        case 0x010: return gif.mode;
        case 0x020: return gif.stat;
        case 0x040: return gif.tag[0];
        case 0x050: return gif.tag[1];
        case 0x060: return gif.tag[2];
        case 0x070: return gif.tag[3];
        case 0x080: return gif.cnt;
        case 0x090: return gif.p3cnt;
        case 0x0A0: return gif.p3tag;
        default: return 0;
    }
}

void System::gif_write(u32 off, u32 v) {
    switch (off & ~0xFu) {
        case 0x000:  // GIF_CTRL
            if (v & 1u) {
                gif_reset();
            } else {
                gif.ctrl = v & ~1u;
                if (v & 0x8u) gif.stat |= (1u << 3);   // temporary stop
                else gif.stat &= ~(1u << 3);
            }
            break;
        case 0x010:  // GIF_MODE
            gif.mode = v & 0x5u;
            if (v & 1u) gif.stat |= (1u << 0); else gif.stat &= ~(1u << 0);
            if (v & 4u) gif.stat |= (1u << 2); else gif.stat &= ~(1u << 2);
            break;
        default:
            break;
    }
}
