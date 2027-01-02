// Software SPU2 core.
//
// Adapted from PS2 Web Recomp (runtime/src/iop/spu2.cpp):
//   Copyright (c) 2026 Samir Nuri
//   MIT License (see third_party/ps2-web-recomp/LICENSE)
// Modified for Manta: byte-addressed register API, host-to-SPU voice transfers,
// vblank-driven rendering, IRQ callback and streaming WAV dump.
#include "audio.h"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <vector>

namespace audio {
namespace {

constexpr u32 kRamWords = 1u << 20;
constexpr u32 kRamMask = kRamWords - 1;
constexpr unsigned kBatch = 32;
constexpr unsigned kRingWords = 0x200;

enum Phase { kOff, kAttack, kDecay, kSustain, kRelease };

struct Envelope {
    int counter = 0;
    s32 level = 0;

    void step(int rate, bool decrease, bool exponential) {
        const int shift = rate >> 2;
        int cycles = 1 << std::max(0, shift - 11);
        if (exponential && !decrease && level > 0x6000) cycles *= 4;
        if (++counter < cycles) return;
        counter = 0;
        int delta = (decrease ? -8 + (rate & 3) : 7 - (rate & 3)) << std::max(0, 11 - shift);
        if (exponential && decrease) delta = delta * level / 0x8000;
        level = std::clamp(level + delta, 0, 0x7FFF);
    }
};

struct Voice {
    u16 voll = 0, volr = 0, pitch = 0, adsr1 = 0, adsr2 = 0;
    Envelope vol[2];
    u32 ssa = 0, lsax = 0, next = 0, block[2] = {};
    bool block_end[2] = {};
    bool lsax_written = false, key_on = false, end = false;
    Phase phase = kOff;
    Envelope env;
    s16 buffer[56] = {};
    s32 s1 = 0, s2 = 0;
    u32 position = 0;
};

struct Core {
    Voice voices[24];
    u16 attr = 0, admas = 0;
    u32 irqa = 0x800u, tsa = 0;
    u16 mvol[2] = {0x3FFF, 0x3FFF}, bvol[2] = {0x7FFF, 0x7FFF}, avol[2] = {0x7FFF, 0x7FFF}, evol[2] = {};
    bool irq = false;
    u16 regs[0x200] = {};
};

// SPU2 AutoDMA (sceSdBlockTrans): streams 1024-byte blocks (512B Left + 512B Right,
// 256 stereo 16-bit PCM frames at 48 kHz) directly from IOP RAM into Core 0 / Core 1.
struct AutoDma {
    bool active = false;
    bool loop = false;
    const u8* iop_ram = nullptr;
    u32 iop_mask = 0;
    u32 iop_base = 0;
    u32 size = 0;
    u32 pos = 0;
};

std::vector<u16> g_ram(kRamWords);
Core g_cores[2];
AutoDma g_adma[2];
u16 g_spdif_out = 0, g_spdif_mode = 0, g_spdif_media = 0;
u64 g_next_tick = 0;

std::function<void(const s16*, size_t)> g_sink;
std::function<void(int)> g_irq_cb;
u32 g_pending_irq = 0;

s16 g_pending[kBatch * 2] = {};
unsigned g_pending_pos = 0, g_pending_left = 0;
Stats g_stats;

std::FILE* g_dump = nullptr;
u64 g_dump_bytes = 0;

void check_irq(u32 address, u32 words) {
    for (int c = 0; c < 2; c++) {
        Core& k = g_cores[c];
        if (!(k.attr & 0x40u) || k.irq) continue;
        if (((k.irqa - address) & kRamMask) >= words) continue;
        k.irq = true;
        g_stats.irqs++;
        g_pending_irq |= 1u << c;
    }
}

void decode_block(Voice& v, s16* out, int slot) {
    static const int kFilter[5][2] = {{0, 0}, {60, 0}, {115, -52}, {98, -55}, {122, -60}};
    const u32 at = v.next & kRamMask;
    const u16 header = g_ram[at];
    const int shift = header & 0xF, filter = std::min((header >> 4) & 0xF, 4);
    const unsigned flags = header >> 8;
    for (int i = 0; i < 28; ++i) {
        const u16 word = g_ram[(at + 1 + i / 4) & kRamMask];
        s32 sample = (s16)(((word >> ((i & 3) * 4)) & 0xF) << 12) >> shift;
        sample += (v.s1 * kFilter[filter][0] + v.s2 * kFilter[filter][1] + 32) >> 6;
        sample = std::clamp(sample, -32768, 32767);
        v.s2 = v.s1;
        v.s1 = sample;
        out[i] = (s16)sample;
    }
    v.block[slot] = at;
    v.block_end[slot] = (flags & 1u) != 0;
    if ((flags & 4u) && !v.lsax_written) v.lsax = at;
    v.next = (at + 8) & kRamMask;
    if (flags & 1u) {
        v.next = v.lsax;
        if (!(flags & 2u)) {
            v.phase = kRelease;
            v.env.level = 0;
        }
    }
}

void key_on(Voice& v) {
    v.key_on = false;
    v.lsax_written = false;
    v.end = false;
    v.next = v.ssa;
    v.s1 = v.s2 = 0;
    v.position = 0;
    v.phase = kAttack;
    v.env = Envelope{};
    decode_block(v, v.buffer, 0);
    decode_block(v, v.buffer + 28, 1);
    check_irq(v.block[0], 8);
}

void update_envelope(Voice& v) {
    Envelope& e = v.env;
    switch (v.phase) {
    case kAttack:
        e.step((v.adsr1 >> 8) & 0x7F, false, v.adsr1 & 0x8000u);
        if (e.level >= 0x7FFF) v.phase = kDecay;
        break;
    case kDecay:
        e.step(((v.adsr1 >> 4) & 0xF) << 2, true, true);
        if (e.level <= ((v.adsr1 & 0xF) + 1) * 0x800) v.phase = kSustain;
        break;
    case kSustain:
        e.step((v.adsr2 >> 6) & 0x7F, v.adsr2 & 0x4000u, v.adsr2 & 0x8000u);
        break;
    case kRelease:
        e.step((v.adsr2 & 0x1F) << 2, true, v.adsr2 & 0x20u);
        if (e.level <= 0) v.phase = kOff;
        break;
    default:
        break;
    }
}

s32 volume(u16 reg, Envelope& e) {
    if (!(reg & 0x8000u)) return (s16)(reg << 1);
    e.step(reg & 0x7F, reg & 0x2000u, reg & 0x4000u);
    return e.level;
}

s16 clamp16(s32 v) { return (s16)std::clamp(v, -32768, 32767); }

void render_voice(Voice& v, s32 (*sum)[2], s16* raw, bool& active) {
    if (v.key_on) key_on(v);
    const u32 step = std::min<u32>(v.pitch, 0x3FFF);
    const bool sweep_l = v.voll & 0x8000u, sweep_r = v.volr & 0x8000u;
    const s32 fixed_l = (s16)(v.voll << 1), fixed_r = (s16)(v.volr << 1);
    u32 position = v.position;
    for (unsigned n = 0; n < kBatch; ++n) {
        if (v.phase == kOff) break;
        active = true;
        const u32 index = position >> 12, frac = position & 0xFFFu;
        const s32 sample = (v.buffer[index] * (s32)(0x1000 - frac) + v.buffer[index + 1] * (s32)frac) >> 12;
        position += step;
        while ((position >> 12) >= 28) {
            position -= 28u << 12;
            std::memmove(v.buffer, v.buffer + 28, 28 * sizeof(s16));
            v.end |= v.block_end[0];
            v.block[0] = v.block[1];
            v.block_end[0] = v.block_end[1];
            v.position = position;
            check_irq(v.block[0], 8);
            decode_block(v, v.buffer + 28, 1);
        }
        update_envelope(v);
        const s32 out = sample * v.env.level >> 15;
        if (raw) raw[n] = clamp16(out);
        sum[n][0] += out * (sweep_l ? volume(v.voll, v.vol[0]) : fixed_l) >> 15;
        sum[n][1] += out * (sweep_r ? volume(v.volr, v.vol[1]) : fixed_r) >> 15;
    }
    v.position = position;
}

s32 master(u16 reg) { return reg & 0x8000u ? 0x7FFF : (s16)(reg << 1); }

void write_rings(int core, const s16 (*rings)[kBatch]) {
    const auto pos = (u32)(g_next_tick / (kBatch * 768u) % (kRingWords / kBatch) * kBatch);
    for (u32 r = 0; r < 8; ++r) {
        const u32 at = (r < 4 ? 0u : 0x1000u) + (u32)core * 0x800u + (r & 3u) * kRingWords + pos;
        for (unsigned n = 0; n < kBatch; ++n) g_ram[at + n] = (u16)rings[r][n];
        check_irq(at, kBatch);
    }
}

void tick_batch() {
    s16 out[kBatch * 2];
    s32 sum[2][kBatch][2] = {};
    s16 rings[2][8][kBatch] = {};
    u32 active_voices = 0;
    for (int c = 0; c < 2; ++c) {
        for (int i = 0; i < 24; ++i) {
            Voice& v = g_cores[c].voices[i];
            if (!v.key_on && v.phase == kOff) continue;
            bool active = false;
            render_voice(v, sum[c], i == 1 ? rings[c][2] : i == 3 ? rings[c][3] : nullptr, active);
            if (active) active_voices++;
        }
        // SPU2 AutoDMA (sceSdBlockTrans): 512 bytes L + 512 bytes R per 1024-byte block.
        AutoDma& ad = g_adma[c];
        if (ad.active && ad.iop_ram && ad.size >= 1024u) {
            const s32 bl = (s32)(s16)g_cores[c].bvol[0];
            const s32 br = (s32)(s16)g_cores[c].bvol[1];
            bool produced = false;
            for (unsigned n = 0; n < kBatch; ++n) {
                if (!ad.active) break;
                const u32 blk = ad.pos & ~1023u;
                const u32 idx = (ad.pos & 1023u) >> 2;
                const u32 ol = (ad.iop_base + blk + idx * 2u) & ad.iop_mask;
                const u32 or_ = (ad.iop_base + blk + 512u + idx * 2u) & ad.iop_mask;
                const s16 sl = (s16)((u16)ad.iop_ram[ol] | ((u16)ad.iop_ram[(ol + 1u) & ad.iop_mask] << 8));
                const s16 sr = (s16)((u16)ad.iop_ram[or_] | ((u16)ad.iop_ram[(or_ + 1u) & ad.iop_mask] << 8));
                sum[c][n][0] += ((s32)sl * bl) >> 15;
                sum[c][n][1] += ((s32)sr * br) >> 15;
                produced = true;
                ad.pos += 4u;
                if (ad.pos >= ad.size) {
                    if (ad.loop) ad.pos = 0;
                    else ad.active = false;
                }
            }
            if (produced) active_voices++;
        }
        // Reverb is not modelled, so the wet rings stay silent.
        for (unsigned n = 0; n < kBatch; ++n) {
            rings[c][4][n] = clamp16(sum[c][n][0]);
            rings[c][5][n] = clamp16(sum[c][n][1]);
        }
    }
    for (unsigned n = 0; n < kBatch; ++n) {
        s32 mix[2] = {};
        for (int c = 0; c < 2; ++c) {
            const s32 l = sum[c][n][0] * master(g_cores[c].mvol[0]) >> 15;
            const s32 r = sum[c][n][1] * master(g_cores[c].mvol[1]) >> 15;
            if (!c) {
                rings[1][0][n] = clamp16(l);
                rings[1][1][n] = clamp16(r);
            }
            mix[0] += l;
            mix[1] += r;
        }
        out[n * 2] = clamp16(mix[0]);
        out[n * 2 + 1] = clamp16(mix[1]);
    }
    write_rings(0, rings[0]);
    write_rings(1, rings[1]);
    g_next_tick += kBatch * 768u;
    if (active_voices) g_stats.voice_batches++;
    g_stats.active_voices = active_voices;
    std::memcpy(g_pending, out, sizeof(out));
    g_pending_pos = 0;
    g_pending_left = kBatch;

    // Deliver the SPU2 interrupt after the batch so callbacks can safely update
    // voices and registers for the next batch. Pending lines are always acknowledged
    // even when no listener is installed.
    for (int guard = 0; g_pending_irq && g_irq_cb && guard < 8; ++guard) {
        const u32 mask = g_pending_irq;
        g_pending_irq = 0;
        for (int c = 0; c < 2 && g_irq_cb; ++c)
            if (mask & (1u << c)) g_irq_cb(c);
    }
    g_pending_irq = 0;
}

u32 set_hi(u32 address, u32 v) { return ((v & 0xFu) << 16) | (address & 0xFFFFu); }
u32 set_lo(u32 address, u32 v) { return (address & 0xF0000u) | (v & 0xFFFFu); }

u32 read_voice(Core& k, u32 off) {
    if (off < 0x180u) {
        const Voice& v = k.voices[off >> 4];
        switch (off & 0xFu) {
        case 0x0: return v.voll;
        case 0x2: return v.volr;
        case 0x4: return v.pitch;
        case 0x6: return v.adsr1;
        case 0x8: return v.adsr2;
        case 0xA: return (u32)v.env.level;
        case 0xC: return (u32)v.vol[0].level;
        default: return (u32)v.vol[1].level;
        }
    }
    const Voice& v = k.voices[(off - 0x1C0u) / 12];
    const u32 nax = (v.block[0] + 1 + (v.position >> 14)) & kRamMask;
    switch ((off - 0x1C0u) % 12) {
    case 0: return v.ssa >> 16;
    case 2: return v.ssa & 0xFFFFu;
    case 4: return v.lsax >> 16;
    case 6: return v.lsax & 0xFFFFu;
    case 8: return nax >> 16;
    default: return nax & 0xFFFFu;
    }
}

void write_voice(Core& k, u32 off, u32 value) {
    if (off < 0x180u) {
        Voice& v = k.voices[off >> 4];
        switch (off & 0xFu) {
        case 0x0:
            v.voll = (u16)value;
            if (!(value & 0x8000u)) v.vol[0].level = (s16)(value << 1);
            break;
        case 0x2:
            v.volr = (u16)value;
            if (!(value & 0x8000u)) v.vol[1].level = (s16)(value << 1);
            break;
        case 0x4: v.pitch = (u16)value; break;
        case 0x6: v.adsr1 = (u16)value; break;
        case 0x8: v.adsr2 = (u16)value; break;
        case 0xA: v.env.level = (s16)value; break;
        default: break;
        }
        return;
    }
    Voice& v = k.voices[(off - 0x1C0u) / 12];
    switch ((off - 0x1C0u) % 12) {
    case 0: v.ssa = set_hi(v.ssa, value); break;
    case 2: v.ssa = set_lo(v.ssa, value); break;
    case 4: v.lsax = set_hi(v.lsax, value); v.lsax_written = true; break;
    case 6: v.lsax = set_lo(v.lsax, value); v.lsax_written = true; break;
    case 8: v.next = set_hi(v.next, value); break;
    default: v.next = set_lo(v.next, value); break;
    }
}

void key(Core& k, u32 mask, bool on) {
    for (int i = 0; i < 24; ++i) {
        if (!(mask & (1u << i))) continue;
        Voice& v = k.voices[i];
        if (on) v.key_on = true;
        else if (v.key_on) v.key_on = false;
        else if (v.phase != kOff) v.phase = kRelease;
    }
}

u32 read_core(int core, u32 off) {
    Core& k = g_cores[core];
    if (off < 0x180u || (off >= 0x1C0u && off < 0x2E0u)) return read_voice(k, off);
    switch (off) {
    case 0x19A: return k.attr;
    case 0x19C: return k.irqa >> 16;
    case 0x19E: return k.irqa & 0xFFFFu;
    case 0x1A8: return k.tsa >> 16;
    case 0x1AA: return k.tsa & 0xFFFFu;
    case 0x1B0: return k.admas;
    case 0x340:
    case 0x342: {
        u32 endx = 0;
        for (int i = 0; i < 24; ++i)
            if (k.voices[i].end) endx |= 1u << i;
        return off == 0x340 ? endx & 0xFFFFu : endx >> 16;
    }
    case 0x344: return 0x80u;
    default: return k.regs[off >> 1];
    }
}

void write_core(int core, u32 off, u32 value) {
    Core& k = g_cores[core];
    if (off < 0x180u || (off >= 0x1C0u && off < 0x2E0u)) {
        write_voice(k, off, value);
        return;
    }
    k.regs[off >> 1] = (u16)value;
    switch (off) {
    case 0x19A:
        k.attr = (u16)value;
        if (!(value & 0x40u)) k.irq = false;
        break;
    case 0x19C: k.irqa = set_hi(k.irqa, value); break;
    case 0x19E: k.irqa = set_lo(k.irqa, value); break;
    case 0x1A0: key(k, value, true); break;
    case 0x1A2: key(k, value << 16, true); break;
    case 0x1A4: key(k, value, false); break;
    case 0x1A6: key(k, value << 16, false); break;
    case 0x1A8: k.tsa = set_hi(k.tsa, value); break;
    case 0x1AA: k.tsa = set_lo(k.tsa, value); break;
    case 0x1AC:
        check_irq(k.tsa, 1);
        g_ram[k.tsa] = (u16)value;
        k.tsa = (k.tsa + 1) & kRamMask;
        break;
    case 0x1B0:
        k.admas = (u16)value;
        break;
    case 0x340:
        for (int i = 0; i < 16; ++i) k.voices[i].end = false;
        break;
    case 0x342:
        for (int i = 16; i < 24; ++i) k.voices[i].end = false;
        break;
    default: break;
    }
}

u16* master_reg(int core, u32 off) {
    Core& k = g_cores[core];
    switch (off) {
    case 0x0: return &k.mvol[0];
    case 0x2: return &k.mvol[1];
    case 0x4: return &k.evol[0];
    case 0x6: return &k.evol[1];
    case 0x8: return &k.avol[0];
    case 0xA: return &k.avol[1];
    case 0xC: return &k.bvol[0];
    case 0xE: return &k.bvol[1];
    default: return nullptr;
    }
}

u32 read_global(u32 off) {
    switch (off) {
    case 0x7C0: return g_spdif_out;
    case 0x7C2: return (g_cores[0].irq ? 4u : 0u) | (g_cores[1].irq ? 8u : 0u);
    case 0x7C6: return g_spdif_mode;
    case 0x7C8: return g_spdif_media;
    default: return 0;
    }
}

void write_global(u32 off, u32 value) {
    switch (off) {
    case 0x7C0: g_spdif_out = (u16)value; break;
    case 0x7C6: g_spdif_mode = (u16)value; break;
    case 0x7C8: g_spdif_media = (u16)value; break;
    default: break;
    }
}

void write_wav_header(std::FILE* f, u32 data_bytes) {
    static const u32 header[] = {0x46464952u, 36u + data_bytes, 0x45564157u, 0x20746D66u, 16u,
                                 0x00020001u, 48000u, 48000u * 4u, 0x00100004u, 0x61746164u, data_bytes};
    std::fwrite(header, 4, sizeof(header) / sizeof(header[0]), f);
}

}  // namespace

void reset() {
    std::fill(g_ram.begin(), g_ram.end(), 0);
    for (Core& k : g_cores) k = Core{};
    for (AutoDma& a : g_adma) a = AutoDma{};
    g_spdif_out = g_spdif_mode = g_spdif_media = 0;
    g_next_tick = 0;
    g_pending_irq = 0;
    g_pending_pos = g_pending_left = 0;
    g_stats = Stats{};
}

u32 read(u32 a, int size) {
    const u32 off = a & 0x7FEu;
    u32 value = 0;
    if (off < 0x760u) value = read_core((off & 0x400u) ? 1 : 0, off & 0x3FEu);
    else if (off < 0x7B0u) {
        if (const u16* reg = master_reg((int)((off - 0x760u) / 0x28), (off - 0x760u) % 0x28)) value = *reg;
    } else value = read_global(off);
    if (size == 4) value |= read(a + 2, 2) << 16;
    return value;
}

void write(u32 a, u32 v, int size) {
    if (size == 4) {
        write(a, v & 0xFFFFu, 2);
        write(a + 2, v >> 16, 2);
        return;
    }
    const u32 off = a & 0x7FEu;
    v &= 0xFFFFu;
    if (off < 0x760u) write_core((off & 0x400u) ? 1 : 0, off & 0x3FEu, v);
    else if (off < 0x7B0u) {
        if (u16* reg = master_reg((int)((off - 0x760u) / 0x28), (off - 0x760u) % 0x28))
            *reg = (u16)v;
    } else write_global(off, v);
}

u32 voice_transfer(int core, const u8* src, u32 bytes) {
    Core& k = g_cores[core & 1];
    const u32 words = bytes >> 1;
    if (!words) return 0;
    // Voice transfers (libsd sceSdVoiceTrans) write into SPU RAM through the TSA
    // register. On hardware IRQA is raised when a voice reads the IRQ address, not
    // when host DMA fills the buffer ahead of playback, so no IRQ check here.
    for (u32 i = 0; i < words; ++i) {
        u16 w = 0;
        if (src) w = (u16)((u16)src[i * 2] | ((u16)src[i * 2 + 1] << 8));
        g_ram[(k.tsa + i) & kRamMask] = w;
    }
    k.tsa = (k.tsa + words) & kRamMask;
    return words * 2;
}

void render(int frames) {
    while (frames > 0) {
        if (!g_pending_left) tick_batch();
        const unsigned n = std::min<unsigned>((unsigned)frames, g_pending_left);
        const s16* p = g_pending + (size_t)g_pending_pos * 2;
        if (g_sink) g_sink(p, n);
        if (g_dump) {
            const size_t bytes = (size_t)n * 4;
            if (std::fwrite(p, 1, bytes, g_dump) == bytes) g_dump_bytes += bytes;
        }
        g_stats.frames += n;
        g_pending_pos += n;
        g_pending_left -= n;
        frames -= (int)n;
    }
}

void set_sink(std::function<void(const s16*, size_t)> sink) { g_sink = std::move(sink); }

bool open_dump(const char* path) {
    close_dump();
    if (!path || !*path) return false;
    g_dump = std::fopen(path, "wb");
    if (!g_dump) return false;
    u32 zero = 0;
    for (int i = 0; i < 11; ++i) std::fwrite(&zero, 4, 1, g_dump);
    g_dump_bytes = 0;
    return true;
}

void close_dump() {
    if (!g_dump) return;
    const u32 bytes = (u32)std::min<u64>(g_dump_bytes, 0xFFFFFFFFull - 36ull);
    std::fflush(g_dump);
    std::fseek(g_dump, 0, SEEK_SET);
    write_wav_header(g_dump, bytes);
    std::fclose(g_dump);
    g_dump = nullptr;
    g_dump_bytes = 0;
}

void set_irq_callback(std::function<void(int)> callback) { g_irq_cb = std::move(callback); }

Stats stats() { return g_stats; }
u16 ram_word(u32 word) { return g_ram[word & kRamMask]; }
bool voice_active(int core, int voice) {
    if (core < 0 || core > 1 || voice < 0 || voice >= 24) return false;
    const Voice& v = g_cores[core].voices[voice];
    return v.key_on || v.phase != kOff;
}

u32 voice_nax_bytes(int core, int voice) {
    if (core < 0 || core > 1 || voice < 0 || voice >= 24) return 0;
    const Voice& v = g_cores[core].voices[voice];
    const u32 nax = (v.block[0] + 1u + (v.position >> 14)) & kRamMask;
    return nax << 1;
}

// ---------------------------------------------------------------------------
// Universal PS2 libsd layer
// ---------------------------------------------------------------------------

void sd_init(int flag) {
    if (flag == 0) {
        // Cold init resets core registers while keeping SPU RAM intact if already populated.
        for (int c = 0; c < 2; ++c) {
            g_cores[c] = Core{};
            g_cores[c].attr = 0xC000u;  // SPU2 on + unmuted
            g_adma[c] = AutoDma{};
        }
    } else {
        for (int c = 0; c < 2; ++c) g_cores[c].attr |= 0xC000u;
    }
}

void sd_set_param(u16 entry, u16 value) {
    const u32 core = entry & 1u;
    const u32 voice = (entry >> 1) & 0x1Fu;
    const u32 reg = entry & 0xFF80u;
    const u32 cbase = core ? 0x400u : 0x000u;
    switch (reg) {
    case 0x0000: if (voice < 24) write(cbase + voice * 16u + 0x0u, value, 2); break;  // VOLL
    case 0x0100: if (voice < 24) write(cbase + voice * 16u + 0x2u, value, 2); break;  // VOLR
    case 0x0200: if (voice < 24) write(cbase + voice * 16u + 0x4u, value, 2); break;  // PITCH
    case 0x0300: if (voice < 24) write(cbase + voice * 16u + 0x6u, value, 2); break;  // ADSR1
    case 0x0400: if (voice < 24) write(cbase + voice * 16u + 0x8u, value, 2); break;  // ADSR2
    case 0x0500: if (voice < 24) write(cbase + voice * 16u + 0xAu, value, 2); break;  // ENVX
    case 0x0600: if (voice < 24) write(cbase + voice * 16u + 0xCu, value, 2); break;  // VOLXL
    case 0x0700: if (voice < 24) write(cbase + voice * 16u + 0xEu, value, 2); break;  // VOLXR
    case 0x0800: write(cbase + 0x198u, value, 2); break;                              // MMIX
    case 0x0980: write(0x760u + core * 0x28u + 0x0u, value, 2); break;                // MVOLL
    case 0x0A80: write(0x760u + core * 0x28u + 0x2u, value, 2); break;                // MVOLR
    case 0x0B80: write(0x760u + core * 0x28u + 0x4u, value, 2); break;                // EVOLL
    case 0x0C80: write(0x760u + core * 0x28u + 0x6u, value, 2); break;                // EVOLR
    case 0x0D80: write(0x760u + core * 0x28u + 0x8u, value, 2); break;                // AVOLL
    case 0x0E80: write(0x760u + core * 0x28u + 0xAu, value, 2); break;                // AVOLR
    case 0x0F80: write(0x760u + core * 0x28u + 0xCu, value, 2); break;                // BVOLL
    case 0x1080: write(0x760u + core * 0x28u + 0xEu, value, 2); break;                // BVOLR
    default: break;
    }
}

u16 sd_get_param(u16 entry) {
    const u32 core = entry & 1u;
    const u32 voice = (entry >> 1) & 0x1Fu;
    const u32 reg = entry & 0xFF80u;
    const u32 cbase = core ? 0x400u : 0x000u;
    switch (reg) {
    case 0x0000: return voice < 24 ? (u16)read(cbase + voice * 16u + 0x0u, 2) : 0;
    case 0x0100: return voice < 24 ? (u16)read(cbase + voice * 16u + 0x2u, 2) : 0;
    case 0x0200: return voice < 24 ? (u16)read(cbase + voice * 16u + 0x4u, 2) : 0;
    case 0x0300: return voice < 24 ? (u16)read(cbase + voice * 16u + 0x6u, 2) : 0;
    case 0x0400: return voice < 24 ? (u16)read(cbase + voice * 16u + 0x8u, 2) : 0;
    case 0x0500: return voice < 24 ? (u16)read(cbase + voice * 16u + 0xAu, 2) : 0;
    case 0x0600: return voice < 24 ? (u16)read(cbase + voice * 16u + 0xCu, 2) : 0;
    case 0x0700: return voice < 24 ? (u16)read(cbase + voice * 16u + 0xEu, 2) : 0;
    case 0x0800: return (u16)read(cbase + 0x198u, 2);
    case 0x0980: case 0x1180: return (u16)read(0x760u + core * 0x28u + 0x0u, 2);
    case 0x0A80: case 0x1280: return (u16)read(0x760u + core * 0x28u + 0x2u, 2);
    case 0x0B80: return (u16)read(0x760u + core * 0x28u + 0x4u, 2);
    case 0x0C80: return (u16)read(0x760u + core * 0x28u + 0x6u, 2);
    case 0x0D80: return (u16)read(0x760u + core * 0x28u + 0x8u, 2);
    case 0x0E80: return (u16)read(0x760u + core * 0x28u + 0xAu, 2);
    case 0x0F80: return (u16)read(0x760u + core * 0x28u + 0xCu, 2);
    case 0x1080: return (u16)read(0x760u + core * 0x28u + 0xEu, 2);
    default: return 0;
    }
}

void sd_set_switch(u16 entry, u32 value) {
    const u32 core = entry & 1u;
    const u32 reg = entry & 0xFF00u;
    const u32 cbase = core ? 0x400u : 0x000u;
    u32 off = 0xFFFFu;
    switch (reg) {
    case 0x1300: off = 0x180u; break;  // PMON
    case 0x1400: off = 0x184u; break;  // NON
    case 0x1500: off = 0x1A0u; break;  // KON
    case 0x1600: off = 0x1A4u; break;  // KOFF
    case 0x1700: off = 0x340u; break;  // ENDX
    case 0x1800: off = 0x188u; break;  // VMIXL
    case 0x1900: off = 0x18Cu; break;  // VMIXEL
    case 0x1A00: off = 0x190u; break;  // VMIXR
    case 0x1B00: off = 0x194u; break;  // VMIXER
    default: return;
    }
    write(cbase + off, value & 0xFFFFu, 2);
    write(cbase + off + 2u, (value >> 16) & 0xFFu, 2);
}

u32 sd_get_switch(u16 entry) {
    const u32 core = entry & 1u;
    const u32 reg = entry & 0xFF00u;
    const u32 cbase = core ? 0x400u : 0x000u;
    u32 off = 0xFFFFu;
    switch (reg) {
    case 0x1300: off = 0x180u; break;
    case 0x1400: off = 0x184u; break;
    case 0x1500: off = 0x1A0u; break;
    case 0x1600: off = 0x1A4u; break;
    case 0x1700: off = 0x340u; break;
    case 0x1800: off = 0x188u; break;
    case 0x1900: off = 0x18Cu; break;
    case 0x1A00: off = 0x190u; break;
    case 0x1B00: off = 0x194u; break;
    default: return 0;
    }
    return (read(cbase + off, 2) & 0xFFFFu) | ((read(cbase + off + 2u, 2) & 0xFFu) << 16);
}

void sd_set_addr(u16 entry, u32 value) {
    const u32 core = entry & 1u;
    const u32 voice = (entry >> 1) & 0x1Fu;
    const u32 reg = entry & 0xFF00u;
    const u32 cbase = core ? 0x400u : 0x000u;
    const u32 w = (value >> 1) & kRamMask;
    auto wr_pair = [&](u32 off) {
        write(cbase + off, (w >> 16) & 0xFu, 2);
        write(cbase + off + 2u, w & 0xFFFFu, 2);
    };
    switch (reg) {
    case 0x1C00: wr_pair(0x2E0u); break;  // ESA
    case 0x1D00: write(cbase + 0x33Cu, (w >> 16) & 0xFu, 2); break;  // EEA
    case 0x1E00: wr_pair(0x1A8u); break;  // TSA
    case 0x1F00: wr_pair(0x19Cu); break;  // IRQA
    case 0x2000: if (voice < 24) wr_pair(0x1C0u + voice * 12u + 0u); break;  // SSA
    case 0x2100: if (voice < 24) wr_pair(0x1C0u + voice * 12u + 4u); break;  // LSAX
    case 0x2200: if (voice < 24) wr_pair(0x1C0u + voice * 12u + 8u); break;  // NAX
    default: break;
    }
}

u32 sd_get_addr(u16 entry) {
    const u32 core = entry & 1u;
    const u32 voice = (entry >> 1) & 0x1Fu;
    const u32 reg = entry & 0xFF00u;
    const u32 cbase = core ? 0x400u : 0x000u;
    auto rd_pair = [&](u32 off) -> u32 {
        const u32 hi = read(cbase + off, 2) & 0xFu;
        const u32 lo = read(cbase + off + 2u, 2) & 0xFFFFu;
        return ((hi << 16) | lo) << 1;
    };
    switch (reg) {
    case 0x1C00: return rd_pair(0x2E0u);
    case 0x1D00: return ((read(cbase + 0x33Cu, 2) & 0xFu) << 17) | 0x1FFFFu;
    case 0x1E00: return rd_pair(0x1A8u);
    case 0x1F00: return rd_pair(0x19Cu);
    case 0x2000: return voice < 24 ? rd_pair(0x1C0u + voice * 12u + 0u) : 0;
    case 0x2100: return voice < 24 ? rd_pair(0x1C0u + voice * 12u + 4u) : 0;
    case 0x2200: return voice < 24 ? voice_nax_bytes((int)core, (int)voice) : 0;
    default: return 0;
    }
}

void sd_set_core_attr(u16 entry, u16 value) {
    const int core = entry & 1;
    const u32 attr = entry & ~1u;
    Core& k = g_cores[core];
    switch (attr) {
    case 0x2:  // SD_CORE_EFFECT_ENABLE
        if (value) k.attr |= 0x0080u; else k.attr &= ~0x0080u;
        break;
    case 0x4:  // SD_CORE_IRQ_ENABLE
        if (value) k.attr |= 0x0040u;
        else { k.attr &= ~0x0040u; k.irq = false; }
        break;
    case 0x6:  // SD_CORE_MUTE_ENABLE (1 = muted -> clears SPU2 unmute bit 14)
        if (value) k.attr &= ~0x4000u; else k.attr |= 0x4000u;
        break;
    case 0x8:  // SD_CORE_NOISE_CLK
        k.attr = (u16)((k.attr & ~0x3F00u) | ((value & 0x3Fu) << 8));
        break;
    case 0xA:  // SD_CORE_SPDIF_MODE
        g_spdif_mode = value;
        break;
    default: break;
    }
}

u16 sd_get_core_attr(u16 entry) {
    const int core = entry & 1;
    const u32 attr = entry & ~1u;
    const Core& k = g_cores[core];
    switch (attr) {
    case 0x2: return (k.attr & 0x0080u) ? 1u : 0u;
    case 0x4: return (k.attr & 0x0040u) ? 1u : 0u;
    case 0x6: return (k.attr & 0x4000u) ? 0u : 1u;
    case 0x8: return (k.attr >> 8) & 0x3Fu;
    case 0xA: return g_spdif_mode;
    default: return 0;
    }
}

u32 sd_voice_trans(int core, u16 mode, u8* iop_ram, u32 iop_mask, u32 iop_addr, u32 spu_addr, u32 size) {
    const int c = core & 1;
    const u32 dir = mode & 3u;
    if (!iop_ram || !size) return 0;
    const u32 words = size >> 1;
    if (dir == 0) {  // SD_TRANS_WRITE: IOP -> SPU2
        g_cores[c].tsa = (spu_addr >> 1) & kRamMask;
        for (u32 i = 0; i < words; ++i) {
            const u32 o = (iop_addr + i * 2u) & iop_mask;
            const u16 w = (u16)((u16)iop_ram[o] | ((u16)iop_ram[(o + 1u) & iop_mask] << 8));
            g_ram[(g_cores[c].tsa + i) & kRamMask] = w;
        }
        g_cores[c].tsa = (g_cores[c].tsa + words) & kRamMask;
        return words * 2u;
    }
    if (dir == 1) {  // SD_TRANS_READ: SPU2 -> IOP
        const u32 base = (spu_addr >> 1) & kRamMask;
        for (u32 i = 0; i < words; ++i) {
            const u16 w = g_ram[(base + i) & kRamMask];
            const u32 o = (iop_addr + i * 2u) & iop_mask;
            iop_ram[o] = (u8)(w & 0xFFu);
            iop_ram[(o + 1u) & iop_mask] = (u8)(w >> 8);
        }
        return words * 2u;
    }
    return 0;
}

int sd_block_trans(int core, u16 mode, const u8* iop_ram, u32 iop_mask, u32 iop_addr, u32 size, u32 start_addr) {
    const int c = core & 1;
    const u32 dir = mode & 3u;
    AutoDma& ad = g_adma[c];
    if (dir == 2u) {  // SD_TRANS_STOP
        ad.active = false;
        g_cores[c].admas &= ~(1u << c);
        return 0;
    }
    if (dir != 0u && dir != 3u) return 0;  // READ / unknown
    if (!iop_ram || size < 1024u) {
        ad.active = false;
        return 0;
    }
    ad.iop_ram = iop_ram;
    ad.iop_mask = iop_mask;
    ad.iop_base = iop_addr;
    ad.size = size & ~1023u;
    ad.loop = (mode & 0x10u) != 0;
    ad.pos = 0;
    if (dir == 3u && start_addr >= iop_addr && (start_addr - iop_addr) < ad.size) {
        ad.pos = (start_addr - iop_addr) & ~1023u;
    }
    ad.active = true;
    g_cores[c].admas |= (u16)(1u << c);
    return 0;
}

u32 sd_block_trans_status(int core) {
    const AutoDma& ad = g_adma[core & 1];
    if (!ad.active || ad.size == 0) return 0;
    const u32 half = (ad.pos >= (ad.size >> 1)) ? 1u : 0u;
    return (half << 24) | ((ad.iop_base + (ad.pos & ~63u)) & 0x00FFFFFFu);
}

u32 sd_proc_batch(const u8* batch_data, u32 count, u8* iop_ram, u32 iop_mask, u32* rets) {
    if (!batch_data) return 0;
    for (u32 i = 0; i < count; ++i) {
        const u8* p = batch_data + i * 8u;
        const u16 func = (u16)(p[0] | (p[1] << 8));
        const u16 entry = (u16)(p[2] | (p[3] << 8));
        const u32 val = (u32)p[4] | ((u32)p[5] << 8) | ((u32)p[6] << 16) | ((u32)p[7] << 24);
        u32 r = 0;
        switch (func) {
        case 0x01: sd_set_param(entry, (u16)val); break;
        case 0x02: sd_set_switch(entry, val); break;
        case 0x03: sd_set_addr(entry, val); break;
        case 0x04: sd_set_core_attr(entry, (u16)val); break;
        case 0x05:  // WRITEIOP
            if (iop_ram) {
                const u32 o = entry & iop_mask;
                iop_ram[o] = (u8)val;
                iop_ram[(o + 1) & iop_mask] = (u8)(val >> 8);
                iop_ram[(o + 2) & iop_mask] = (u8)(val >> 16);
                iop_ram[(o + 3) & iop_mask] = (u8)(val >> 24);
            }
            break;
        case 0x11: r = sd_get_param(entry); break;
        case 0x12: r = sd_get_switch(entry); break;
        case 0x13: r = sd_get_addr(entry); break;
        case 0x14: r = sd_get_core_attr(entry); break;
        default: break;
        }
        if (rets) rets[i] = r;
    }
    return count;
}

}  // namespace audio
