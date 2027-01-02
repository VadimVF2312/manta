// Software SPU2 core: two cores, 24 voices each, 2 MB shared sound RAM.
//
// Adapted from PS2 Web Recomp (runtime/src/iop/spu2.cpp):
//   Copyright (c) 2026 Samir Nuri
//   MIT License (see third_party/ps2-web-recomp/LICENSE)
// Modified for Manta: byte-addressed register API, host-to-SPU voice transfers,
// vblank-driven rendering, IRQ callback and streaming WAV dump.
#pragma once

#include "common.h"

#include <cstdint>
#include <functional>

namespace audio {

void reset();

// SPU2 register window (offsets 0x000..0x7FF, 16-bit registers; 32-bit accesses
// touch two consecutive 16-bit registers, matching the upstream core).
u32 read(u32 addr, int size);
void write(u32 addr, u32 value, int size);

// Copy `bytes` from host memory into SPU RAM at the core's TSA (word address),
// advancing TSA. Returns the number of bytes transferred.
u32 voice_transfer(int core, const u8* src, u32 bytes);

// Render `frames` stereo sample frames at 48 kHz. Samples are produced internally
// in the hardware's 32-sample batches; the sink and WAV dump receive exact frames.
void render(int frames);

// Stereo interleaved signed 16-bit output.
void set_sink(std::function<void(const s16* samples, size_t frames)> sink);

// Streaming WAV dump (48 kHz, stereo, 16-bit PCM).
bool open_dump(const char* path);
void close_dump();

// SPU2 interrupt line callback: called after a rendered batch when an enabled
// voice reached IRQA. The callback is expected to clear the interrupt source.
void set_irq_callback(std::function<void(int core)> callback);

struct Stats {
    u64 frames = 0;
    u64 irqs = 0;
    u64 voice_batches = 0;
    u32 active_voices = 0;
};
Stats stats();

// Number of bytes currently in SPU RAM at word address `word` (debug/checks).
u16 ram_word(u32 word);
// Voice status for checks: true while the voice is keyed on or not off.
bool voice_active(int core, int voice);
// Current voice byte address in SPU RAM (NAX * 2).
u32 voice_nax_bytes(int core, int voice);

// ---------------------------------------------------------------------------
// Universal PS2 libsd layer (used by SDRDRV 0x80000701 and IOP audio HLEs)
// ---------------------------------------------------------------------------
void sd_init(int flag);
void sd_set_param(u16 entry, u16 value);
u16  sd_get_param(u16 entry);
void sd_set_switch(u16 entry, u32 value);
u32  sd_get_switch(u16 entry);
void sd_set_addr(u16 entry, u32 value);
u32  sd_get_addr(u16 entry);
void sd_set_core_attr(u16 entry, u16 value);
u16  sd_get_core_attr(u16 entry);
u32  sd_voice_trans(int core, u16 mode, u8* iop_ram, u32 iop_mask, u32 iop_addr, u32 spu_addr, u32 size);
int  sd_block_trans(int core, u16 mode, const u8* iop_ram, u32 iop_mask, u32 iop_addr, u32 size, u32 start_addr);
u32  sd_block_trans_status(int core);
u32  sd_proc_batch(const u8* batch_data, u32 count, u8* iop_ram, u32 iop_mask, u32* rets);

}  // namespace audio
