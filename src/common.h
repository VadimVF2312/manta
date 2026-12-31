// Manta common definitions. The same core sources build for the PC runner and the Switch NRO.
#pragma once

#include <cstdint>
#include <cstddef>
#include <cstring>
#include <cstdlib>
#include <cstdio>

using u8 = uint8_t;
using u16 = uint16_t;
using u32 = uint32_t;
using u64 = uint64_t;
using s8 = int8_t;
using s16 = int16_t;
using s32 = int32_t;
using s64 = int64_t;
using f32 = float;

constexpr u32 kRamSize = 32u << 20;        // 32 MB main memory (RDRAM)
constexpr u32 kScratchSize = 16u << 10;    // 16 KB scratchpad
constexpr u32 kBiosSize = 4u << 20;        // 4 MB BIOS ROM aperture
constexpr u32 kVu0CodeSize = 4u << 10;
constexpr u32 kVu0DataSize = 4u << 10;
constexpr u32 kVu1CodeSize = 16u << 10;
constexpr u32 kVu1DataSize = 16u << 10;
constexpr u32 kGsVramSize = 4u << 20;      // 1024x1024 x 32 bit

static inline u16 rd16(const u8* p) { u16 v; memcpy(&v, p, 2); return v; }
static inline u32 rd32(const u8* p) { u32 v; memcpy(&v, p, 4); return v; }
static inline u64 rd64(const u8* p) { u64 v; memcpy(&v, p, 8); return v; }
static inline void wr16(u8* p, u16 v) { memcpy(p, &v, 2); }
static inline void wr32(u8* p, u32 v) { memcpy(p, &v, 4); }
static inline void wr64(u8* p, u64 v) { memcpy(p, &v, 8); }
static inline u64 bswap64(u64 v) {
#if defined(_MSC_VER)
    return _byteswap_uint64(v);
#else
    return __builtin_bswap64(v);
#endif
}

static inline u32 align_up(u32 v, u32 a) { return (v + a - 1) & ~(a - 1); }
static inline u64 align_up64(u64 v, u64 a) { return (v + a - 1) & ~(a - 1); }

// Sign-extend helpers (portable, avoid implementation-defined narrowing).
static inline u64 sext64(u64 v) { return (u64)(s64)v; }
static inline u64 sext32to64(u32 v) { return (u64)(s64)(s32)v; }
static inline u32 sext16(u16 v) { return (u32)(s32)(s16)v; }
static inline u32 sext8(u8 v) { return (u32)(s32)(s8)v; }
