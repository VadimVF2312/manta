// Minimal AArch64 instruction encoder used by the static recompiler.
// Encodings follow the ARMv8-A Architecture Reference Manual (A64 subset only).
#pragma once
#include "common.h"

namespace a64 {

// Register numbers (X0..X30, SP/XZR = 31).
enum : u32 { X0 = 0, X1, X2, X3, X4, X5, X6, X7, X8, X9, X10, X11, X12, X13, X14, X15, X16, X17, X18, X19, X20, X21, X22, X23, X24, X25, X26, X27, X28, X29, X30, SP = 31, XZR = 31, WZR = 31,
             W0 = 0, W1, W2, W3, W4, W5, W6, W7, W8, W9, W10, W11, W12, W13, W14, W15, W16, W17, W18, W19, W20, W21, W22, W23, W24, W25, W26, W27, W28, W29, W30 };

// Condition codes.
enum : u32 { EQ = 0, NE = 1, CS = 2, CC = 3, MI = 4, PL = 5, VS = 6, VC = 7, HI = 8, LS = 9, GE = 10, LT = 11, GT = 12, LE = 13, AL = 14, NV = 15,
             HS = CS, LO = CC };

struct Emitter {
    u8* out = nullptr;
    size_t pos = 0;
    size_t cap = 0;
    bool overflow = false;

    Emitter() = default;
    Emitter(u8* buf, size_t capacity) : out(buf), pos(0), cap(capacity) {}

    void reset(u8* buf, size_t capacity) { out = buf; pos = 0; cap = capacity; overflow = false; }
    size_t size() const { return pos; }
    size_t here() const { return pos; }

    void raw(u32 w) {
        if (pos + 4 > cap) { overflow = true; return; }
        wr32(out + pos, w);
        pos += 4;
    }

    static u32 reg(u32 r) { return r & 31; }

    // ---- immediate moves ----
    void movz(u32 rd, u32 imm16, u32 hw = 0, bool is64 = true) {
        raw((is64 ? 0xD2800000u : 0x52800000u) | ((hw & 3) << 21) | ((imm16 & 0xFFFF) << 5) | reg(rd));
    }
    void movn(u32 rd, u32 imm16, u32 hw = 0, bool is64 = true) {
        raw((is64 ? 0x92800000u : 0x12800000u) | ((hw & 3) << 21) | ((imm16 & 0xFFFF) << 5) | reg(rd));
    }
    void movk(u32 rd, u32 imm16, u32 hw = 0, bool is64 = true) {
        raw((is64 ? 0xF2800000u : 0x72800000u) | ((hw & 3) << 21) | ((imm16 & 0xFFFF) << 5) | reg(rd));
    }
    void mov_imm(u32 rd, u64 v, bool is64 = true) {
        if (!is64) v &= 0xFFFFFFFFull;
        u32 n = is64 ? 4 : 2;
        u32 c[4];
        for (u32 i = 0; i < n; i++) c[i] = (u32)((v >> (16 * i)) & 0xFFFF);
        // Use a single MOVN only when every upper chunk is already all ones after
        // inversion (i.e. the value is a "small negative" number).
        bool inv = c[0] > 0xFFF0;
        for (u32 i = 1; i < n && inv; i++) if (c[i] != 0xFFFF) inv = false;
        if (inv) {
            movn(rd, (~c[0]) & 0xFFFF, 0, is64);
        } else {
            movz(rd, c[0], 0, is64);
            for (u32 i = 1; i < n; i++) if (c[i]) movk(rd, c[i], i, is64);
        }
    }
    void mov_reg(u32 rd, u32 rm, bool is64 = true) {
        raw((is64 ? 0xAA0003E0u : 0x2A0003E0u) | (reg(rm) << 16) | reg(rd));
    }
    void mvn(u32 rd, u32 rm, bool is64 = true) {
        raw((is64 ? 0xAA2003E0u : 0x2A2003E0u) | (reg(rm) << 16) | reg(rd));
    }
    void movz_x(u32 rd, u64 v) { mov_imm(rd, v, true); }
    void movz_w(u32 rd, u32 v) { mov_imm(rd, v, false); }

    // ---- add / sub ----
    void add_imm(u32 rd, u32 rn, u32 imm12, bool is64 = true, bool setflags = false, bool sub = false) {
        raw((is64 ? 0x80000000u : 0) | (sub ? 0x40000000u : 0) | (setflags ? 0x20000000u : 0) | 0x11000000u |
            ((imm12 & 0xFFF) << 10) | (reg(rn) << 5) | reg(rd));
    }
    void sub_imm(u32 rd, u32 rn, u32 imm12, bool is64 = true, bool setflags = false) { add_imm(rd, rn, imm12, is64, setflags, true); }
    void cmp_imm(u32 rn, u32 imm12, bool is64 = true) { add_imm(XZR, rn, imm12, is64, true, true); }
    void add_reg(u32 rd, u32 rn, u32 rm, bool is64 = true, bool setflags = false, bool sub = false, u32 shift = 0, u32 imm6 = 0) {
        raw((is64 ? 0x80000000u : 0) | (sub ? 0x40000000u : 0) | (setflags ? 0x20000000u : 0) | 0x0B000000u |
            ((shift & 3) << 22) | (reg(rm) << 16) | ((imm6 & 63) << 10) | (reg(rn) << 5) | reg(rd));
    }
    void sub_reg(u32 rd, u32 rn, u32 rm, bool is64 = true, bool setflags = false, u32 shift = 0, u32 imm6 = 0) {
        add_reg(rd, rn, rm, is64, setflags, true, shift, imm6);
    }
    void cmp_reg(u32 rn, u32 rm, bool is64 = true, u32 shift = 0, u32 imm6 = 0) {
        add_reg(XZR, rn, rm, is64, true, true, shift, imm6);
    }
    // Add/sub with extend (option: 2=uxtw, 6=sxtw, 7=sxtx, 3=uxtx/lsl)
    void add_ext(u32 rd, u32 rn, u32 rm, u32 option, u32 imm3 = 0, bool is64 = true, bool sub = false) {
        raw((is64 ? 0x80000000u : 0) | (sub ? 0x40000000u : 0) | 0x0B200000u | (reg(rm) << 16) |
            ((option & 7) << 13) | ((imm3 & 7) << 10) | (reg(rn) << 5) | reg(rd));
    }

    // ---- logical (shifted register) ----
    // shift: 0 = LSL, 1 = LSR, 2 = ASR, 3 = ROR
    void and_reg(u32 rd, u32 rn, u32 rm, bool is64 = true, u32 shift = 0, u32 imm6 = 0) {
        raw((is64 ? 0x8A000000u : 0x0A000000u) | ((shift & 3) << 22) | (reg(rm) << 16) | ((imm6 & 63) << 10) | (reg(rn) << 5) | reg(rd));
    }
    void bic_reg(u32 rd, u32 rn, u32 rm, bool is64 = true) {
        raw((is64 ? 0x8A200000u : 0x0A200000u) | (reg(rm) << 16) | (reg(rn) << 5) | reg(rd));
    }
    void orr_reg(u32 rd, u32 rn, u32 rm, bool is64 = true, u32 shift = 0, u32 imm6 = 0) {
        raw((is64 ? 0xAA000000u : 0x2A000000u) | ((shift & 3) << 22) | (reg(rm) << 16) | ((imm6 & 63) << 10) | (reg(rn) << 5) | reg(rd));
    }
    void orn_reg(u32 rd, u32 rn, u32 rm, bool is64 = true) {
        raw((is64 ? 0xAA200000u : 0x2A200000u) | (reg(rm) << 16) | (reg(rn) << 5) | reg(rd));
    }
    void eor_reg(u32 rd, u32 rn, u32 rm, bool is64 = true, u32 shift = 0, u32 imm6 = 0) {
        raw((is64 ? 0xCA000000u : 0x4A000000u) | ((shift & 3) << 22) | (reg(rm) << 16) | ((imm6 & 63) << 10) | (reg(rn) << 5) | reg(rd));
    }
    void ands_reg(u32 rd, u32 rn, u32 rm, bool is64 = true, u32 shift = 0, u32 imm6 = 0) {
        raw((is64 ? 0xEA000000u : 0x6A000000u) | ((shift & 3) << 22) | (reg(rm) << 16) | ((imm6 & 63) << 10) | (reg(rn) << 5) | reg(rd));
    }
    void tst_reg(u32 rn, u32 rm, bool is64 = true) { ands_reg(XZR, rn, rm, is64); }

    // ---- bitfield / shifts ----
    void bfm(bool sf, u32 opc, u32 immr, u32 imms, u32 rn, u32 rd) {
        raw((sf ? 0x93000000u : 0x13000000u) | (opc << 29) | (sf ? (1u << 22) : 0u) |
            ((immr & 63) << 16) | ((imms & 63) << 10) | (reg(rn) << 5) | reg(rd));
    }
    void lsl_imm(u32 rd, u32 rn, u32 sh, bool is64 = true) {
        if (is64) bfm(true, 2, (64 - sh) & 63, 63 - (sh & 63), rn, rd);
        else bfm(false, 2, (32 - sh) & 31, 31 - (sh & 31), rn, rd);
    }
    void lsr_imm(u32 rd, u32 rn, u32 sh, bool is64 = true) {
        if (is64) bfm(true, 2, sh & 63, 63, rn, rd);
        else bfm(false, 2, sh & 31, 31, rn, rd);
    }
    void asr_imm(u32 rd, u32 rn, u32 sh, bool is64 = true) {
        if (is64) bfm(true, 0, sh & 63, 63, rn, rd);
        else bfm(false, 0, sh & 31, 31, rn, rd);
    }
    void sbfx(u32 rd, u32 rn, u32 lsb, u32 width, bool is64 = true) { bfm(is64, 0, lsb, lsb + width - 1, rn, rd); }
    void ubfx(u32 rd, u32 rn, u32 lsb, u32 width, bool is64 = true) { bfm(is64, 2, lsb, lsb + width - 1, rn, rd); }
    void sxtb(u32 rd, u32 rn) { bfm(true, 0, 0, 7, rn, rd); }
    void sxth(u32 rd, u32 rn) { bfm(true, 0, 0, 15, rn, rd); }
    void sxtw(u32 rd, u32 rn) { bfm(true, 0, 0, 31, rn, rd); }
    void uxtb(u32 rd, u32 rn) { bfm(false, 2, 0, 7, rn, rd); }
    void uxth(u32 rd, u32 rn) { bfm(false, 2, 0, 15, rn, rd); }
    void lslv(u32 rd, u32 rn, u32 rm, bool is64 = true) {
        raw((is64 ? 0x9AC02000u : 0x1AC02000u) | (reg(rm) << 16) | (reg(rn) << 5) | reg(rd));
    }
    void lsrv(u32 rd, u32 rn, u32 rm, bool is64 = true) {
        raw((is64 ? 0x9AC02400u : 0x1AC02400u) | (reg(rm) << 16) | (reg(rn) << 5) | reg(rd));
    }
    void asrv(u32 rd, u32 rn, u32 rm, bool is64 = true) {
        raw((is64 ? 0x9AC02800u : 0x1AC02800u) | (reg(rm) << 16) | (reg(rn) << 5) | reg(rd));
    }

    // ---- multiply / divide ----
    void madd(u32 rd, u32 rn, u32 rm, u32 ra, bool is64 = true) {
        raw((is64 ? 0x9B000000u : 0x1B000000u) | (reg(rm) << 16) | (reg(ra) << 10) | (reg(rn) << 5) | reg(rd));
    }
    void mul(u32 rd, u32 rn, u32 rm, bool is64 = true) { madd(rd, rn, rm, XZR, is64); }
    void smull(u32 rd64, u32 rn32, u32 rm32) {
        raw(0x9B207C00u | (reg(rm32) << 16) | (reg(rn32) << 5) | reg(rd64));
    }
    void umull(u32 rd64, u32 rn32, u32 rm32) {
        raw(0x9BA07C00u | (reg(rm32) << 16) | (reg(rn32) << 5) | reg(rd64));
    }
    void sdiv(u32 rd, u32 rn, u32 rm, bool is64 = true) {
        raw((is64 ? 0x9AC00C00u : 0x1AC00C00u) | (reg(rm) << 16) | (reg(rn) << 5) | reg(rd));
    }
    void udiv(u32 rd, u32 rn, u32 rm, bool is64 = true) {
        raw((is64 ? 0x9AC00800u : 0x1AC00800u) | (reg(rm) << 16) | (reg(rn) << 5) | reg(rd));
    }

    // ---- loads / stores ----
    // size: 0=byte 1=half 2=word 3=xword; opc: 0=store, 1=load unsigned, 2=load signed to X, 3=load signed to W
    void ldst_imm(u32 size, u32 opc, u32 rt, u32 rn, u32 off) {
        u32 scale = size;
        u32 imm = off >> scale;
        raw((size << 30) | 0x39000000u | (opc << 22) | ((imm & 0xFFF) << 10) | (reg(rn) << 5) | reg(rt));
    }
    // register offset: address = rn + (rm << 0), LSL option, unscaled (S=0)
    void ldst_reg(u32 size, u32 opc, u32 rt, u32 rn, u32 rm) {
        raw((size << 30) | 0x38200800u | (opc << 22) | (reg(rm) << 16) | (3u << 13) | (reg(rn) << 5) | reg(rt));
    }
    void strb(u32 rt, u32 rn, u32 off = 0) { ldst_imm(0, 0, rt, rn, off); }
    void ldrb(u32 rt, u32 rn, u32 off = 0) { ldst_imm(0, 1, rt, rn, off); }
    void ldrsb_x(u32 rt, u32 rn, u32 off = 0) { ldst_imm(0, 2, rt, rn, off); }
    void ldrsb_w(u32 rt, u32 rn, u32 off = 0) { ldst_imm(0, 3, rt, rn, off); }
    void strh(u32 rt, u32 rn, u32 off = 0) { ldst_imm(1, 0, rt, rn, off); }
    void ldrh(u32 rt, u32 rn, u32 off = 0) { ldst_imm(1, 1, rt, rn, off); }
    void ldrsh_x(u32 rt, u32 rn, u32 off = 0) { ldst_imm(1, 2, rt, rn, off); }
    void str_w(u32 rt, u32 rn, u32 off = 0) { ldst_imm(2, 0, rt, rn, off); }
    void ldr_w(u32 rt, u32 rn, u32 off = 0) { ldst_imm(2, 1, rt, rn, off); }
    void ldrsw_x(u32 rt, u32 rn, u32 off = 0) { ldst_imm(2, 2, rt, rn, off); }
    void str_x(u32 rt, u32 rn, u32 off = 0) { ldst_imm(3, 0, rt, rn, off); }
    void ldr_x(u32 rt, u32 rn, u32 off = 0) { ldst_imm(3, 1, rt, rn, off); }
    void strb_reg(u32 rt, u32 rn, u32 rm) { ldst_reg(0, 0, rt, rn, rm); }
    void ldrb_reg(u32 rt, u32 rn, u32 rm) { ldst_reg(0, 1, rt, rn, rm); }
    void ldrsb_x_reg(u32 rt, u32 rn, u32 rm) { ldst_reg(0, 2, rt, rn, rm); }
    void strh_reg(u32 rt, u32 rn, u32 rm) { ldst_reg(1, 0, rt, rn, rm); }
    void ldrh_reg(u32 rt, u32 rn, u32 rm) { ldst_reg(1, 1, rt, rn, rm); }
    void ldrsh_x_reg(u32 rt, u32 rn, u32 rm) { ldst_reg(1, 2, rt, rn, rm); }
    void str_w_reg(u32 rt, u32 rn, u32 rm) { ldst_reg(2, 0, rt, rn, rm); }
    void ldr_w_reg(u32 rt, u32 rn, u32 rm) { ldst_reg(2, 1, rt, rn, rm); }
    void ldrsw_x_reg(u32 rt, u32 rn, u32 rm) { ldst_reg(2, 2, rt, rn, rm); }
    void str_x_reg(u32 rt, u32 rn, u32 rm) { ldst_reg(3, 0, rt, rn, rm); }
    void ldr_x_reg(u32 rt, u32 rn, u32 rm) { ldst_reg(3, 1, rt, rn, rm); }
    void stp_x(u32 rt1, u32 rt2, u32 rn, s32 off) {
        raw(0xA9000000u | ((((u32)(off >> 3)) & 0x7F) << 15) | (reg(rt2) << 10) | (reg(rn) << 5) | reg(rt1));
    }
    void ldp_x(u32 rt1, u32 rt2, u32 rn, s32 off) {
        raw(0xA9400000u | ((((u32)(off >> 3)) & 0x7F) << 15) | (reg(rt2) << 10) | (reg(rn) << 5) | reg(rt1));
    }

    // ---- conditional select ----
    void csel(u32 rd, u32 rn, u32 rm, u32 cond, bool is64 = true) {
        raw((is64 ? 0x9A800000u : 0x1A800000u) | (reg(rm) << 16) | ((cond & 15) << 12) | (reg(rn) << 5) | reg(rd));
    }
    void cset(u32 rd, u32 cond, bool is64 = true) {
        raw((is64 ? 0x9A800400u : 0x1A800400u) | (reg(XZR) << 16) | (((cond ^ 1) & 15) << 12) | (reg(XZR) << 5) | reg(rd));
    }
    void csinc(u32 rd, u32 rn, u32 rm, u32 cond, bool is64 = true) {
        raw((is64 ? 0x9A800400u : 0x1A800400u) | (reg(rm) << 16) | ((cond & 15) << 12) | (reg(rn) << 5) | reg(rd));
    }

    // ---- branches ----
    void b(s32 byte_off) { raw(0x14000000u | (((u32)(byte_off >> 2)) & 0x03FFFFFFu)); }
    void bl(s32 byte_off) { raw(0x94000000u | (((u32)(byte_off >> 2)) & 0x03FFFFFFu)); }
    void bcond(u32 cond, s32 byte_off) { raw(0x54000000u | ((((u32)(byte_off >> 2)) & 0x7FFFFu) << 5) | (cond & 15)); }
    void cbz_w(u32 rt, s32 byte_off) { raw(0x34000000u | ((((u32)(byte_off >> 2)) & 0x7FFFFu) << 5) | reg(rt)); }
    void cbnz_w(u32 rt, s32 byte_off) { raw(0x35000000u | ((((u32)(byte_off >> 2)) & 0x7FFFFu) << 5) | reg(rt)); }
    void cbz_x(u32 rt, s32 byte_off) { raw(0xB4000000u | ((((u32)(byte_off >> 2)) & 0x7FFFFu) << 5) | reg(rt)); }
    void cbnz_x(u32 rt, s32 byte_off) { raw(0xB5000000u | ((((u32)(byte_off >> 2)) & 0x7FFFFu) << 5) | reg(rt)); }
    void tbz(u32 rt, u32 bit, s32 byte_off) {
        raw(((bit >> 5) << 31) | 0x36000000u | ((bit & 31) << 19) | ((((u32)(byte_off >> 2)) & 0x3FFFu) << 5) | reg(rt));
    }
    void tbnz(u32 rt, u32 bit, s32 byte_off) {
        raw(((bit >> 5) << 31) | 0x37000000u | ((bit & 31) << 19) | ((((u32)(byte_off >> 2)) & 0x3FFFu) << 5) | reg(rt));
    }
    void br(u32 rn) { raw(0xD61F0000u | (reg(rn) << 5)); }
    void blr(u32 rn) { raw(0xD63F0000u | (reg(rn) << 5)); }
    void ret(u32 rn = 30) { raw(0xD65F0000u | (reg(rn) << 5)); }
    void nop() { raw(0xD503201Fu); }

    // Branch with byte offset computed from a previously recorded position.
    void b_to(size_t at, size_t target) { patch_branch(at, target); }
    void patch_branch(size_t at, size_t target) {
        if (at + 4 > pos) return;
        u32 w = rd32(out + at);
        s32 off = (s32)(target - at);
        w = (w & 0xFC000000u) | (((u32)(off >> 2)) & 0x03FFFFFFu);
        wr32(out + at, w);
    }
    void patch_bcond(size_t at, size_t target) {
        u32 w = rd32(out + at);
        s32 off = (s32)(target - at);
        w = (w & 0xFF00001Fu) | ((((u32)(off >> 2)) & 0x7FFFFu) << 5);
        wr32(out + at, w);
    }
    void patch_cbz(size_t at, size_t target) {
        u32 w = rd32(out + at);
        s32 off = (s32)(target - at);
        w = (w & 0xFF00001Fu) | ((((u32)(off >> 2)) & 0x7FFFFu) << 5);
        wr32(out + at, w);
    }
};

}  // namespace a64
