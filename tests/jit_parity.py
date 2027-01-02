#!/usr/bin/env python3
"""JIT parity tests: interpreter (x86-64 host, through jit_harness) vs. generated
AArch64 code executed under Unicorn.

Usage:  <venv python> tests/jit_parity.py [name-filter]
"""
import json
import os
import struct
import subprocess
import sys
import tempfile

try:
    from unicorn import *
    from unicorn.arm64_const import *
except ImportError:  # allow importing CASES without Unicorn (tests/jit_x64_parity.py)
    pass

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from mips_asm import *  # noqa: E402,F401,F403

EXE = os.path.join(HERE, 'jit_harness.exe' if os.name == 'nt' else 'jit_harness')
DATA = bytes(((i * 73 + 19) ^ ((i >> 8) * 37) ^ 0xA5) & 0xFF for i in range(DATA_SIZE))

CPU_ADDR = 0x10000000
SYS_ADDR = 0x20000000
CODE_ADDR = 0x40000000
STACK_ADDR = 0x50000000
STACK_TOP = 0x50008000
SENTINEL = 0x60000000
RAM_SIZE = 32 * 1024 * 1024

CASES = []


def case(name, cli=None):
    def deco(fn):
        CASES.append((name, fn, cli or {}))
        return fn
    return deco


def fnv1a(b):
    h = 14695981039346656037
    for x in b:
        h ^= x
        h = (h * 1099511628211) & 0xFFFFFFFFFFFFFFFF
    return h


def b_jump(a, label):
    a.j(label)
    a.nop()


def cond_block(a, emit, tag, delay_fn, taken, likely):
    """Emit a conditional branch test with distinguishable markers.

    S0 gets +1 on fallthrough, +2 on taken; S1 gets +1 on fallthrough;
    delay_fn normally bumps S2 (skipped for likely-not-taken by the CPU).
    """
    lbl_t = tag + '_t'
    lbl_done = tag + '_d'
    emit(lbl_t)
    delay_fn()
    a.addiu(S0, S0, 2 if not taken else 1)
    a.addiu(S1, S1, 1)
    b_jump(a, lbl_done)
    a.label(lbl_t)
    a.addiu(S0, S0, 2 if taken else 1)
    a.addiu(S1, S1, 3)
    a.label(lbl_done)


# ------------------------------------------------------------------ ALU
@case("alu32")
def t_alu32(a):
    a.li32(T0, 0x81234567)
    a.li32(T1, 0x7FFF0001)
    a.add(T2, T0, T1)
    a.addu(T3, T0, T1)
    a.sub(T4, T0, T1)
    a.subu(T5, T0, T1)
    a.and_(T6, T0, T1)
    a.or_(T7, T0, T1)
    a.xor(S0, T0, T1)
    a.nor(S1, T0, T1)
    a.slt(S2, T0, T1)
    a.sltu(S3, T0, T1)
    a.slt(S4, T1, T0)
    a.sltu(S5, T1, T0)
    # overflow / wrap
    a.li32(T0, 0x7FFFFFFF)
    a.li32(T1, 1)
    a.add(T2, T0, T1)
    a.addu(T3, T0, T1)
    a.sub(T4, T0, T1)
    a.subu(T5, T0, T1)
    a.li32(T0, 0x80000000)
    a.add(T2, T0, T0)
    a.sub(T3, T0, T1)
    # immediates
    a.li32(T0, 0xDEADBEEF)
    a.addi(T2, T0, -32768)
    a.addiu(T3, T0, 32767)
    a.addi(T4, T0, 0)
    a.addiu(T5, T0, 0xFFFF)
    a.li32(T1, 0x80000000)
    a.slti(S0, T1, 0)
    a.slti(S1, T1, -1)
    a.sltiu(S2, T1, 0)
    a.sltiu(S3, T1, -1)
    a.slti(T2, T1, 0x7FFF)
    a.sltiu(T3, T1, 0x7FFF)
    a.li64(T4, 0x123456789ABCDEF0)
    a.andi(T5, T4, 0xFFFF)
    a.ori(T6, T4, 0x8001)
    a.xori(T7, T4, 0xF0F0)
    a.li32(T0, 0x12345678)
    a.andi(S4, T0, 0)
    a.ori(S5, T0, 0)
    a.xori(S6, T0, 0xFFFF)
    a.lui(S7, 0x8000)
    a.lui(GP, 0)
    # 64-bit SLT on sign-extended vs zero patterns
    a.li64(T4, 0x8000000000000000)
    a.li64(T5, 0x7FFFFFFFFFFFFFFF)
    a.slt(S0, T4, T5)
    a.slt(S1, T5, T4)
    a.sltu(S2, T4, T5)
    a.sltu(S3, T5, T4)
    a.slti(S4, T4, 0)
    a.sltiu(S5, T4, 0)
    # destination r0 must be ignored
    a.add(ZERO, T0, T1)
    a.li32(ZERO, 0x1234)
    a.lui(ZERO, 0xFFFF)
    a.daddu(ZERO, T4, T4)
    a.addi(ZERO, T0, 1)


@case("shift32")
def t_shift32(a):
    a.li32(T0, 0x80F1F283)
    a.sll(T1, T0, 0)
    a.sll(T2, T0, 1)
    a.sll(T3, T0, 31)
    a.srl(T4, T0, 4)
    a.sra(T5, T0, 4)
    a.sra(T6, T0, 31)
    a.srl(T7, T0, 31)
    a.li32(S0, 31)
    a.sllv(S1, T0, S0)
    a.srlv(S2, T0, S0)
    a.srav(S3, T0, S0)
    a.li32(S0, 0x24)
    a.sllv(S4, T0, S0)
    a.srlv(S5, T0, S0)
    a.srav(S6, T0, S0)
    a.li64(S0, 0x123456789ABCDEF0)
    a.sllv(S7, T0, S0)
    a.srlv(S7, T0, S0)
    a.srav(GP, T0, ZERO)
    a.sll(ZERO, T0, 4)


@case("shift64")
def t_shift64(a):
    a.li64(T0, 0x8123456789ABCDEF)
    a.dsll(T1, T0, 0)
    a.dsll(T2, T0, 1)
    a.dsll(T3, T0, 63)
    a.dsrl(T4, T0, 0)
    a.dsrl(T5, T0, 13)
    a.dsrl(T6, T0, 63)
    a.dsra(T7, T0, 0)
    a.dsra(S0, T0, 13)
    a.dsra(S1, T0, 63)
    a.dsll32(S2, T0, 0)
    a.dsll32(S3, T0, 5)
    a.dsrl32(S4, T0, 0)
    a.dsrl32(S5, T0, 31)
    a.dsra32(S6, T0, 0)
    a.dsra32(S7, T0, 31)
    a.li32(T1, 7)
    a.dsllv(S0, T0, T1)
    a.dsrlv(S1, T0, T1)
    a.dsrav(S2, T0, T1)
    a.li32(T1, 63)
    a.dsllv(S3, T0, T1)
    a.dsrlv(S4, T0, T1)
    a.dsrav(S5, T0, T1)
    a.li32(T1, 70)
    a.dsrav(S6, T0, T1)
    a.dsllv(ZERO, T0, T1)
    a.dsra(ZERO, T0, 3)


@case("mul_hi_lo")
def t_mul(a):
    a.li32(T0, 0xFFFFF123)
    a.li32(T1, 0x00012345)
    a.mult(T0, T1)
    a.mfhi(T2)
    a.mflo(T3)
    a.mult(T0, T1, T4)
    a.mfhi(T5)
    a.mflo(T6)
    a.multu(T0, T1)
    a.mfhi(T7)
    a.mflo(S0)
    a.multu(T0, T1, S1)
    a.mfhi(S2)
    a.mflo(S3)
    a.li64(T2, 0x1122334455667788)
    a.mthi(T2)
    a.li64(T3, 0x99AABBCCDDEEFF00)
    a.mtlo(T3)
    a.mfhi(S4)
    a.mflo(S5)
    a.li32(T0, 0x80000000)
    a.li32(T1, 0xFFFFFFFF)
    a.mult(T0, T1, T2)
    a.mfhi(S6)
    a.mflo(S7)
    a.multu(T0, T1, T3)
    a.mfhi(GP)
    a.mflo(FP)
    a.mfhi(ZERO)
    a.mflo(ZERO)


@case("misc_sa_mov")
def t_misc(a):
    a.li32(T0, 0xABCDE123)
    a.mtsa(T0)
    a.mfsa(T1)
    a.mtsab(T0, 0x5)
    a.mfsa(T2)
    a.mtsah(T0, 0x2)
    a.mfsa(T3)
    a.li32(S0, 0x1234)
    a.mfsa(S1)
    a.li32(T4, 0)
    a.li32(T5, 0xCAFEBABE)
    a.li64(T6, 0x1122334455667788)
    a.movz(T7, T5, T4)
    a.movn(T7, T6, T4)
    a.li32(T4, 1)
    a.movz(T7, T6, T4)
    a.movn(T7, T6, T4)
    a.li64(T4, 0x0000000100000000)
    a.li32(T7, 0x55)
    a.movz(T7, T6, T4)
    a.movn(T7, T6, T4)
    a.movz(ZERO, T6, ZERO)
    a.movn(ZERO, T6, T4)
    a.mfsa(ZERO)


# ------------------------------------------------------------------ memory
@case("loadstore")
def t_loadstore(a):
    a.li32(T0, DATA_ADDR)
    a.li32(T1, 0x20101000)
    a.li32(T2, 0x80101000)
    a.li32(T3, 0xA0101000)
    a.li32(T4, 0x30101000)
    a.li32(T5, 0xB0101000)
    a.lw(T6, 0, T0)
    a.lw(T7, 4, T1)
    a.lw(S0, 8, T2)
    a.lw(S1, 12, T3)
    a.lw(S2, 16, T4)
    a.lw(S3, 20, T5)
    a.lb(S4, 1, T0)
    a.lbu(S5, 2, T0)
    a.lh(S6, 6, T0)
    a.lhu(S7, 8, T1)
    a.lwu(T8, 12, T0)
    a.ld(T9, 24, T0)
    a.lb(A0, 31, T0)
    a.lh(A1, 34, T0)
    a.li32(A2, DATA_ADDR + 0x800)
    a.lw(A3, -16, A2)
    a.lh(V0, -6, A2)
    a.ld(V1, -8, A2)
    a.lbu(A0, 0, T2)
    a.lhu(A1, 2, T3)
    a.lwu(A2, 4, T4)
    # stores (through various mirrors)
    a.li64(GP, 0x0123456789ABCDEF)
    a.sw(GP, 64, T0)
    a.sd(GP, 72, T0)
    a.sh(GP, 82, T0)
    a.sb(GP, 85, T0)
    a.sw(GP, 96, T1)
    a.sd(GP, 104, T2)
    a.sh(GP, 114, T3)
    a.sb(GP, 117, T4)
    a.lw(T6, 96, T0)
    a.ld(T7, 104, T3)
    a.lh(S0, 114, T5)
    a.lbu(S1, 117, T0)
    a.ld(S2, 72, T2)
    a.lw(S3, 84, T1)
    # byte/half sign extension edge values
    a.li32(A0, 0x8080FF7F)
    a.sw(A0, 128, T0)
    a.lb(A1, 128, T0)
    a.lbu(A2, 128, T0)
    a.lh(A3, 128, T0)
    a.lhu(V0, 130, T0)
    a.lw(V1, 128, T0)
    a.lwu(GP, 128, T0)
    a.ld(FP, 128, T0)
    # loads into r0 ignored
    a.lw(ZERO, 0, T0)
    a.ld(ZERO, 8, T0)
    a.lb(ZERO, 1, T0)
    a.lbu(ZERO, 2, T0)


@case("delay_loadstore")
def t_delay_ls(a):
    a.li32(S7, DATA_ADDR)
    a.li32(T0, 0x11223344)
    a.beq(ZERO, ZERO, 'l1')
    a.sw(T0, 512, S7)
    a.addiu(S1, S1, 99)
    a.label('l1')
    a.lw(T1, 512, S7)
    a.beq(ZERO, ZERO, 'l2')
    a.lw(T2, 512, S7)
    a.addiu(S1, S1, 98)
    a.label('l2')
    a.addu(S2, T1, T2)
    a.beq(T1, ZERO, 'l3')
    a.sb(T0, 516, S7)
    a.label('l3')
    a.lbu(T3, 516, S7)
    a.addu(S3, S2, T3)


# ------------------------------------------------------------------ branches
@case("branch_cond")
def t_branch_cond(a):
    a.li32(S0, 0)
    a.li32(S1, 0)
    a.li32(S2, 0)
    a.li32(T0, 5)
    a.li32(T1, 5)
    a.li32(T2, 9)
    a.li32(T3, 0xFFFFFFFB)   # -5
    a.li64(T4, 0x0000000100000005)
    a.li64(T5, 0xFFFFFFFFFFFFFFFB)
    a.li64(T6, 0xFFFFFFFF00000000)
    delay = lambda: a.addiu(S2, S2, 1)
    cond_block(a, lambda l: a.beq(T0, T1, l), 'beq_t', delay, True, False)
    cond_block(a, lambda l: a.beq(T0, T2, l), 'beq_nt', delay, False, False)
    cond_block(a, lambda l: a.beq(T0, T4, l), 'beq_hi_nt', delay, False, False)
    cond_block(a, lambda l: a.bne(T0, T4, l), 'bne_hi_t', delay, True, False)
    cond_block(a, lambda l: a.bne(T0, T1, l), 'bne_nt', delay, False, False)
    cond_block(a, lambda l: a.blez(T3, l), 'blez_t', delay, True, False)
    cond_block(a, lambda l: a.blez(T0, l), 'blez_nt', delay, False, False)
    cond_block(a, lambda l: a.blez(T5, l), 'blez64_t', delay, True, False)
    cond_block(a, lambda l: a.blez(T4, l), 'blez64_nt', delay, False, False)
    cond_block(a, lambda l: a.bgtz(T0, l), 'bgtz_t', delay, True, False)
    cond_block(a, lambda l: a.bgtz(T3, l), 'bgtz_nt', delay, False, False)
    cond_block(a, lambda l: a.bgtz(T4, l), 'bgtz64_t', delay, True, False)
    cond_block(a, lambda l: a.beql(T0, T1, l), 'beql_t', delay, True, True)
    cond_block(a, lambda l: a.beql(T0, T2, l), 'beql_nt', delay, False, True)
    cond_block(a, lambda l: a.bnel(T0, T2, l), 'bnel_t', delay, True, True)
    cond_block(a, lambda l: a.bnel(T0, T1, l), 'bnel_nt', delay, False, True)
    cond_block(a, lambda l: a.blezl(T3, l), 'blezl_t', delay, True, True)
    cond_block(a, lambda l: a.blezl(T0, l), 'blezl_nt', delay, False, True)
    cond_block(a, lambda l: a.bgtzl(T0, l), 'bgtzl_t', delay, True, True)
    cond_block(a, lambda l: a.bgtzl(T3, l), 'bgtzl_nt', delay, False, True)
    cond_block(a, lambda l: a.bltz(T3, l), 'bltz_t', delay, True, False)
    cond_block(a, lambda l: a.bltz(T0, l), 'bltz_nt', delay, False, False)
    cond_block(a, lambda l: a.bgez(T0, l), 'bgez_t', delay, True, False)
    cond_block(a, lambda l: a.bgez(T3, l), 'bgez_nt', delay, False, False)
    cond_block(a, lambda l: a.bltzl(T3, l), 'bltzl_t', delay, True, True)
    cond_block(a, lambda l: a.bltzl(T0, l), 'bltzl_nt', delay, False, True)
    cond_block(a, lambda l: a.bgezl(T0, l), 'bgezl_t', delay, True, True)
    cond_block(a, lambda l: a.bgezl(T3, l), 'bgezl_nt', delay, False, True)
    cond_block(a, lambda l: a.bltz(T6, l), 'bltz64_t', delay, True, False)
    cond_block(a, lambda l: a.blez(T6, l), 'blez64b_t', delay, True, False)
    cond_block(a, lambda l: a.bgtz(T4, l), 'bgtz64b_t', delay, True, False)


@case("branch_link")
def t_branch_link(a):
    a.li32(S0, 0)
    a.li32(S1, 0)
    a.li32(S2, 0)
    a.li32(T3, 0xFFFFFFFE)   # -2
    a.li32(T0, 6)
    delay = lambda: a.addiu(S2, S2, 1)
    cond_block(a, lambda l: a.bltzal(T3, l), 'bltzal_t', delay, True, False)
    a.addu(S1, S1, RA)
    cond_block(a, lambda l: a.bgezal(T3, l), 'bgezal_nt', delay, False, False)
    a.addu(S1, S1, RA)
    cond_block(a, lambda l: a.bltzall(T3, l), 'bltzall_t', delay, True, True)
    a.addu(S1, S1, RA)
    cond_block(a, lambda l: a.bgezall(T3, l), 'bgezall_nt', delay, False, True)
    a.addu(S1, S1, RA)
    cond_block(a, lambda l: a.bgezal(T0, l), 'bgezal_t', delay, True, False)
    a.addu(S1, S1, RA)


@case("jumps")
def t_jumps(a):
    a.li32(S0, 0)
    a.li32(S1, 0)
    a.jal('sub1')
    a.addiu(S0, S0, 1)
    a.addiu(S1, S1, 2)
    a.la(T9, 'sub2')
    a.jalr(T8, T9)
    a.addiu(S0, S0, 3)
    a.addu(S1, S1, T8)
    a.j('after')
    a.addiu(S0, S0, 4)
    a.label('sub1')
    a.addu(S1, S1, RA)
    a.jr(RA)
    a.addiu(S0, S0, 10)
    a.label('sub2')
    a.addiu(S1, S1, 100)
    a.jr(T8)
    a.addiu(S0, S0, 20)
    a.label('after')
    # JR through register loaded at runtime with computed address
    a.la(T9, 'target3')
    a.addu(T9, T9, ZERO)
    a.jr(T9)
    a.addiu(S0, S0, 30)
    a.addiu(S0, S0, 31)   # unreachable when jump works
    a.label('target3')
    a.addiu(S0, S0, 40)
    a.nop()


@case("loops")
def t_loops(a):
    a.li32(S0, 0)
    a.li32(T0, 10)
    a.li32(S7, DATA_ADDR)
    a.label('loop')
    a.lw(T1, 0, S7)
    a.addu(S0, S0, T1)
    a.addiu(T0, T0, -1)
    a.bne(T0, ZERO, 'loop')
    a.addiu(S7, S7, 4)
    a.sw(S0, 128, S7)
    a.li32(T0, 7)
    a.li32(T1, 0)
    a.label('loop2')
    a.addiu(T1, T1, 3)
    a.bgtz(T0, 'loop2')
    a.addiu(T0, T0, -1)
    a.addu(S2, T1, ZERO)
    a.sw(S2, 132, S7)
    # sum bytes with lbu in a loop
    a.li32(T0, 32)
    a.li32(T1, 0)
    a.li32(S7, DATA_ADDR)
    a.label('loop3')
    a.lbu(T2, 0, S7)
    a.addu(T1, T1, T2)
    a.addiu(S7, S7, 1)
    a.addiu(T0, T0, -1)
    a.bne(T0, ZERO, 'loop3')
    a.nop()
    a.sw(T1, 136, S7)


# ------------------------------------------------------------------ COP branches / ERET
@case("bc1_true", cli={'--fcr31': 0x00800000})
@case("bc1_false", cli={'--fcr31': 0})
def t_bc1(a):
    a.li32(S0, 0)
    a.li32(S1, 0)
    a.li32(S2, 0)
    delay = lambda: a.addiu(S2, S2, 1)
    cond_block(a, lambda l: a.bc1f(l), 'bc1f', delay, False if a._c1 else True, False)
    cond_block(a, lambda l: a.bc1t(l), 'bc1t', delay, not a._c1, False)
    cond_block(a, lambda l: a.bc1fl(l), 'bc1fl', delay, False if a._c1 else True, True)
    cond_block(a, lambda l: a.bc1tl(l), 'bc1tl', delay, not a._c1, True)


@case("bc2_true", cli={'--vpu-stat': 0x100})
@case("bc2_false", cli={'--vpu-stat': 0})
def t_bc2(a):
    a.li32(S0, 0)
    a.li32(S1, 0)
    a.li32(S2, 0)
    delay = lambda: a.addiu(S2, S2, 1)
    cond_block(a, lambda l: a.bc2f(l), 'bc2f', delay, False if a._c1 else True, False)
    cond_block(a, lambda l: a.bc2t(l), 'bc2t', delay, not a._c1, False)
    cond_block(a, lambda l: a.bc2fl(l), 'bc2fl', delay, False if a._c1 else True, True)
    cond_block(a, lambda l: a.bc2tl(l), 'bc2tl', delay, not a._c1, True)


def _eret_prog(a):
    a.addiu(S0, ZERO, 1)
    a.addiu(S2, ZERO, 7)
    a.eret()
    a.addiu(S3, ZERO, 100)   # must not execute
    a.addiu(S3, S3, 100)
    a.label('epc_target')
    a.addiu(S1, S1, 1)
    a.j(STOP_PC)
    a.nop()
    a.label('err_target')
    a.addiu(S1, S1, 2)
    a.j(STOP_PC)
    a.nop()


@case("eret_exl", cli={'--status': 0x2, '--epc': ('label', 'epc_target'), '--erreepc': ('label', 'err_target')})
def t_eret_exl(a):
    _eret_prog(a)


@case("eret_erl", cli={'--status': 0x4, '--epc': ('label', 'epc_target'), '--erreepc': ('label', 'err_target')})
def t_eret_erl(a):
    _eret_prog(a)


@case("eret_erlexl", cli={'--status': 0x6, '--epc': ('label', 'epc_target'), '--erreepc': ('label', 'err_target')})
def t_eret_both(a):
    _eret_prog(a)


@case("nops_special")
def t_nops(a):
    a.li32(T0, 0)
    a.li32(S0, 0)
    a.cache(0, 0, T0)
    a.cache(0x1F, 3, T0)
    a.pref(0x1E, 5, T0)
    a.sync()
    a.sll(ZERO, T0, 0)
    a.nop()
    # unaligned-looking prefetch/cache still treated as nop
    a.cache(0x14, 0x7FF, T0)
    a.pref(0, 0xFFF, T0)


# ------------------------------------------------------------------ driver
def run_case(name, fn, cli_tmpl, filt=None):
    if filt and filt not in name:
        return None
    a = Asm()
    # set flag used by bc1/bc2 tests
    a._c1 = bool(cli_tmpl.get('--fcr31', 0) & 0x00800000) if '--fcr31' in cli_tmpl else bool(cli_tmpl.get('--vpu-stat', 0) & 0x100)
    fn(a)
    if not fn.__name__.startswith('t_eret'):
        a.j(STOP_PC)
        a.nop()
    words = a.assemble()
    code = b''.join(struct.pack('<I', w) for w in words)
    if len(code) > 0x1000:
        return False, f'code too large ({len(code)} bytes)'
    image = code + b'\x00' * (0x1000 - len(code)) + DATA
    with tempfile.NamedTemporaryFile(delete=False, suffix='.bin') as tf:
        tf.write(image)
        binpath = tf.name
    args = [EXE, binpath]
    for k, v in cli_tmpl.items():
        if isinstance(v, tuple) and v[0] == 'label':
            v = a.base + a.labels[v[1]]
        args += [k, str(v)]
    try:
        proc = subprocess.run(args, capture_output=True, text=True, timeout=60)
        if proc.returncode not in (0, 1) or not proc.stdout.strip().startswith('{'):
            return False, f'harness failed rc={proc.returncode}: {proc.stderr[:400]} {proc.stdout[:200]}'
        js = json.loads(proc.stdout)
    finally:
        try:
            os.unlink(binpath)
        except OSError:
            pass
    if not js['ok']:
        return False, f"interpreter error: {js['err']} (steps={js['steps']} pc={js['final']['pc']:#x}) stderr={proc.stderr.strip()[:300]}"

    O = js['offsets']
    H = js['helpers']
    init = js['init']
    exp = js['final']
    base = js['base']
    end_pc = js['end']

    mu = Uc(UC_ARCH_ARM64, UC_MODE_ARM)
    mu.mem_map(CPU_ADDR, 0x10000, UC_PROT_ALL)
    ram_off = O['ram']
    sys_size = (ram_off + RAM_SIZE + 0xFFF) & ~0xFFF
    mu.mem_map(SYS_ADDR, sys_size, UC_PROT_ALL)
    ram_addr = SYS_ADDR + ram_off
    code_blob = bytes.fromhex(js['code_hex'])
    code_map = max(0x1000, (len(code_blob) + 0xFFF) & ~0xFFF)
    mu.mem_map(CODE_ADDR, code_map, UC_PROT_ALL)
    mu.mem_write(CODE_ADDR, code_blob)
    mu.mem_map(STACK_ADDR, 0x10000, UC_PROT_ALL)
    mu.mem_map(SENTINEL, 0x1000, UC_PROT_ALL)
    mu.mem_write(SENTINEL, struct.pack('<I', 0xD65F03C0))  # ret
    mapped_pages = {CPU_ADDR, SYS_ADDR, CODE_ADDR, STACK_ADDR, SENTINEL}
    for hv in H.values():
        pg = hv & ~0xFFF
        if pg not in mapped_pages:
            mu.mem_map(pg, 0x1000, UC_PROT_ALL)
            mapped_pages.add(pg)
        mu.mem_write(hv, struct.pack('<I', 0xD65F03C0))

    def w32(addr, v):
        mu.mem_write(addr, struct.pack('<I', v & 0xFFFFFFFF))

    def w64(addr, v):
        mu.mem_write(addr, struct.pack('<Q', v & 0xFFFFFFFFFFFFFFFF))

    def r32(addr):
        return struct.unpack('<I', mu.mem_read(addr, 4))[0]

    def r64(addr):
        return struct.unpack('<Q', mu.mem_read(addr, 8))[0]

    blocks = {b['pc']: b['off'] for b in js['blocks']}

    def reset_machine():
        mu.mem_write(CPU_ADDR, b'\x00' * 0x10000)
        for r in range(32):
            w64(CPU_ADDR + O['gpr'] + r * 16, init['gpr0'][r])
            w64(CPU_ADDR + O['gpr'] + r * 16 + 8, init['gpr1'][r])
        w64(CPU_ADDR + O['lo'], init['lo'][0])
        w64(CPU_ADDR + O['lo'] + 8, init['lo'][1])
        w64(CPU_ADDR + O['hi'], init['hi'][0])
        w64(CPU_ADDR + O['hi'] + 8, init['hi'][1])
        w32(CPU_ADDR + O['sa'], init['sa'])
        w32(CPU_ADDR + O['pc'], init['pc'])
        w32(CPU_ADDR + O['stop'], init['stop'])
        w32(CPU_ADDR + O['stop_pc'], init['stop_pc'])
        for i in range(32):
            w32(CPU_ADDR + O['cop0'] + 4 * i, init['cop0'][i])
        w32(CPU_ADDR + O['fcr31'], init['fcr31'])
        w32(CPU_ADDR + O['vpu'], init['vpu'])
        w64(CPU_ADDR + O['sys'], SYS_ADDR)
        mu.mem_write(ram_addr + base, image)

    def collect_diffs():
        act = {
            'gpr0': [r64(CPU_ADDR + O['gpr'] + r * 16) for r in range(32)],
            'gpr1': [r64(CPU_ADDR + O['gpr'] + r * 16 + 8) for r in range(32)],
            'lo': [r64(CPU_ADDR + O['lo']), r64(CPU_ADDR + O['lo'] + 8)],
            'hi': [r64(CPU_ADDR + O['hi']), r64(CPU_ADDR + O['hi'] + 8)],
            'sa': r32(CPU_ADDR + O['sa']),
            'pc': r32(CPU_ADDR + O['pc']),
            'stop': r32(CPU_ADDR + O['stop']),
            'stop_pc': r32(CPU_ADDR + O['stop_pc']),
            'fcr31': r32(CPU_ADDR + O['fcr31']),
            'vpu': r32(CPU_ADDR + O['vpu']),
            'cop0': [r32(CPU_ADDR + O['cop0'] + 4 * i) for i in range(32)],
        }
        diffs = []
        for k in ('gpr0', 'gpr1'):
            for i in range(32):
                if act[k][i] != exp[k][i]:
                    diffs.append(f'{k}[{i}] got {act[k][i]:#x} want {exp[k][i]:#x}')
        for k in ('lo', 'hi'):
            for i in range(2):
                if act[k][i] != exp[k][i]:
                    diffs.append(f'{k}[{i}] got {act[k][i]:#x} want {exp[k][i]:#x}')
        for k in ('sa', 'pc', 'stop', 'stop_pc', 'fcr31', 'vpu'):
            if act[k] != exp[k]:
                diffs.append(f'{k} got {act[k]:#x} want {exp[k]:#x}')
        for i in range(32):
            if act['cop0'][i] != exp['cop0'][i]:
                diffs.append(f'cop0[{i}] got {act["cop0"][i]:#x} want {exp["cop0"][i]:#x}')
        exp_hash = int(js['data_hash'])
        got_hash = fnv1a(mu.mem_read(ram_addr + base + 0x1000, 0x2000))
        if got_hash != exp_hash:
            diffs.append(f'data hash got {got_hash} want {exp_hash}')
        return diffs

    st = {'next': None, 'slow': None, 'returned': False, 'chain': False, 'chain_to': 0}

    def h_next(uc, address, size, ud):
        pc = uc.reg_read(UC_ARM64_REG_X1) & 0xFFFFFFFF
        st['next'] = pc
        w32(CPU_ADDR + O['pc'], pc)
        # In chain mode mimic ee_jit_next() returning the next block entry pointer,
        # which makes the generated epilogue branch directly into the next block.
        off_n = blocks.get(pc) if st['chain'] else None
        if off_n is not None:
            st['chain_to'] += 1
            uc.reg_write(UC_ARM64_REG_X0, CODE_ADDR + off_n)
        else:
            uc.reg_write(UC_ARM64_REG_X0, 0)
        uc.reg_write(UC_ARM64_REG_PC, uc.reg_read(UC_ARM64_REG_X30))

    def h_slow(uc, address, size, ud):
        st['slow'] = (uc.reg_read(UC_ARM64_REG_X1) & 0xFFFFFFFF,
                      uc.reg_read(UC_ARM64_REG_X2) & 0xFFFFFFFF)
        uc.emu_stop()

    def h_sentinel(uc, address, size, ud):
        st['returned'] = True
        uc.emu_stop()

    mu.hook_add(UC_HOOK_CODE, h_next, None, H['next'], H['next'])
    mu.hook_add(UC_HOOK_CODE, h_slow, None, H['slow'], H['slow'])
    mu.hook_add(UC_HOOK_CODE, h_sentinel, None, SENTINEL, SENTINEL)

    def setup_call(off):
        mu.reg_write(UC_ARM64_REG_X0, CPU_ADDR)
        mu.reg_write(UC_ARM64_REG_X30, SENTINEL)
        mu.reg_write(UC_ARM64_REG_SP, STACK_TOP)

    # Mode 1: one block per emu_start() call, every block entered with X0 = EeCpu*.
    reset_machine()
    pc = base
    nblocks = 0
    fail = None
    while pc != end_pc:
        off = blocks.get(pc)
        if off is None:
            fail = f'no translated block for pc={pc:#x}'
            break
        st['next'] = None
        st['slow'] = None
        st['returned'] = False
        setup_call(off)
        try:
            mu.emu_start(CODE_ADDR + off, 0, 0, 200000)
        except UcError as ex:
            fail = f'unicorn error at pc={pc:#x} (block off {off:#x}): {ex}'
            break
        if st['slow'] is not None:
            fail = f"slow path called at pc={pc:#x}: insn={st['slow'][0]:#010x} cur={st['slow'][1]:#x}"
            break
        if not st['returned']:
            fail = f'block at pc={pc:#x} did not return (timeout/count)'
            break
        if st['next'] is None:
            fail = f'block at pc={pc:#x} returned without ee_jit_next'
            break
        pc = st['next']
        nblocks += 1
        if nblocks > 500000:
            fail = 'too many blocks'
            break
    if fail is None:
        diffs = collect_diffs()
        if diffs:
            fail = 'state mismatch: ' + '; '.join(diffs[:8])
    if fail:
        return False, fail

    # Mode 2: let blocks chain through the generated epilogue (br to next entry with
    # X0 = EeCpu*), as ee_jit_next() does on AArch64/Switch.
    reset_machine()
    st['next'] = None
    st['slow'] = None
    st['returned'] = False
    st['chain'] = True
    st['chain_to'] = 0
    setup_call(blocks[base])
    try:
        mu.emu_start(CODE_ADDR + blocks[base], 0, 0, 5000000)
    except UcError as ex:
        return False, f'unicorn error in chained run: {ex}'
    if st['slow'] is not None:
        return False, f"slow path called in chained run: insn={st['slow'][0]:#010x} cur={st['slow'][1]:#x}"
    if not st['returned']:
        return False, 'chained run did not return to sentinel (timeout/count)'
    diffs = collect_diffs()
    if diffs:
        return False, 'state mismatch (chained blocks): ' + '; '.join(diffs[:8])
    return True, (f'ok ({len(js["blocks"])} blocks, {nblocks} block runs, '
                  f'{st["chain_to"]} chain transitions, {js["steps"]} interp steps)')


def main():
    filt = sys.argv[1] if len(sys.argv) > 1 else None
    if not os.path.exists(EXE):
        print(f'missing {EXE}; build tests/jit_harness first')
        return 2
    passed = failed = 0
    for name, fn, cli in CASES:
        if filt and filt not in name:
            continue
        ok, msg = run_case(name, fn, cli, None)
        print(f'[{"PASS" if ok else "FAIL"}] {name}: {msg}')
        if ok:
            passed += 1
        else:
            failed += 1
    print(f'\n{passed} passed, {failed} failed')
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
