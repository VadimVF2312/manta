#!/usr/bin/env python3
"""End-to-end tests for the Manta machine running real ELF images on the PC runner.

Each test assembles a small MIPS R5900 program, wraps it in an ELF32 (ET_EXEC)
image, runs build_pc/manta.exe headless and checks the exit code, the log and/or
a BMP screenshot written from the GS output buffer.

Usage:  python tests/e2e.py [name-filter]
"""
import os
import struct
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
from mips_asm import *  # noqa: E402,F401,F403
from disc_images import (build_iso9660, build_udf, wrap_raw2352,  # noqa: E402
                         write_iso9660, write_udf, SECTOR as DISC_SECTOR)

EXE = os.path.join(ROOT, 'build_pc', 'manta.exe')
DATA_OFF = 0x1000          # data blob lives at PROG_BASE + DATA_OFF
DATA_BASE = PROG_BASE + DATA_OFF


# ------------------------------------------------------------------ ELF builder
def build_elf(words, data=b'', base=PROG_BASE, gp=0, extra_mem=0):
    code = b''.join(struct.pack('<I', w & 0xFFFFFFFF) for w in words)
    if len(code) > DATA_OFF:
        raise ValueError('program does not fit before the data section')
    payload = code + b'\x00' * (DATA_OFF - len(code)) + data
    hdr_size = 0x100
    # ELF32 header (52 bytes) + 2 program headers (32 bytes each)
    ehdr = struct.pack('<4sBBBBB7sHHIIIIIHHHHHH',
                       b'\x7fELF', 1, 1, 1, 0, 0, b'\x00' * 7,
                       2, 8, 1,
                       base, 52, 0, gp,
                       52, 32, 2, 40, 0, 0)
    assert len(ehdr) == 52
    # PT_LOAD covering code + data (+ optional bss)
    ph_load = struct.pack('<IIIIIIII', 1, hdr_size, base, base, len(payload), len(payload) + extra_mem, 7, 0x1000)
    # PT_MIPS_REGINFO: ri_gprmask, ri_cprmask[4], ri_gp_value
    reginfo_off = 0x80
    ph_info = struct.pack('<IIIIIIII', 0x70000000, reginfo_off, 0, 0, 24, 24, 4, 4)
    reginfo = struct.pack('<IIIIII', 0, 0, 0, 0, 0, gp)
    head = ehdr + ph_load + ph_info
    head += b'\x00' * (reginfo_off - len(head)) + reginfo
    head += b'\x00' * (hdr_size - len(head))
    return head + payload


class Data:
    def __init__(self, base=DATA_BASE):
        self.base = base
        self.buf = bytearray()

    def addr(self):
        return self.base + len(self.buf)

    def align(self, n):
        while len(self.buf) % n:
            self.buf.append(0)

    def word(self, v):
        self.align(4)
        a = self.addr()
        self.buf += struct.pack('<I', v & 0xFFFFFFFF)
        return a

    def words(self, *vals):
        self.align(4)
        a = self.addr()
        for v in vals:
            self.buf += struct.pack('<I', v & 0xFFFFFFFF)
        return a

    def qword(self, v):
        self.align(8)
        a = self.addr()
        self.buf += struct.pack('<Q', v & 0xFFFFFFFFFFFFFFFF)
        return a

    def raw(self, b):
        a = self.addr()
        self.buf += b
        return a

    def cstr(self, s):
        return self.raw(s.encode('ascii') + b'\x00')


# ------------------------------------------------------------------ asm helpers
def mtc0(a, rt, rd):
    a.emit((0x10 << 26) | (0x04 << 21) | (rt << 16) | (rd << 11))


def mfc0(a, rt, rd):
    a.emit((0x10 << 26) | (rt << 16) | (rd << 11))


def ei(a):
    a.emit(0x42000038)


def di(a):
    a.emit(0x42000039)


def call(a, fn):
    """li v1, fn; syscall ; returns after the syscall."""
    a.addiu(V1, ZERO, fn)
    a.syscall()


def exit_with(a, code_reg=None, code=0):
    if code_reg is None:
        a.addiu(A0, ZERO, code)
    else:
        a.addu(A0, ZERO, code_reg)
    a.addiu(V1, ZERO, 0x04)
    a.syscall()


# ------------------------------------------------------------------ runner
def run_elf(elf_bytes, extra_args=(), timeout=30):
    with tempfile.TemporaryDirectory() as td:
        elf_path = os.path.join(td, 'test.elf')
        log_path = os.path.join(td, 'manta.log')
        with open(elf_path, 'wb') as f:
            f.write(elf_bytes)
        args = [EXE, '--elf', elf_path, '--no-window', '--log', log_path, '--stats']
        args += list(extra_args)
        proc = subprocess.run(args, capture_output=True, text=True, timeout=timeout)
        log = ''
        if os.path.exists(log_path):
            with open(log_path, 'r', encoding='utf-8', errors='replace') as f:
                log = f.read()
        return proc, log


def run_iso(image_bytes, timeout=30):
    with tempfile.TemporaryDirectory() as td:
        img_path = os.path.join(td, 'disc.iso')
        log_path = os.path.join(td, 'manta.log')
        with open(img_path, 'wb') as f:
            f.write(image_bytes)
        args = [EXE, '--iso', img_path, '--no-window', '--log', log_path, '--stats']
        proc = subprocess.run(args, capture_output=True, text=True, timeout=timeout)
        log = ''
        if os.path.exists(log_path):
            with open(log_path, 'r', encoding='utf-8', errors='replace') as f:
                log = f.read()
        return proc, log


# ------------------------------------------------------------------ disc image guests
BOOT_NAME = 'SLUS_123.45'
NESTED_PATH = 'cdrom0:\\DATA\\STAGE2.ELF;1'


def build_disc_stage1_elf():
    """Boot ELF: checks its argv[0], prints a marker, then _LoadExecPS2()s stage 2."""
    d = Data()
    msg = d.cstr('stage1-ok\n')
    nested = d.cstr(NESTED_PATH)
    a = Asm()
    a.lw(T0, 4, A0)             # argc
    a.addiu(T1, ZERO, 1)
    a.bne(T0, T1, 'fail')
    a.nop()
    a.lw(T2, 8, A0)             # argv[0]
    a.lw(T3, 0, T2)
    a.li32(T4, 0x53554C53)      # "SLUS"
    a.bne(T3, T4, 'fail')
    a.nop()
    a.li32(A0, msg)
    a.addiu(V1, ZERO, 0x75)     # _print
    a.syscall()
    # Nested argv is built at 0x00380000 so loading stage 2 (which overwrites
    # PROG_BASE..0x101xxx) cannot clobber the argument strings.
    a.li32(S0, 0x00380000)
    for off, val in ((0x00, 0x47415453),   # "STAG"
                     (0x04, 0x00003245),   # "E2\0\0"
                     (0x08, 0x7473656E),   # "nest"
                     (0x0C, 0x6F2D6465),   # "ed-o"
                     (0x10, 0x0000006B)):  # "k\0\0\0"
        a.li32(T0, val)
        a.sw(T0, off, S0)
    a.li32(T0, 0x00380000)
    a.sw(T0, 0x20, S0)          # argv[0] -> "STAGE2"
    a.li32(T0, 0x00380008)
    a.sw(T0, 0x24, S0)          # argv[1] -> "nested-ok"
    a.li32(A0, nested)
    a.addiu(A1, ZERO, 2)
    a.addiu(A2, S0, 0x20)
    call(a, 0x06)               # _LoadExecPS2
    exit_with(a, code=1)        # only reached if _LoadExecPS2 returns without executing
    a.label('fail')
    exit_with(a, code=2)
    return build_elf(a.assemble(), bytes(d.buf))


def build_disc_stage2_elf():
    """Second ELF loaded from the disc: LoadExecPS2 prepends the executable path."""
    d = Data()
    msg = d.cstr('stage2-ok\n')
    a = Asm()
    a.lw(T0, 4, A0)             # argc: caller's 2 args + path = 3
    a.addiu(T1, ZERO, 3)
    a.bne(T0, T1, 'fail')
    a.nop()
    a.lw(T2, 8, A0)             # argv[0] = executable path
    a.lw(T3, 0, T2)
    a.li32(T4, 0x6F726463)      # "cdro"
    a.bne(T3, T4, 'fail')
    a.nop()
    a.lw(T2, 12, A0)            # argv[1] = caller's argv[0] ("STAGE2")
    a.lw(T3, 0, T2)
    a.li32(T4, 0x47415453)      # "STAG"
    a.bne(T3, T4, 'fail')
    a.nop()
    a.lw(T2, 16, A0)            # argv[2] = caller's argv[1] ("nested-ok")
    a.lw(T3, 0, T2)
    a.li32(T4, 0x7473656E)      # "nest"
    a.bne(T3, T4, 'fail')
    a.nop()
    a.lw(T3, 4, T2)
    a.li32(T4, 0x6F2D6465)      # "ed-o"
    a.bne(T3, T4, 'fail')
    a.nop()
    a.li32(A0, msg)
    a.addiu(V1, ZERO, 0x75)     # _print
    a.syscall()
    exit_with(a, code=0)
    a.label('fail')
    exit_with(a, code=1)
    return build_elf(a.assemble(), bytes(d.buf))


def disc_boot_files(stage1, stage2, boot=BOOT_NAME, extra=None):
    files = {
        'SYSTEM.CNF': (f'BOOT2 = cdrom0:\\{boot};1\r\n'
                       'VER = 1.0\r\nVMODE = NTSC\r\n').encode('ascii'),
        boot: stage1,
        'DATA/STAGE2.ELF': stage2,
    }
    if extra:
        files.update(extra)
    return files


def check_disc_boot(proc, log, label, expect_lines=()):
    check(proc.returncode == 0,
          f'{label}: rc={proc.returncode}\nstdout={proc.stdout[-500:]}\n'
          f'stderr={proc.stderr[-800:]}\n{log[-2500:]}')
    check('stage1-ok' in log, f'{label}: stage1 marker missing\n{log[-2000:]}')
    check('stage2-ok' in log, f'{label}: stage2 marker missing\n{log[-2000:]}')
    check('LoadExecPS2 failed' not in log, f'{label}: LoadExecPS2 failed\n{log[-2000:]}')
    for line in expect_lines:
        check(line in log, f'{label}: expected {line!r} in log:\n{log[:5000]}')


class TestFailure(Exception):
    pass


def check(cond, msg):
    if not cond:
        raise TestFailure(msg)


def parse_bmp(path):
    with open(path, 'rb') as f:
        d = f.read()
    if d[:2] != b'BM':
        raise TestFailure('not a BMP file')
    off = struct.unpack_from('<I', d, 10)[0]
    w, h = struct.unpack_from('<ii', d, 18)
    bpp = struct.unpack_from('<H', d, 28)[0]
    if bpp != 24:
        raise TestFailure(f'unexpected BMP bpp {bpp}')
    row = (w * 3 + 3) & ~3
    def px(x, y):
        # BMP rows are stored bottom-up.
        p = off + (h - 1 - y) * row + x * 3
        b, g, r = d[p], d[p + 1], d[p + 2]
        return r, g, b
    return w, h, px


TESTS = []


def test(fn):
    TESTS.append(fn)
    return fn


# ------------------------------------------------------------------ tests
@test
def hello_and_exit():
    """_print syscall output lands in the log; Exit(code) sets the process exit code."""
    d = Data()
    msg = d.cstr('hello from manta\n')
    a = Asm()
    a.li32(A0, msg)
    a.addiu(V1, ZERO, 0x75)
    a.syscall()
    a.li32(T0, 0x11223344)
    a.addiu(A0, ZERO, 7)
    a.addiu(V1, ZERO, 0x04)
    a.syscall()
    a.nop()
    proc, log = run_elf(build_elf(a.assemble(), bytes(d.buf)))
    check(proc.returncode == 7, f'expected exit code 7, got {proc.returncode} ({proc.stderr[:300]})')
    check('hello from manta' in log, f'log missing _print output: {log!r}')


@test
def guest_args():
    """exec_ps2 builds the ps2sdk sargs structure (argc/argv) at a0."""
    d = Data()
    out = d.word(0)
    a = Asm()
    # a0 points at sargs_start: { pid; sargs { argc; argv[16]; payload } } -> argc at +4, argv at +8
    a.lw(T0, 4, A0)            # argc
    a.li32(T1, out)
    a.sw(T0, 0, T1)
    a.lw(T2, 8, A0)            # argv[0] pointer
    a.lbu(T3, 0, T2)           # first char of argv[0]
    a.li32(T4, 1)
    # exit with (argc == 3 && first char == 't') ? 0 : 1
    a.li32(T5, 3)
    a.bne(T0, T5, 'fail')
    a.nop()
    a.li32(T5, ord('t'))
    a.bne(T3, T5, 'fail')
    a.nop()
    exit_with(a, code=0)
    a.label('fail')
    exit_with(a, code=1)
    elf = build_elf(a.assemble(), bytes(d.buf))
    proc, log = run_elf(elf, ['--', 'testname', 'second'])
    check(proc.returncode == 0, f'guest args check failed rc={proc.returncode}\n{proc.stdout}\n{proc.stderr}\n{log[-2000:]}')


@test
def threads_and_semaphore():
    """CreateThread/StartThread/WaitSema/SignalSema across a priority switch."""
    d = Data()
    sema = d.word(0)          # status
    d.word(1)                 # max_count @ +4
    d.word(0)                 # init_count @ +8
    d.word(0)                 # attr @ +12
    th = d.word(0)            # status
    d.word(0)                 # func (patched after labels known)
    d.word(0xFFFFFFFF)        # stack (auto)
    d.word(0x2000)            # stack_size
    d.word(0)                 # gp
    d.word(64)                # init_priority
    d.word(0)                 # current_priority
    d.word(0)                 # attr
    result = d.word(0)
    info = d.words(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)
    a = Asm()
    # sema id 1 expected
    a.li32(A0, sema)
    call(a, 0x40)             # CreateSema
    a.addu(S0, ZERO, V0)
    a.li32(T0, 1)
    a.bne(S0, T0, 'fail')
    a.nop()
    # CreateThread
    a.li32(A0, th)
    call(a, 0x20)             # CreateThread
    a.addu(S1, ZERO, V0)
    a.bltz(S1, 'fail')
    a.nop()
    # StartThread(tid, 0x1234)
    a.addu(A0, ZERO, S1)
    a.li32(A1, 0x1234)
    call(a, 0x22)
    # WaitSema(1): blocks, worker runs, worker signals and main resumes
    a.addiu(A0, ZERO, 1)
    call(a, 0x44)
    a.bne(V0, ZERO, 'fail')
    a.nop()
    # check result == 0x1235
    a.li32(T0, result)
    a.lw(T1, 0, T0)
    a.li32(T2, 0x1235)
    a.bne(T1, T2, 'fail')
    a.nop()
    # sema count should be 0 (worker consumed the wakeup)
    a.li32(A0, sema)
    a.lw(T1, 0, A0)
    a.bne(T1, ZERO, 'fail')
    a.nop()
    # thread should be runnable (READY=2), not dormant
    a.addu(A0, ZERO, S1)
    a.li32(A1, info)
    call(a, 0x30)             # ReferThreadStatus
    a.li32(T0, info)
    a.lw(T1, 0, T0)
    a.addiu(T2, ZERO, 0x10)   # dormant would be a failure
    a.beq(T1, T2, 'fail')
    a.nop()
    a.addiu(T2, ZERO, 0x02)   # worker should be READY
    a.bne(T1, T2, 'fail')
    a.nop()
    exit_with(a, code=0)

    a.label('fail')
    exit_with(a, code=1)

    # worker(arg=0x1234): result = arg + 1; SignalSema(1); spin if ever resumed
    a.label('worker')
    a.addiu(T0, A0, 1)
    a.li32(T1, result)
    a.sw(T0, 0, T1)
    a.addiu(A0, ZERO, 1)
    call(a, 0x42)             # SignalSema -> wakes main (higher priority), switches away
    a.label('spin')
    a.beq(ZERO, ZERO, 'spin')
    a.nop()

    # Patch the function pointer in the thread struct: worker label offset is a.labels['worker']
    buf = bytearray(d.buf)
    # worker address is BASE + label offset; labels store 4 * index
    waddr = PROG_BASE + a.labels['worker']
    struct.pack_into('<I', buf, 4, waddr)
    elf = build_elf(a.assemble(), bytes(buf))
    proc, log = run_elf(elf)
    check(proc.returncode == 0, f'thread test rc={proc.returncode}\n{proc.stdout}\n{log[-3000:]}')
    check('unimplemented' not in log, log[-1500:])


@test
def timer_interrupt():
    """EE timer compare interrupt -> INTC handler -> return via ExceptionEpilogue."""
    d = Data()
    flag = d.word(0)
    saved_cause = d.word(0)
    a = Asm()
    # handler id = AddIntcHandler(cause=9, fn, next=0, arg=0, flag=0)
    a.addiu(A0, ZERO, 9)
    a.la(A1, 'handler')
    a.addiu(A2, ZERO, 0)
    a.addiu(A3, ZERO, 0)
    a.addiu(T0, ZERO, 0)
    a.addiu(T1, ZERO, 0)
    call(a, 0x10)
    a.addu(S0, ZERO, V0)
    a.bltz(S0, 'fail')
    a.nop()
    # EnableIntc(9)
    a.addiu(A0, ZERO, 9)
    call(a, 0x14)
    a.bne(V0, ZERO, 'ok_en')
    a.nop()
    a.label('ok_en')
    # Timer0: COMP=400, COUNT=0, MODE = CUE(0x40)|ENABLE(0x80)|CMPE(0x100) = 0x1C0
    a.li32(S1, 0x10000000)
    a.li32(T0, 400)
    a.sw(T0, 0x20, S1)
    a.sw(ZERO, 0x00, S1)
    a.li32(T0, 0x1C0)
    a.sw(T0, 0x10, S1)
    # COP0 Status: IE(0x1) | IM2(0x400) | EIE(0x10000)
    a.li32(T0, 0x10401)
    mtc0(a, T0, 12)
    ei(a)
    a.li32(S2, flag)
    a.label('wait')
    a.lw(T0, 0, S2)
    a.beq(T0, ZERO, 'wait')
    a.nop()
    # flag must be 0x600D and the saved cause argument 9
    a.li32(T1, 0x600D)
    a.bne(T0, T1, 'fail')
    a.nop()
    a.li32(T2, saved_cause)
    a.lw(T3, 0, T2)
    a.addiu(T4, ZERO, 9)
    a.bne(T3, T4, 'fail')
    a.nop()
    # timer mode should have CMPF set (0x400) -> read back MODE
    a.lw(T0, 0x10, S1)
    a.andi(T0, T0, 0x400)
    a.beq(T0, ZERO, 'fail')
    a.nop()
    exit_with(a, code=0)

    a.label('fail')
    exit_with(a, code=1)

    a.label('handler')
    # a0 = cause (9)
    a.li32(T0, saved_cause)
    a.sw(A0, 0, T0)
    a.li32(T0, 0x10000000)
    # clear flags (write-0-to-clear) and disable timer 0
    a.sw(ZERO, 0x10, T0)
    a.li32(T0, flag)
    a.li32(T1, 0x600D)
    a.sw(T1, 0, T0)
    a.jr(RA)
    a.nop()

    proc, log = run_elf(build_elf(a.assemble(), bytes(d.buf)))
    check(proc.returncode == 0, f'timer irq test rc={proc.returncode}\n{proc.stdout}\n{log[-3000:]}')


@test
def idle_wakeup_vblank():
    """SleepThread with no runnable thread -> machine idles -> vblank handler wakes main."""
    d = Data()
    counter = d.word(0)
    a = Asm()
    # AddIntcHandler(cause=2 vblank start, handler)
    a.addiu(A0, ZERO, 2)
    a.la(A1, 'handler')
    a.addiu(A2, ZERO, 0)
    a.addiu(A3, ZERO, 0)
    a.addiu(T0, ZERO, 0)
    a.addiu(T1, ZERO, 0)
    call(a, 0x10)
    a.addiu(A0, ZERO, 2)
    call(a, 0x14)             # EnableIntc(2)
    a.li32(T0, 0x10401)
    mtc0(a, T0, 12)
    ei(a)
    # SleepThread(): no other runnable thread -> kernel idles until vblank handler wakes us
    call(a, 0x32)
    a.bne(V0, ZERO, 'fail')
    a.nop()
    a.li32(T0, counter)
    a.lw(T1, 0, T0)
    a.beq(T1, ZERO, 'fail')
    a.nop()
    exit_with(a, code=0)

    a.label('fail')
    exit_with(a, code=1)

    a.label('handler')
    # count vblanks; wake thread 1 on the first one
    a.li32(T0, counter)
    a.lw(T1, 0, T0)
    a.addiu(T1, T1, 1)
    a.sw(T1, 0, T0)
    a.addiu(T2, ZERO, 1)
    a.bne(T1, T2, 'no_wake')
    a.nop()
    a.addiu(A0, ZERO, 1)
    call(a, 0x33)             # WakeupThread(1)
    a.label('no_wake')
    a.jr(RA)
    a.nop()

    proc, log = run_elf(build_elf(a.assemble(), bytes(d.buf)), ['--frames', '4'])
    check(proc.returncode == 0, f'idle/wake test rc={proc.returncode}\n{proc.stdout}\n{log[-3000:]}')


@test
def deadlock_detection():
    """SleepThread without any interrupt handler must end in the deadlock diagnostic."""
    a = Asm()
    call(a, 0x32)             # SleepThread: nothing can ever wake us
    exit_with(a, code=0)
    proc, log = run_elf(build_elf(a.assemble(), b''))
    check('deadlock' in log, f'expected deadlock diagnostic, log={log[-800:]!r}')


@test
def gif_sprite_render():
    """DMAC channel 2 -> GIF PACKED packet -> GS sprite -> present -> BMP pixels."""
    d = Data()
    # GIF packet: PACKED tag, NLOOP=1, EOP=1, NREG=6 (bits 60-63), FLG=0 (PACKED).
    # Register descriptors are 4-bit fields, so FRAME_1 (0x4C) and PRMODECONT (0x1A)
    # are written with A+D (reg 0x0E) slots; PRIM/RGBAQ/XYZ2 are addressed directly.
    tag_lo = 1 | (1 << 15) | (6 << 60)
    regs = [0x0E, 0x0E, 0x00, 0x01, 0x05, 0x05]
    tag_hi = 0
    for i, r in enumerate(regs):
        tag_hi |= (r & 0xF) << (i * 4)
    words = []
    words += [tag_lo & 0xFFFFFFFF, (tag_lo >> 32) & 0xFFFFFFFF, tag_hi & 0xFFFFFFFF, (tag_hi >> 32) & 0xFFFFFFFF]
    def quad(w0, w1, w2, w3):
        words.extend([w0 & 0xFFFFFFFF, w1 & 0xFFFFFFFF, w2 & 0xFFFFFFFF, w3 & 0xFFFFFFFF])
    # A+D: FRAME_1 = FBW(10) << 16, FBP=0, PSM=0 (PSMCT32), FBMASK=0
    quad(10 << 16, 0, 0x4C, 0)
    # A+D: data = 1, register address = 0x1A -> PRMODECONT = 1 (attributes from PRIM)
    quad(1, 0, 0x1A, 0)
    # PRIM: sprite (6), flat, no texture, no ABE -> 0x06
    quad(0x06, 0, 0, 0)
    # RGBAQ: R=0xFF, G=0x20, B=0x10, A=0x80
    quad(0xFF, 0x20, 0x10, 0x80)
    # XYZ2 vertex 1: (100.0, 50.0) in 12.4 fixed point
    quad(100 << 4, 50 << 4, 0x1000, 0)
    # XYZ2 vertex 2: (132, 82)
    quad(132 << 4, 82 << 4, 0x1000, 0)
    d.align(16)
    pkt = d.raw(b''.join(struct.pack('<I', w) for w in words))
    assert len(words) % 4 == 0
    qwc = len(words) // 4

    a = Asm()
    # --- set up display registers (DISPFB1, DISPLAY1) via the GS privileged window
    # DISPFB1 = FBP(9)=0 << 0 | FBW(6)=10 << 9 | PSM(5)=0 << 15 | DBX=0 | DBY=0
    a.li32(T0, 0x12000070)
    a.li32(T1, 10 << 9)
    a.sw(T1, 0, T0)
    a.sw(ZERO, 4, T0)
    # DISPLAY1 = DW(12)=639 at bit 32 | DH(11)=447 at bit 44
    a.li32(T0, 0x12000080)
    a.sw(ZERO, 0, T0)
    a.li32(T1, 639 | (447 << 12))
    a.sw(T1, 4, T0)
    # --- DMAC: master enable, channel 2 (GIF) = 0x1000A000
    a.li32(S0, 0x1000E000)
    a.li32(T0, 1)
    a.sw(T0, 0, S0)           # D_CTRL = master enable
    a.li32(S1, 0x1000A000)
    a.li32(T0, pkt)
    a.sw(T0, 0x10, S1)        # MADR
    a.li32(T0, qwc)
    a.sw(T0, 0x20, S1)        # QWC
    a.li32(T0, 0x101)         # DIR=1 (memory->GIF), MOD=0 (normal), STR=1
    a.sw(T0, 0x00, S1)        # CHCR -> starts synchronously
    # verify the transfer completed: CHCR STR cleared and D_STAT bit 2 set
    a.lw(T0, 0x00, S1)
    a.andi(T0, T0, 0x100)
    a.bne(T0, ZERO, 'fail')
    a.nop()
    a.lw(T0, 0x10, S0)        # D_STAT
    a.andi(T0, T0, 4)
    a.beq(T0, ZERO, 'fail')
    a.nop()
    # clear D_STAT bit 2
    a.li32(T0, 4)
    a.sw(T0, 0x10, S0)
    # ask GS to signal completion + check GS CSR
    exit_with(a, code=0)

    a.label('fail')
    exit_with(a, code=1)

    elf = build_elf(a.assemble(), bytes(d.buf))
    with tempfile.TemporaryDirectory() as td:
        bmp = os.path.join(td, 'frame.bmp')
        proc, log = run_elf(elf, ['--screenshot', bmp])
        check(proc.returncode == 0, f'gif sprite test rc={proc.returncode}\n{proc.stdout}\n{log[-3000:]}')
        check(os.path.exists(bmp), 'no screenshot written')
        w, h, px = parse_bmp(bmp)
        check((w, h) == (640, 448), f'unexpected output size {w}x{h}')

        def expect(x, y, rgb, what):
            got = px(x, y)
            check(got == rgb, f'{what}: pixel ({x},{y}) = {got}, expected {rgb}')

        red = (0xFF, 0x20, 0x10)
        black = (0, 0, 0)
        expect(100, 50, red, 'sprite top-left')
        expect(131, 81, red, 'sprite bottom-right')
        expect(115, 65, red, 'sprite center')
        expect(99, 50, black, 'left of sprite')
        expect(132, 81, black, 'right of sprite')
        expect(100, 82, black, 'below sprite')
        expect(200, 40, black, 'unrelated pixel')


@test
def vif1_unpack_to_vu1_memory():
    """DMAC channel 1 -> VIF1 UNPACK (V4-5) -> VU1 data memory, read back by the EE via LQ/SQ."""
    d = Data()
    # VIF1 packet: UNPACK V4-5, num=2, unsigned, no masking, CL=1, WL=1, address 0
    #   UNPACK cmd: bits 0-7 = 0x6C | 0x10 (masking) ... format = cmd & 0xF: 0xD = V4-5
    #   bit 15 = 0 (use ITOP? 0 -> use TOPS for VIF1), bit 14 = 1 (unsigned),
    #   bits 16-23 = NUM (2), bits 24-31 = 0 (address)
    unpack_cmd = (0x6F << 24) | (1 << 14) | (2 << 16)
    # STCYCL (opcode 0x01 in bits 24-31): CL=1, WL=1
    stcycl = (0x01 << 24) | (1 << 0) | (1 << 8)
    vif_words = [stcycl, unpack_cmd]
    # two V4-5 items, 2 bytes each (15 bits: x5,y5,z5,w1), packed back to back
    c1 = 0xFFFF   # x=y=z=31, w=1 (all fields max)
    c2 = 0x0421   # x=1,y=1,z=1,w=0 -> tiny values
    vif_words += [c1 | (c2 << 16)]
    # pad to 4 words per quadword (padding zeros decode as NOP commands)
    while len(vif_words) % 4:
        vif_words.append(0)
    vif_payload = b''.join(struct.pack('<I', w) for w in vif_words)
    d.align(16)
    pkt = d.raw(vif_payload)
    nq = len(vif_words) // 4

    a = Asm()
    # DMAC master enable
    a.li32(S0, 0x1000E000)
    a.li32(T0, 1)
    a.sw(T0, 0, S0)
    # channel 1 = VIF1 at 0x10009000
    a.li32(S1, 0x10009000)
    a.li32(T0, pkt)
    a.sw(T0, 0x10, S1)
    a.li32(T0, nq)
    a.sw(T0, 0x20, S1)
    a.li32(T0, 0x101)         # DIR=1 mem->VIF1, MOD=0 normal, STR
    a.sw(T0, 0x00, S1)
    # check CHCR STR clear
    a.lw(T0, 0x00, S1)
    a.andi(T0, T0, 0x100)
    a.bne(T0, ZERO, 'fail')
    a.nop()
    # Read item 0 (x,y,z,w words at VU1 data 0x000..0x00C) and item 1 (0x010..0x01C).
    # Each UNPACK item expands to a full 16-byte vector at consecutive quadwords.
    a.li32(T0, 0x1100C000)
    # item 0 from c1 = 0xFFFF: x=y=z=(0x1F)<<3=0xF8, w=0x80
    a.lw(T1, 0, T0)
    a.li32(T2, 0xF8)
    a.bne(T1, T2, 'fail')
    a.nop()
    a.lw(T1, 4, T0)
    a.bne(T1, T2, 'fail')
    a.nop()
    a.lw(T1, 8, T0)
    a.bne(T1, T2, 'fail')
    a.nop()
    a.lw(T1, 12, T0)
    a.li32(T2, 0x80)
    a.bne(T1, T2, 'fail')
    a.nop()
    # item 1 from c2 = 0x0421: x=y=z=(0x01)<<3=8, w=0
    a.addiu(T0, T0, 16)
    a.lw(T1, 0, T0)
    a.li32(T2, 8)
    a.bne(T1, T2, 'fail')
    a.nop()
    a.lw(T1, 4, T0)
    a.bne(T1, T2, 'fail')
    a.nop()
    a.lw(T1, 8, T0)
    a.bne(T1, T2, 'fail')
    a.nop()
    a.lw(T1, 12, T0)
    a.bne(T1, ZERO, 'fail')
    a.nop()
    exit_with(a, code=0)

    a.label('fail')
    exit_with(a, code=1)

    proc, log = run_elf(build_elf(a.assemble(), bytes(d.buf)))
    check(proc.returncode == 0, f'vif unpack test rc={proc.returncode}\n{proc.stdout}\n{log[-3000:]}')


@test
def r5900_fpu_cop0_trap():
    """R5900 FPU (SQRT.S, RSQRT.S, MSUB.S, CVT.W.S), CFC2 sign-ext, COP0 Count ($9), and Trap handler."""
    import struct
    def f32(x): return struct.unpack('<I', struct.pack('<f', x))[0]
    a = Asm()
    def cop1_s(fd, fs, ft, fn): a.emit((0x11 << 26) | (0x10 << 21) | (ft << 16) | (fs << 11) | (fd << 6) | fn)
    def mtc1(rt, fs): a.emit((0x11 << 26) | (0x04 << 21) | (rt << 16) | (fs << 11))
    def mfc1(rt, fs): a.emit((0x11 << 26) | (0x00 << 21) | (rt << 16) | (fs << 11))
    def ctc2(rt, rd): a.emit((0x12 << 26) | (0x06 << 21) | (rt << 16) | (rd << 11))
    def cfc2(rt, rd): a.emit((0x12 << 26) | (0x02 << 21) | (rt << 16) | (rd << 11))
    def mfc0(rt, rd): a.emit((0x10 << 26) | (0x00 << 21) | (rt << 16) | (rd << 11))
    def mtc0(rt, rd): a.emit((0x10 << 26) | (0x04 << 21) | (rt << 16) | (rd << 11))

    # 1) SQRT.S fd, ft (must read ft, NOT fs=f0!)
    a.li32(T0, f32(100.0)); mtc1(T0, 0)   # f0 = 100.0
    a.li32(T1, f32(9.0));   mtc1(T1, 4)   # f4 = 9.0
    cop1_s(2, 0, 4, 0x04)                 # SQRT.S f2, f4 -> 3.0
    mfc1(T2, 2); a.li32(T3, f32(3.0))
    a.bne(T2, T3, 'fail'); a.nop()

    # 2) RSQRT.S fd, fs, ft (fs / sqrt(|ft|))
    a.li32(T0, f32(12.0)); mtc1(T0, 5)
    a.li32(T1, f32(4.0));  mtc1(T1, 6)
    cop1_s(3, 5, 6, 0x16)                 # RSQRT.S f3, f5, f6 -> 6.0
    mfc1(T2, 3); a.li32(T3, f32(6.0))
    a.bne(T2, T3, 'fail'); a.nop()

    # 3) MULA.S + MSUB.S (ACC - fs*ft = 10*2 - 3*5 = +5.0, not -5.0!)
    a.li32(T0, f32(10.0)); mtc1(T0, 1)
    a.li32(T1, f32(2.0));  mtc1(T1, 2)
    a.li32(T2, f32(3.0));  mtc1(T2, 4)
    a.li32(T3, f32(5.0));  mtc1(T3, 5)
    cop1_s(0, 1, 2, 0x1A)                 # MULA.S f1, f2 (ACC = 20.0)
    cop1_s(3, 4, 5, 0x1D)                 # MSUB.S f3, f4, f5 (ACC - 15.0 = 5.0)
    mfc1(T4, 3); a.li32(T5, f32(5.0))
    a.bne(T4, T5, 'fail'); a.nop()

    # 4) CVT.W.S truncation toward zero (2.9 -> 2, -2.9 -> -2)
    a.li32(T0, f32(2.9));  mtc1(T0, 1)
    cop1_s(2, 1, 0, 0x24)
    mfc1(T2, 2); a.li32(T3, 2)
    a.bne(T2, T3, 'fail'); a.nop()
    a.li32(T0, f32(-2.9)); mtc1(T0, 1)
    cop1_s(2, 1, 0, 0x24)
    mfc1(T2, 2); a.li32(T3, 0xFFFFFFFE)
    a.bne(T2, T3, 'fail'); a.nop()

    # 5) CFC2 sign-extension for 16-bit VI registers
    a.li32(T0, 0xFFFF); ctc2(T0, 1)
    cfc2(T1, 1); a.li32(T2, 0xFFFFFFFF)
    a.bne(T1, T2, 'fail'); a.nop()

    # 6) COP0 Count ($9) resets via MTC0 and increments monotonically
    mtc0(ZERO, 9)
    a.li32(T0, 64)
    a.label('spin')
    a.addiu(T0, T0, -1)
    a.bne(T0, ZERO, 'spin'); a.nop()
    mfc0(T1, 9)
    a.beq(T1, ZERO, 'fail'); a.nop()

    # 7) SetVCommonHandler(13, trap_handler) + TEQ + ERET
    a.li32(S7, 0)
    a.li32(A0, 13)
    a.la(A1, 'trap_handler')
    a.li32(V1, 0x0E)                      # SetVCommonHandler
    a.syscall()
    a.emit(0x00000034)                    # TEQ $zero, $zero
    a.li32(T0, 1)
    a.bne(S7, T0, 'fail'); a.nop()
    exit_with(a, code=0)

    a.label('trap_handler')
    a.addiu(S7, S7, 1)
    mfc0(K0, 14)                        # EPC
    a.addiu(K0, K0, 4)
    mtc0(K0, 14)
    a.eret(); a.nop()

    a.label('fail')
    exit_with(a, code=1)

    proc, log = run_elf(build_elf(a.assemble()))
    check(proc.returncode == 0, f'r5900_fpu_cop0_trap failed rc={proc.returncode}\n{log[-2000:]}')


# ------------------------------------------------------------------ disc image tests
@test
def iso9660_disc_boot():
    """ISO9660 .iso: SYSTEM.CNF -> boot ELF -> _LoadExecPS2 nested ELF; multi-sector root dir."""
    stage1, stage2 = build_disc_stage1_elf(), build_disc_stage2_elf()
    extra = {f'PAD{i:02d}_EXTRA_FILE_NAME_LONG.TXT': b'x' for i in range(40)}
    extra['EXTRA/DEEP/NESTED.BIN'] = bytes(range(64))
    files = disc_boot_files(stage1, stage2, extra=extra)
    img = build_iso9660(files)
    proc, log = run_iso(img)
    check_disc_boot(proc, log, 'iso9660', [
        '[iso] opening image',
        '[iso] detected ISO9660 (ISO9660 primary); 2048-byte sectors',
        'ISO9660 primary volume descriptor',
        'loaded "SLUS_123.45"',
        'from ISO9660',
        'LoadExecPS2("cdrom0:\\DATA\\STAGE2.ELF;1", argc=2)',
        'loaded "cdrom0:\\DATA\\STAGE2.ELF;1"',
    ])


@test
def udf_disc_boot_variants():
    """UDF: short/long/extended/inline ADs, AED continuation, FE/EFE, UTF-16 names, reserve anchors, multi-block dirs."""
    stage1, stage2 = build_disc_stage1_elf(), build_disc_stage2_elf()
    base = disc_boot_files(stage1, stage2)
    pads = disc_boot_files(stage1, stage2,
                           extra={f'PAD{i:02d}_EXTRA_UDF_NAME_LONG.TXT': b'u' for i in range(40)})
    aed_modes = {'SYSTEM.CNF': 'aed', 'SLUS_123.45': 'aed', 'DATA/STAGE2.ELF': 'aed'}
    variants = [
        ('udf102-short', base, dict(tag_version=2, default_ad='short'), 'UDF revision 1.02'),
        ('udf201-efe-long', base, dict(tag_version=3, efe=True, default_ad='long'), 'UDF revision 2.01'),
        ('udf-extended-inline', base,
         dict(default_ad='extended', modes={'SYSTEM.CNF': 'inline'}, root_inline=True),
         'UDF revision 1.02'),
        ('udf-aed', base, dict(modes=aed_modes), 'UDF revision 1.02'),
        ('udf-utf16-reserve256', base, dict(utf16=True, anchor='reserve256'), 'UDF revision 1.02'),
        ('udf-efe-reserve-last', base,
         dict(efe=True, default_ad='long', anchor='reserve_last'), 'UDF revision 1.02'),
        ('udf-multiblock-dir', pads, dict(default_ad='short'), 'UDF revision 1.02'),
        ('udf-single-extent-multiblock', base, dict(split=False, default_ad='short'),
         'UDF revision 1.02'),
    ]
    for label, files, opts, rev in variants:
        img = build_udf(files, **opts)
        proc, log = run_iso(img)
        check_disc_boot(proc, log, label, [
            '[iso] detected UDF (UDF primary); 2048-byte sectors',
            rev,
            'loaded "SLUS_123.45"',
            'loaded "cdrom0:\\DATA\\STAGE2.ELF;1"',
            'from UDF',
        ])


@test
def udf_reserve_vds_fallback():
    """Corrupt main Volume Descriptor Sequence: UDF falls back to the reserve VDS from the AVDP."""
    stage1, stage2 = build_disc_stage1_elf(), build_disc_stage2_elf()
    files = disc_boot_files(stage1, stage2)
    img = bytearray(build_udf(files, reserve_vds_loc=40))
    img[32 * DISC_SECTOR + 4] ^= 0xFF       # corrupt main VDS PVD tag checksum
    proc, log = run_iso(bytes(img))
    check_disc_boot(proc, log, 'reserve-vds', [
        '[iso] main volume descriptor sequence at block 32 rejected: UDF: corrupt primary volume descriptor',
        '[iso] using reserve volume descriptor sequence at block 40',
        '[iso] detected UDF (UDF primary); 2048-byte sectors',
        'loaded "SLUS_123.45"',
        'from UDF',
    ])


@test
def raw2352_disc_images():
    """Raw 2352-byte dumps (Mode 1 +16 / Mode 2 Form 1 +24) for both ISO9660 and UDF."""
    stage1, stage2 = build_disc_stage1_elf(), build_disc_stage2_elf()
    files = disc_boot_files(stage1, stage2)
    iso = build_iso9660(files)
    udf = build_udf(files, efe=True, default_ad='long', modes={'SYSTEM.CNF': 'inline'})
    cases = [
        ('iso-raw-mode1', iso, 1, 'detected ISO9660 (ISO9660 primary)', 'from ISO9660',
         'raw 2352-byte Mode 1 sectors, user data at +16'),
        ('iso-raw-mode2', iso, 2, 'detected ISO9660 (ISO9660 primary)', 'from ISO9660',
         'raw 2352-byte Mode 2 Form 1 sectors, user data at +24'),
        ('udf-raw-mode1', udf, 1, 'detected UDF (UDF primary)', 'from UDF',
         'raw 2352-byte Mode 1 sectors, user data at +16'),
        ('udf-raw-mode2', udf, 2, 'detected UDF (UDF primary)', 'from UDF',
         'raw 2352-byte Mode 2 Form 1 sectors, user data at +24'),
    ]
    for label, base, mode, det, source, layout in cases:
        raw = wrap_raw2352(base, mode)
        proc, log = run_iso(raw)
        check_disc_boot(proc, log, label, [
            f'[iso] raw sector 0 has a CD sync pattern, sector mode {mode}',
            det,
            layout,
            'loaded "SLUS_123.45"',
            source,
            'loaded "cdrom0:\\DATA\\STAGE2.ELF;1"',
        ])


@test
def hybrid_iso_udf_disc():
    """Hybrid image: ISO9660 primary boots, nested file exists only in UDF and falls back (plain + raw)."""
    stage1, stage2 = build_disc_stage1_elf(), build_disc_stage2_elf()
    files = disc_boot_files(stage1, stage2)
    blocks = bytearray(700 * DISC_SECTOR)
    write_udf(blocks, {'DATA/STAGE2.ELF': stage2}, tag_version=2)
    write_iso9660(blocks, {'SYSTEM.CNF': files['SYSTEM.CNF'], 'SLUS_123.45': stage1})
    plain = bytes(blocks)
    for raw_mode in (None, 2):
        label = 'hybrid' if raw_mode is None else f'hybrid-raw-mode{raw_mode}'
        img = plain if raw_mode is None else wrap_raw2352(plain, raw_mode)
        proc, log = run_iso(img)
        check_disc_boot(proc, log, label, [
            '[iso] ISO9660 lookup failed for "cdrom0:\\DATA\\STAGE2.ELF;1": ISO9660: file not found',
            '[iso] loaded "SLUS_123.45"',
            'from ISO9660',
            '[iso] loaded "cdrom0:\\DATA\\STAGE2.ELF;1"',
            'from UDF',
        ])
        if raw_mode is None:
            check('[iso] detected ISO9660+UDF (ISO9660 primary); 2048-byte sectors' in log, log[:2500])
        else:
            check(f'[iso] raw sector 0 has a CD sync pattern, sector mode {raw_mode}' in log, log[:2500])
            check('[iso] detected ISO9660+UDF (ISO9660 primary); raw 2352-byte Mode 2 Form 1 sectors, user data at +24'
                  in log, log[:2500])


@test
def disc_image_errors():
    """Invalid images and missing SYSTEM.CNF / BOOT2 / boot ELF produce diagnostics in stderr and the log."""
    stage1, stage2 = build_disc_stage1_elf(), build_disc_stage2_elf()
    files = disc_boot_files(stage1, stage2)

    # 1. Deterministic junk is rejected by probing; early log must still reach --log.
    junk = bytes(range(256)) * 160          # 40960 bytes, > 17 sectors
    proc, log = run_iso(junk)
    check(proc.returncode != 0, 'junk image must fail')
    check('ISO error' in proc.stderr, f'stderr missing ISO error: {proc.stderr!r}')
    check('[iso] opening image' in log, f'early log not flushed:\n{log!r}')
    check('[iso] failed to detect a supported filesystem' in log, log)

    # 2. Valid ISO without SYSTEM.CNF.
    no_cnf = {k: v for k, v in files.items() if k != 'SYSTEM.CNF'}
    proc, log = run_iso(build_iso9660(no_cnf))
    check(proc.returncode != 0, 'image without SYSTEM.CNF must fail')
    check('cannot boot from ISO' in proc.stderr, proc.stderr)
    check('SYSTEM.CNF' in proc.stderr, proc.stderr)
    check('SYSTEM.CNF is not available' in log, log[-1500:])

    # 3. SYSTEM.CNF without BOOT2.
    no_boot = dict(files)
    no_boot['SYSTEM.CNF'] = b'VER = 1.0\r\nVMODE = NTSC\r\n'
    proc, log = run_iso(build_iso9660(no_boot))
    check(proc.returncode != 0, 'SYSTEM.CNF without BOOT2 must fail')
    check('SYSTEM.CNF has no BOOT2 entry' in proc.stderr, proc.stderr)
    check('SYSTEM.CNF has no BOOT2 entry' in log, log[-1500:])

    # 4. BOOT2 points at a missing file.
    missing = dict(files)
    missing['SYSTEM.CNF'] = b'BOOT2 = cdrom0:\\MISSING.ELF;1\r\n'
    proc, log = run_iso(build_iso9660(missing))
    check(proc.returncode != 0, 'missing boot ELF must fail')
    check('cannot load MISSING.ELF from ISO' in proc.stderr, proc.stderr)
    check('[iso] failed to load "MISSING.ELF"' in log, log[-2000:])

    # 5. Corrupt UDF anchor checksum.
    udf = bytearray(build_udf(files))
    udf[256 * DISC_SECTOR + 4] ^= 0xFF
    proc, log = run_iso(bytes(udf))
    check(proc.returncode != 0, 'corrupt UDF anchor must fail')
    check('corrupt anchor volume descriptor pointer' in log, log[-1500:])

    # 6. Corrupt root File Entry tag checksum (block 301 = partition start 300 + 1).
    udf = bytearray(build_udf(files))
    udf[301 * DISC_SECTOR + 4] ^= 0xFF
    proc, log = run_iso(bytes(udf))
    check(proc.returncode != 0, 'corrupt root FE must fail')
    check('cannot read root directory' in log, log[-1500:])


# ------------------------------------------------------------------ main
def main():
    filt = sys.argv[1] if len(sys.argv) > 1 else None
    if not os.path.exists(EXE):
        print(f'missing {EXE}; build with pc/build.bat first')
        return 2
    failed = 0
    ran = 0
    for fn in TESTS:
        if filt and filt not in fn.__name__:
            continue
        ran += 1
        try:
            fn()
            print(f'PASS  {fn.__name__}')
        except TestFailure as e:
            failed += 1
            print(f'FAIL  {fn.__name__}: {e}')
        except Exception as e:  # noqa: BLE001
            failed += 1
            print(f'ERROR {fn.__name__}: {type(e).__name__}: {e}')
    print(f'\n{ran - failed}/{ran} e2e tests passed')
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
