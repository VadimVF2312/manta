"""Tiny MIPS R5900 assembler used by the JIT parity tests."""

ZERO = 0
AT = 1
V0, V1 = 2, 3
A0, A1, A2, A3 = 4, 5, 6, 7
T0, T1, T2, T3, T4, T5, T6, T7 = 8, 9, 10, 11, 12, 13, 14, 15
S0, S1, S2, S3, S4, S5, S6, S7 = 16, 17, 18, 19, 20, 21, 22, 23
T8, T9 = 24, 25
K0, K1 = 26, 27
GP, SP, FP, RA = 28, 29, 30, 31

PROG_BASE = 0x00100000
STOP_PC = 0x00108000
DATA_ADDR = PROG_BASE + 0x1000
DATA_SIZE = 0x2000


class Asm:
    def __init__(self, base=PROG_BASE):
        self.base = base
        self.w = []
        self.labels = {}
        self.fix = []

    def pc(self):
        return self.base + 4 * len(self.w)

    def label(self, name):
        self.labels[name] = 4 * len(self.w)

    def emit(self, x):
        self.w.append(x & 0xFFFFFFFF)

    def _rel(self, op, rs, rt, target):
        self.fix.append((len(self.w), 'rel', target, op, rs, rt))
        self.w.append(0)

    def _jmp(self, op, target):
        self.fix.append((len(self.w), 'j', target, op))
        self.w.append(0)

    def assemble(self):
        out = list(self.w)
        for idx, kind, target, *rest in self.fix:
            t = (self.base + self.labels[target]) if isinstance(target, str) else target
            if kind == 'rel':
                op, rs, rt = rest
                off = ((t - (self.base + idx * 4 + 4)) >> 2) & 0xFFFF
                out[idx] = (op << 26) | (rs << 21) | (rt << 16) | off
            elif kind == 'j':
                (op,) = rest
                out[idx] = (op << 26) | ((t >> 2) & 0x03FFFFFF)
            elif kind == 'la_hi':
                out[idx] = (0x0F << 26) | (rest[0] << 16) | ((t >> 16) & 0xFFFF)
            elif kind == 'la_lo':
                out[idx] = (0x0D << 26) | (rest[0] << 21) | (rest[0] << 16) | (t & 0xFFFF)
        return out

    # ---- helpers ----
    @staticmethod
    def _r(fn, rd=0, rs=0, rt=0, sa=0):
        return (rs << 21) | (rt << 16) | (rd << 11) | (sa << 6) | fn

    def li32(self, rd, v):
        v &= 0xFFFFFFFF
        self.emit((0x0F << 26) | (rd << 16) | ((v >> 16) & 0xFFFF))
        self.emit((0x0D << 26) | (rd << 21) | (rd << 16) | (v & 0xFFFF))

    def li64(self, rd, v):
        v &= 0xFFFFFFFFFFFFFFFF
        self.emit((0x0D << 26) | (rd << 16) | ((v >> 48) & 0xFFFF))
        for sh in (32, 16, 0):
            self.emit(self._r(0x38, rd=rd, rt=rd, sa=16))
            self.emit((0x0D << 26) | (rd << 21) | (rd << 16) | ((v >> sh) & 0xFFFF))

    def la(self, rd, label):
        self.fix.append((len(self.w), 'la_hi', label, rd))
        self.w.append(0)
        self.fix.append((len(self.w), 'la_lo', label, rd))
        self.w.append(0)

    # ---- SPECIAL ----
    def nop(self): self.emit(0)
    def sll(self, rd, rt, sa): self.emit(self._r(0x00, rd, rt=rt, sa=sa))
    def srl(self, rd, rt, sa): self.emit(self._r(0x02, rd, rt=rt, sa=sa))
    def sra(self, rd, rt, sa): self.emit(self._r(0x03, rd, rt=rt, sa=sa))
    def sllv(self, rd, rt, rs): self.emit(self._r(0x04, rd, rs=rs, rt=rt))
    def srlv(self, rd, rt, rs): self.emit(self._r(0x06, rd, rs=rs, rt=rt))
    def srav(self, rd, rt, rs): self.emit(self._r(0x07, rd, rs=rs, rt=rt))
    def jr(self, rs): self.emit(self._r(0x08, rs=rs))
    def jalr(self, rd, rs): self.emit(self._r(0x09, rd=rd, rs=rs))
    def movz(self, rd, rs, rt): self.emit(self._r(0x0A, rd, rs=rs, rt=rt))
    def movn(self, rd, rs, rt): self.emit(self._r(0x0B, rd, rs=rs, rt=rt))
    def syscall(self): self.emit(self._r(0x0C))
    def sync(self): self.emit(self._r(0x0F))
    def mfhi(self, rd): self.emit(self._r(0x10, rd=rd))
    def mthi(self, rs): self.emit(self._r(0x11, rs=rs))
    def mflo(self, rd): self.emit(self._r(0x12, rd=rd))
    def mtlo(self, rs): self.emit(self._r(0x13, rs=rs))
    def dsllv(self, rd, rt, rs): self.emit(self._r(0x14, rd, rs=rs, rt=rt))
    def dsrlv(self, rd, rt, rs): self.emit(self._r(0x16, rd, rs=rs, rt=rt))
    def dsrav(self, rd, rt, rs): self.emit(self._r(0x17, rd, rs=rs, rt=rt))
    def mult(self, rs, rt, rd=0): self.emit(self._r(0x18, rd, rs=rs, rt=rt))
    def multu(self, rs, rt, rd=0): self.emit(self._r(0x19, rd, rs=rs, rt=rt))
    def div(self, rs, rt): self.emit(self._r(0x1A, rs=rs, rt=rt))
    def divu(self, rs, rt): self.emit(self._r(0x1B, rs=rs, rt=rt))
    def add(self, rd, rs, rt): self.emit(self._r(0x20, rd, rs=rs, rt=rt))
    def addu(self, rd, rs, rt): self.emit(self._r(0x21, rd, rs=rs, rt=rt))
    def sub(self, rd, rs, rt): self.emit(self._r(0x22, rd, rs=rs, rt=rt))
    def subu(self, rd, rs, rt): self.emit(self._r(0x23, rd, rs=rs, rt=rt))
    def and_(self, rd, rs, rt): self.emit(self._r(0x24, rd, rs=rs, rt=rt))
    def or_(self, rd, rs, rt): self.emit(self._r(0x25, rd, rs=rs, rt=rt))
    def xor(self, rd, rs, rt): self.emit(self._r(0x26, rd, rs=rs, rt=rt))
    def nor(self, rd, rs, rt): self.emit(self._r(0x27, rd, rs=rs, rt=rt))
    def mfsa(self, rd): self.emit(self._r(0x28, rd=rd))
    def mtsa(self, rs): self.emit(self._r(0x29, rs=rs))
    def slt(self, rd, rs, rt): self.emit(self._r(0x2A, rd, rs=rs, rt=rt))
    def sltu(self, rd, rs, rt): self.emit(self._r(0x2B, rd, rs=rs, rt=rt))
    def dadd(self, rd, rs, rt): self.emit(self._r(0x2C, rd, rs=rs, rt=rt))
    def daddu(self, rd, rs, rt): self.emit(self._r(0x2D, rd, rs=rs, rt=rt))
    def dsub(self, rd, rs, rt): self.emit(self._r(0x2E, rd, rs=rs, rt=rt))
    def dsubu(self, rd, rs, rt): self.emit(self._r(0x2F, rd, rs=rs, rt=rt))
    def dsll(self, rd, rt, sa): self.emit(self._r(0x38, rd, rt=rt, sa=sa))
    def dsrl(self, rd, rt, sa): self.emit(self._r(0x3A, rd, rt=rt, sa=sa))
    def dsra(self, rd, rt, sa): self.emit(self._r(0x3B, rd, rt=rt, sa=sa))
    def dsll32(self, rd, rt, sa): self.emit(self._r(0x3C, rd, rt=rt, sa=sa))
    def dsrl32(self, rd, rt, sa): self.emit(self._r(0x3E, rd, rt=rt, sa=sa))
    def dsra32(self, rd, rt, sa): self.emit(self._r(0x3F, rd, rt=rt, sa=sa))

    # ---- REGIMM ----
    def bltz(self, rs, l): self._rel(0x01, rs, 0x00, l)
    def bgez(self, rs, l): self._rel(0x01, rs, 0x01, l)
    def bltzl(self, rs, l): self._rel(0x01, rs, 0x02, l)
    def bgezl(self, rs, l): self._rel(0x01, rs, 0x03, l)
    def bltzal(self, rs, l): self._rel(0x01, rs, 0x10, l)
    def bgezal(self, rs, l): self._rel(0x01, rs, 0x11, l)
    def bltzall(self, rs, l): self._rel(0x01, rs, 0x12, l)
    def bgezall(self, rs, l): self._rel(0x01, rs, 0x13, l)
    def mtsab(self, rs, imm): self.emit((0x01 << 26) | (rs << 21) | (0x18 << 16) | (imm & 0xFFFF))
    def mtsah(self, rs, imm): self.emit((0x01 << 26) | (rs << 21) | (0x19 << 16) | (imm & 0xFFFF))

    # ---- COP0 ----
    def eret(self): self.emit((0x10 << 26) | (0x10 << 21) | 0x18)

    # ---- jumps / branches ----
    def j(self, t): self._jmp(0x02, t)
    def jal(self, t): self._jmp(0x03, t)
    def beq(self, rs, rt, l): self._rel(0x04, rs, rt, l)
    def bne(self, rs, rt, l): self._rel(0x05, rs, rt, l)
    def blez(self, rs, l): self._rel(0x06, rs, 0, l)
    def bgtz(self, rs, l): self._rel(0x07, rs, 0, l)
    def beql(self, rs, rt, l): self._rel(0x14, rs, rt, l)
    def bnel(self, rs, rt, l): self._rel(0x15, rs, rt, l)
    def blezl(self, rs, l): self._rel(0x16, rs, 0, l)
    def bgtzl(self, rs, l): self._rel(0x17, rs, 0, l)
    def beqz(self, rs, l): self.beq(rs, 0, l)
    def bnez(self, rs, l): self.bne(rs, 0, l)

    # ---- immediates ----
    def addi(self, rt, rs, imm): self.emit((0x08 << 26) | (rs << 21) | (rt << 16) | (imm & 0xFFFF))
    def addiu(self, rt, rs, imm): self.emit((0x09 << 26) | (rs << 21) | (rt << 16) | (imm & 0xFFFF))
    def slti(self, rt, rs, imm): self.emit((0x0A << 26) | (rs << 21) | (rt << 16) | (imm & 0xFFFF))
    def sltiu(self, rt, rs, imm): self.emit((0x0B << 26) | (rs << 21) | (rt << 16) | (imm & 0xFFFF))
    def andi(self, rt, rs, imm): self.emit((0x0C << 26) | (rs << 21) | (rt << 16) | (imm & 0xFFFF))
    def ori(self, rt, rs, imm): self.emit((0x0D << 26) | (rs << 21) | (rt << 16) | (imm & 0xFFFF))
    def xori(self, rt, rs, imm): self.emit((0x0E << 26) | (rs << 21) | (rt << 16) | (imm & 0xFFFF))
    def lui(self, rt, imm): self.emit((0x0F << 26) | (rt << 16) | (imm & 0xFFFF))
    def daddi(self, rt, rs, imm): self.emit((0x18 << 26) | (rs << 21) | (rt << 16) | (imm & 0xFFFF))
    def daddiu(self, rt, rs, imm): self.emit((0x19 << 26) | (rs << 21) | (rt << 16) | (imm & 0xFFFF))

    # ---- COP branches ----
    def bc1f(self, l): self._rel(0x11, 0x08, 0x00, l)
    def bc1t(self, l): self._rel(0x11, 0x08, 0x01, l)
    def bc1fl(self, l): self._rel(0x11, 0x08, 0x02, l)
    def bc1tl(self, l): self._rel(0x11, 0x08, 0x03, l)
    def bc2f(self, l): self._rel(0x12, 0x08, 0x00, l)
    def bc2t(self, l): self._rel(0x12, 0x08, 0x01, l)
    def bc2fl(self, l): self._rel(0x12, 0x08, 0x02, l)
    def bc2tl(self, l): self._rel(0x12, 0x08, 0x03, l)

    # ---- loads / stores ----
    def _mem(self, op, rt, off, rs):
        self.emit((op << 26) | (rs << 21) | (rt << 16) | (off & 0xFFFF))
    def lb(self, rt, off, rs): self._mem(0x20, rt, off, rs)
    def lh(self, rt, off, rs): self._mem(0x21, rt, off, rs)
    def lwl(self, rt, off, rs): self._mem(0x22, rt, off, rs)
    def lw(self, rt, off, rs): self._mem(0x23, rt, off, rs)
    def lbu(self, rt, off, rs): self._mem(0x24, rt, off, rs)
    def lhu(self, rt, off, rs): self._mem(0x25, rt, off, rs)
    def lwr(self, rt, off, rs): self._mem(0x26, rt, off, rs)
    def lwu(self, rt, off, rs): self._mem(0x27, rt, off, rs)
    def sb(self, rt, off, rs): self._mem(0x28, rt, off, rs)
    def sh(self, rt, off, rs): self._mem(0x29, rt, off, rs)
    def swl(self, rt, off, rs): self._mem(0x2A, rt, off, rs)
    def sw(self, rt, off, rs): self._mem(0x2B, rt, off, rs)
    def sdl(self, rt, off, rs): self._mem(0x2C, rt, off, rs)
    def sdr(self, rt, off, rs): self._mem(0x2D, rt, off, rs)
    def swr(self, rt, off, rs): self._mem(0x2E, rt, off, rs)
    def cache(self, op, off, rs): self._mem(0x2F, op, off, rs)
    def lwc1(self, ft, off, rs): self._mem(0x31, ft, off, rs)
    def lqc2(self, ft, off, rs): self._mem(0x36, ft, off, rs)
    def ld(self, rt, off, rs): self._mem(0x37, rt, off, rs)
    def swc1(self, ft, off, rs): self._mem(0x39, ft, off, rs)
    def sqc2(self, ft, off, rs): self._mem(0x3E, ft, off, rs)
    def sd(self, rt, off, rs): self._mem(0x3F, rt, off, rs)
    def lq(self, rt, off, rs): self._mem(0x1E, rt, off, rs)
    def sq(self, rt, off, rs): self._mem(0x1F, rt, off, rs)
    def pref(self, op, off, rs): self._mem(0x33, op, off, rs)
