"""Tiny MIPS R5900 disassembler for guest RAM dumps (debug helper).

Usage: python disasm_mips.py ram.bin 0x10ca90 [count]
"""
import struct
import sys

REGS = ["zero", "at", "v0", "v1", "a0", "a1", "a2", "a3",
        "t0", "t1", "t2", "t3", "t4", "t5", "t6", "t7",
        "s0", "s1", "s2", "s3", "s4", "s5", "s6", "s7",
        "t8", "t9", "k0", "k1", "gp", "sp", "fp", "ra"]

SPECIAL = {
    0x00: "sll", 0x02: "srl", 0x03: "sra", 0x04: "sllv", 0x06: "srlv", 0x07: "srav",
    0x08: "jr", 0x09: "jalr", 0x0A: "movz", 0x0B: "movn", 0x0C: "syscall", 0x0D: "break",
    0x0F: "sync", 0x10: "mfhi", 0x11: "mthi", 0x12: "mflo", 0x13: "mtlo",
    0x14: "dsllv", 0x16: "dsrlv", 0x17: "dsrav", 0x18: "mult", 0x19: "multu", 0x1A: "div",
    0x1B: "divu", 0x20: "add", 0x21: "addu", 0x22: "sub", 0x23: "subu", 0x24: "and",
    0x25: "or", 0x26: "xor", 0x27: "nor", 0x28: "mfsa", 0x29: "mtsa", 0x2A: "slt",
    0x2B: "sltu", 0x2C: "dadd", 0x2D: "daddu", 0x2E: "dsub", 0x2F: "dsubu",
    0x38: "dsll", 0x3A: "dsrl", 0x3B: "dsra", 0x3C: "dsll32", 0x3E: "dsrl32", 0x3F: "dsra32",
}
REGIMM = {0x00: "bltz", 0x01: "bgez", 0x02: "bltzl", 0x03: "bgezl", 0x10: "bltzal", 0x11: "bgezal",
          0x12: "bltzall", 0x13: "bgezall", 0x18: "mtsab", 0x19: "mtsah"}
OPS = {0x02: "j", 0x03: "jal", 0x04: "beq", 0x05: "bne", 0x06: "blez", 0x07: "bgtz",
       0x08: "addi", 0x09: "addiu", 0x0A: "slti", 0x0B: "sltiu", 0x0C: "andi", 0x0D: "ori",
       0x0E: "xori", 0x0F: "lui", 0x14: "beql", 0x15: "bnel", 0x16: "blezl", 0x17: "bgtzl",
       0x18: "daddi", 0x19: "daddiu", 0x1A: "ldl", 0x1B: "ldr", 0x1C: "mmloq", 0x1D: "mmi0",
       0x1E: "mmi2", 0x1F: "mmi1", 0x20: "lb", 0x21: "lh", 0x22: "lwl", 0x23: "lw", 0x24: "lbu",
       0x25: "lhu", 0x26: "lwr", 0x27: "lwu", 0x28: "sb", 0x29: "sh", 0x2A: "swl", 0x2B: "sw",
       0x2C: "sdl", 0x2D: "sdr", 0x2E: "swr", 0x2F: "cache", 0x30: "ll", 0x31: "lwc1",
       0x32: "lqc2", 0x33: "pref", 0x35: "ld", 0x36: "lq", 0x37: "ld", 0x38: "sc", 0x39: "swc1",
       0x3A: "sqc2", 0x3B: "swc2", 0x3C: "sq", 0x3E: "lqc2?", 0x3F: "sd"}


def disasm(a, w):
    op = (w >> 26) & 0x3F
    rs = (w >> 21) & 31
    rt = (w >> 16) & 31
    rd = (w >> 11) & 31
    sa = (w >> 6) & 31
    fn = w & 63
    imm = w & 0xFFFF
    simm = imm - 0x10000 if imm & 0x8000 else imm
    if w == 0:
        return "nop"
    if op == 0:
        nm = SPECIAL.get(fn, "special_%02x" % fn)
        if fn in (0x00, 0x02, 0x03):
            return "%s %s, %s, %d" % (nm, REGS[rd], REGS[rt], sa)
        if fn in (0x04, 0x06, 0x07, 0x14, 0x16, 0x17):
            return "%s %s, %s, %s" % (nm, REGS[rd], REGS[rt], REGS[rs])
        if fn == 0x08:
            return "jr %s" % REGS[rs]
        if fn == 0x09:
            return "jalr %s, %s" % (REGS[rd], REGS[rs])
        if fn in (0x0A, 0x0B):
            return "%s %s, %s, %s" % (nm, REGS[rd], REGS[rs], REGS[rt])
        if fn in (0x0C, 0x0D, 0x0F):
            return nm
        if fn in (0x10, 0x12, 0x28):
            return "%s %s" % (nm, REGS[rd])
        if fn in (0x11, 0x13, 0x29):
            return "%s %s" % (nm, REGS[rs])
        if fn in (0x18, 0x19, 0x1A, 0x1B, 0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27,
                  0x2A, 0x2B, 0x2C, 0x2D, 0x2E, 0x2F):
            if fn in (0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27, 0x2A, 0x2B, 0x2C, 0x2D, 0x2E, 0x2F):
                return "%s %s, %s, %s" % (nm, REGS[rd], REGS[rs], REGS[rt])
            return "%s %s, %s" % (nm, REGS[rs], REGS[rt])
        if fn in (0x38, 0x3A, 0x3B, 0x3C, 0x3E, 0x3F):
            return "%s %s, %s, %d" % (nm, REGS[rd], REGS[rt], sa)
        return "%s (raw %08x)" % (nm, w)
    if op == 1:
        nm = REGIMM.get(rt, "regimm_%02x" % rt)
        if rt in (0, 1, 2, 3, 0x10, 0x11, 0x12, 0x13):
            return "%s %s, %08x" % (nm, REGS[rs], a + 4 + (simm << 2))
        return "%s %s, %#x" % (nm, REGS[rs], imm)
    if op in (2, 3):
        target = ((a + 4) & 0xF0000000) | ((w & 0x03FFFFFF) << 2)
        return "%s %08x" % (OPS[op], target)
    if op in (4, 5, 6, 7, 0x14, 0x15, 0x16, 0x17):
        nm = OPS[op]
        if op in (4, 5, 0x14, 0x15):
            return "%s %s, %s, %08x" % (nm, REGS[rs], REGS[rt], a + 4 + (simm << 2))
        return "%s %s, %08x" % (nm, REGS[rs], a + 4 + (simm << 2))
    if op in (8, 9, 0x18, 0x19):
        return "%s %s, %s, %d" % (OPS[op], REGS[rt], REGS[rs], simm)
    if op in (0x0A, 0x0B):
        return "%s %s, %s, %d" % (OPS[op], REGS[rt], REGS[rs], simm)
    if op in (0x0C, 0x0D, 0x0E):
        return "%s %s, %s, %#x" % (OPS[op], REGS[rt], REGS[rs], imm)
    if op == 0x0F:
        return "lui %s, %#x" % (REGS[rt], imm)
    if op in OPS:
        nm = OPS[op]
        if op in (0x1C, 0x1D, 0x1E, 0x1F):
            return "%s (raw %08x)" % (nm, w)
        return "%s %s, %d(%s)" % (nm, REGS[rt], simm, REGS[rs])
    return "op_%02x (raw %08x)" % (op, w)


def main():
    path = sys.argv[1]
    start = int(sys.argv[2], 0)
    count = int(sys.argv[3], 0) if len(sys.argv) > 3 else 32
    ram = open(path, "rb").read()
    for i in range(count):
        a = start + i * 4
        if a + 4 > len(ram):
            break
        w = struct.unpack_from("<I", ram, a)[0]
        print("%08x: %08x  %s" % (a, w, disasm(a, w)))


if __name__ == "__main__":
    main()
