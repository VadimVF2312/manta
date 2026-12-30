// ELF loader for EE programs: 32-bit little-endian MIPS ET_EXEC images.
// Loads PT_LOAD segments into RDRAM and extracts the $gp value from
// PT_MIPS_REGINFO or the .reginfo section.
#include "elf.h"
#include "../system.h"

namespace {

struct Elf32Ehdr {
    u8 ident[16];
    u16 type, machine;
    u32 version;
    u32 entry, phoff, shoff;
    u32 flags;
    u16 ehsize, phentsize, phnum, shentsize, shnum, shstrndx;
};

struct Elf32Phdr {
    u32 type, offset, vaddr, paddr, filesz, memsz, flags, align;
};

struct Elf32Shdr {
    u32 name, type, flags, addr, offset, size, link, info, addralign, entsize;
};

inline u16 le16(const u8* p) { return (u16)(p[0] | (p[1] << 8)); }
inline u32 le32(const u8* p) {
    return (u32)p[0] | ((u32)p[1] << 8) | ((u32)p[2] << 16) | ((u32)p[3] << 24);
}

constexpr u32 PT_LOAD = 1;
constexpr u32 PT_MIPS_REGINFO = 0x70000000u;
constexpr u32 EM_MIPS = 8;
constexpr u32 ET_EXEC = 2;

}  // namespace

bool elf_load_image(System& sys, const u8* data, size_t size, u32& entry, u32& gp) {
    entry = 0;
    gp = 0;
    if (!data || size < sizeof(Elf32Ehdr)) {
        sys.logf("[elf] image too small\n");
        return false;
    }
    if (data[0] != 0x7F || data[1] != 'E' || data[2] != 'L' || data[3] != 'F') {
        sys.logf("[elf] not an ELF file\n");
        return false;
    }
    if (data[4] != 1 || data[5] != 1) {
        sys.logf("[elf] not a 32-bit little-endian ELF (class=%u data=%u)\n", data[4], data[5]);
        return false;
    }
    if (size < 52) return false;
    const Elf32Phdr* dummy = nullptr;
    (void)dummy;
    u16 type = le16(data + 16);
    u16 machine = le16(data + 18);
    u32 e_entry = le32(data + 24);
    u32 phoff = le32(data + 28);
    u32 shoff = le32(data + 32);
    u16 phentsize = le16(data + 42);
    u16 phnum = le16(data + 44);
    u16 shentsize = le16(data + 46);
    u16 shnum = le16(data + 48);
    u16 shstrndx = le16(data + 50);

    if (machine != EM_MIPS) {
        sys.logf("[elf] unexpected machine %u\n", machine);
        return false;
    }
    if (type != ET_EXEC) {
        sys.logf("[elf] warning: e_type=%u (expected ET_EXEC), trying anyway\n", type);
    }
    if (phentsize < sizeof(Elf32Phdr) || phnum == 0) {
        sys.logf("[elf] no program headers\n");
        return false;
    }
    if ((u64)phoff + (u64)phnum * phentsize > size) {
        sys.logf("[elf] program headers out of range\n");
        return false;
    }

    int loaded = 0;
    bool have_gp = false;
    for (u16 i = 0; i < phnum; i++) {
        const u8* p = data + phoff + (size_t)i * phentsize;
        u32 ptype = le32(p + 0);
        u32 offset = le32(p + 4);
        u32 vaddr = le32(p + 8);
        u32 filesz = le32(p + 16);
        u32 memsz = le32(p + 20);
        if (ptype == PT_MIPS_REGINFO) {
            if (size >= (size_t)offset + 24) gp = le32(data + offset + 20);
            have_gp = true;
            continue;
        }
        if (ptype != PT_LOAD) continue;
        if (filesz > memsz) {
            sys.logf("[elf] segment %u: filesz > memsz\n", i);
            return false;
        }
        if ((u64)offset + filesz > size) {
            sys.logf("[elf] segment %u out of file bounds\n", i);
            return false;
        }
        u32 dest = vaddr & 0x01FFFFFFu;
        if (!Bus::in_ram(dest) || dest + memsz > kRamSize) {
            sys.logf("[elf] segment %u at %08x size %u does not fit in RAM\n", i, vaddr, memsz);
            return false;
        }
        if (filesz) memcpy(sys.bus.ram + dest, data + offset, filesz);
        if (memsz > filesz) memset(sys.bus.ram + dest + filesz, 0, memsz - filesz);
        loaded++;
    }
    if (loaded == 0) {
        sys.logf("[elf] no loadable segments\n");
        return false;
    }

    // Fall back to the .reginfo section for $gp if no PT_MIPS_REGINFO was present.
    if (!have_gp && shoff && shnum && shentsize >= sizeof(Elf32Shdr)) {
        if ((u64)shoff + (u64)shnum * shentsize <= size &&
            shstrndx < shnum) {
            const u8* strsh = data + shoff + (size_t)shstrndx * shentsize;
            u32 stroff = le32(strsh + 16), strsize = le32(strsh + 20);
            if ((u64)stroff + strsize <= size) {
                const char* strs = (const char*)(data + stroff);
                for (u16 i = 0; i < shnum; i++) {
                    const u8* sh = data + shoff + (size_t)i * shentsize;
                    u32 name = le32(sh + 0);
                    u32 off = le32(sh + 16), sz = le32(sh + 20);
                    if (name >= strsize) continue;
                    const char* nm = strs + name;
                    if (strncmp(nm, ".reginfo", 9) == 0 && sz >= 24 && (u64)off + 24 <= size) {
                        gp = le32(data + off + 20);
                        have_gp = true;
                        break;
                    }
                }
            }
        }
    }

    entry = e_entry & 0x01FFFFFFu;
    sys.main_pc = entry;
    sys.main_gp = gp;
    sys.logf("[elf] loaded %d segment(s), entry=%08x gp=%08x%s\n", loaded, entry, gp,
             type == ET_EXEC ? "" : " (non-EXEC)");
    return true;
}
