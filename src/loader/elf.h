// ELF loader for EE programs (ET_EXEC, 32-bit little-endian MIPS).
#pragma once
#include "../common.h"
#include <vector>

struct System;

// Load an ELF image into guest RAM. Returns false and logs on error.
// On success `entry` is the entry point and `gp` is taken from the PT_MIPS_REGINFO
// or the .reginfo section if present (0 otherwise).
bool elf_load_image(System& sys, const u8* data, size_t size, u32& entry, u32& gp);
