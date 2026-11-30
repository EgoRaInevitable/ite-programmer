#!/usr/bin/env python3
"""Minimal pure-Python 32-bit ARM ELF to RP2040 UF2 converter."""

import struct
import sys

UF2_MAGIC_START0 = 0x0A324655
UF2_MAGIC_START1 = 0x9E5D5157
UF2_MAGIC_END = 0x0AB16F30
UF2_FLAG_FAMILY_ID_PRESENT = 0x00002000
RP2040_FAMILY_ID = 0xE48BFF56
FLASH_START = 0x10000000
FLASH_END = 0x11000000
PAGE_SIZE = 256


def elf_to_uf2(elf_path: str, uf2_path: str) -> int:
    with open(elf_path, "rb") as f:
        elf = f.read()

    if elf[:4] != b"\x7fELF" or elf[4] != 1 or elf[5] != 1:
        raise ValueError("Expected 32-bit little-endian ELF")

    e_phoff, _, _, _, e_phentsize, e_phnum = struct.unpack_from("<IIIHHH", elf, 28)

    pages: dict[int, bytearray] = {}
    for i in range(e_phnum):
        off = e_phoff + i * e_phentsize
        p_type, p_offset, p_vaddr, p_paddr, p_filesz, p_memsz, _, _ = struct.unpack_from(
            "<IIIIIIII", elf, off
        )
        # PT_LOAD = 1
        if p_type != 1 or p_filesz == 0:
            continue
        if not (FLASH_START <= p_paddr < FLASH_END):
            continue

        seg = elf[p_offset : p_offset + p_filesz]
        addr = p_paddr
        pos = 0
        while pos < len(seg):
            page_addr = addr & ~(PAGE_SIZE - 1)
            page_off = addr - page_addr
            take = min(PAGE_SIZE - page_off, len(seg) - pos)
            if page_addr not in pages:
                pages[page_addr] = bytearray(PAGE_SIZE)
            pages[page_addr][page_off : page_off + take] = seg[pos : pos + take]
            addr += take
            pos += take

    sorted_addrs = sorted(pages.keys())
    num_blocks = len(sorted_addrs)
    if num_blocks == 0:
        raise ValueError("No PT_LOAD flash segments found in ELF")

    out = bytearray()
    for block_no, page_addr in enumerate(sorted_addrs):
        payload = bytes(pages[page_addr]).ljust(476, b"\x00")
        hdr = struct.pack(
            "<IIIIIIII",
            UF2_MAGIC_START0,
            UF2_MAGIC_START1,
            UF2_FLAG_FAMILY_ID_PRESENT,
            page_addr,
            PAGE_SIZE,
            block_no,
            num_blocks,
            RP2040_FAMILY_ID,
        )
        out.extend(hdr)
        out.extend(payload)
        out.extend(struct.pack("<I", UF2_MAGIC_END))

    with open(uf2_path, "wb") as f:
        f.write(out)

    return num_blocks


if __name__ == "__main__":
    if len(sys.argv) != 3:
        print(f"Usage: {sys.argv[0]} <input.elf> <output.uf2>", file=sys.stderr)
        sys.exit(1)
    n = elf_to_uf2(sys.argv[1], sys.argv[2])
    print(f"Wrote {sys.argv[2]} ({n} blocks, {n * 256} flash bytes)")
