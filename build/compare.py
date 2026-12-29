#!/usr/bin/env python3
"""Compare two R5F firmware ELFs: the whole file, then only what the loader puts into memory.

  compare.py REFERENCE REBUILT
  compare.py FILE                 print the hashes of one file

Exit status: 0 identical, 3 identical in the loaded parts, 1 different.
The loaded hash covers address, file size, memory size and content of every PT_LOAD segment.
"""
import hashlib
import struct
import sys


def read(path):
    with open(path, "rb") as f:
        data = f.read()
    if data[:6] != b"\x7fELF\x01\x01":
        sys.exit(f"{path}: not a 32-bit little-endian ELF")
    phoff, = struct.unpack_from("<I", data, 28)
    phsize, phnum = struct.unpack_from("<HH", data, 42)
    segments, loaded = [], hashlib.sha256()
    for i in range(phnum):
        kind, offset, _, address, filesz, memsz = struct.unpack_from("<6I", data, phoff + i * phsize)
        if kind != 1:
            continue
        content = data[offset:offset + filesz]
        loaded.update(struct.pack("<III", address, filesz, memsz) + content)
        segments.append((address, filesz, memsz, content))
    return hashlib.sha256(data).hexdigest(), loaded.hexdigest(), segments


def show(path, elf):
    print(f"{path}\n  file   {elf[0]}\n  loaded {elf[1]}")
    for address, filesz, memsz, content in elf[2]:
        print(f"  {address:#010x} file {filesz:#x} memory {memsz:#x} {hashlib.sha256(content).hexdigest()[:16]}")


def main():
    if len(sys.argv) not in (2, 3):
        sys.exit(__doc__)
    elves = [read(p) for p in sys.argv[1:]]
    for path, elf in zip(sys.argv[1:], elves):
        show(path, elf)
    if len(elves) == 1:
        return 0
    a, b = elves
    if a[0] == b[0]:
        print("identical")
        return 0
    if a[1] == b[1]:
        print("identical in the loaded parts; the files differ outside them")
        return 3
    print("different")
    for sa, sb in zip(a[2], b[2]):
        if sa[:3] != sb[:3]:
            print(f"  segment {sa[0]:#010x}: address or size differs")
        elif sa[3] != sb[3]:
            where = [i for i, (x, y) in enumerate(zip(sa[3], sb[3])) if x != y]
            print(f"  segment {sa[0]:#010x}: {len(where)} bytes differ, first at {sa[0] + where[0]:#010x}")
    return 1


sys.exit(main())
