#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# grbl-wio - converts a raw binary into a UF2 file for the SAMD51 bootloader.
#   usage: uf2conv.py <in.bin> <out.uf2> [base address, default 0x4000]
import struct
import sys

MAGIC0, MAGIC1, MAGIC_END = 0x0A324655, 0x9E5D5157, 0x0AB16F30
FLAG_FAMILY = 0x00002000
FAMILY_SAMD51 = 0x55114460
PAYLOAD = 256

def main():
    if len(sys.argv) < 3:
        sys.exit("usage: uf2conv.py <in.bin> <out.uf2> [base]")
    base = int(sys.argv[3], 0) if len(sys.argv) > 3 else 0x4000
    data = open(sys.argv[1], "rb").read()
    nblocks = (len(data) + PAYLOAD - 1) // PAYLOAD
    out = bytearray()
    for i in range(nblocks):
        chunk = data[i * PAYLOAD:(i + 1) * PAYLOAD].ljust(PAYLOAD, b"\0")
        hdr = struct.pack("<IIIIIIII", MAGIC0, MAGIC1, FLAG_FAMILY,
                          base + i * PAYLOAD, PAYLOAD, i, nblocks, FAMILY_SAMD51)
        out += hdr + chunk.ljust(476, b"\0") + struct.pack("<I", MAGIC_END)
    open(sys.argv[2], "wb").write(out)
    print("%s: %d bytes in %d blocks at 0x%x" % (sys.argv[2], len(data), nblocks, base))

main()
