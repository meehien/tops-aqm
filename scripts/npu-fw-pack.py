#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
# Build a TOPS/NPU firmware image (the container format of tops-mgmt.img and tops-offload.img, as the mtk-npu
# loader parses it) from raw part payloads: IRAM0 (code, loaded at core address 0x40020000 = the reset vector),
# DRAM0 (data, 0x40000000), L2SRAM if given (0x4E100000) and a metadata part with key=value pairs.
# The CRC fields are filled the way MediaTek's images have them (plain CRC32, header CRC over the header with its
# CRC field zeroed), although the driver checks none of them and there is no signature. The build time in the header is
# SOURCE_DATE_EPOCH when it is set, so a build can be reproduced.
# Usage: npu-fw-pack.py --role mgmt|cluster --iram0 F [--dram0 F] [--l2sram F] [--meta key=value ...] -o OUT
import argparse
import os
import struct
import sys
import time
import zlib

HDR = struct.Struct("<IBBHIHHQIBBBBIIII")
PART = struct.Struct("<BBHIII")
MAGIC = 0x53504F54
ROLES = {"mgmt": 0, "cluster": 1}
TYPES = {"iram0": 0, "dram0": 1, "l2sram": 2, "metadata": 3}
LIMITS = {"iram0": 0x8000, "dram0": 0x8000, "l2sram": 0x40000}
ALIGN = 32


def metadata(pairs):
    n = len(pairs)
    strings = b""
    offs = []
    base = 4 + 8 * n
    for k, v in pairs:
        ko = base + len(strings)
        strings += k.encode() + b"\0"
        vo = base + len(strings)
        strings += v.encode() + b"\0"
        offs += [ko, vo]
    return struct.pack("<I", n) + struct.pack(f"<{2 * n}I", *offs) + strings


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--role", required=True, choices=ROLES)
    ap.add_argument("--iram0", required=True)
    ap.add_argument("--dram0")
    ap.add_argument("--l2sram")
    ap.add_argument("--meta", action="append", default=[], help="key=value")
    ap.add_argument("--git", default="0", help="git id (hex) for the header")
    ap.add_argument("-o", "--out", required=True)
    a = ap.parse_args()

    parts = []
    for name in ("iram0", "dram0", "l2sram"):
        path = getattr(a, name)
        if not path:
            continue
        blob = open(path, "rb").read()
        blob += b"\0" * (-len(blob) % 4)      # the loader copies whole 32-bit words
        if len(blob) > LIMITS[name]:
            sys.exit(f"{name}: {len(blob)} bytes, more than the {LIMITS[name]} the core has")
        parts.append((TYPES[name], blob))
    pairs = [m.split("=", 1) for m in a.meta]
    if any(len(p) != 2 or not p[0] or not p[1] for p in pairs):
        sys.exit("--meta takes key=value")
    if pairs:
        parts.append((TYPES["metadata"], metadata(pairs)))

    phdrs = b""
    payload = b""
    for t, blob in parts:
        phdrs += PART.pack(t, 0, 0, len(blob), 0, 0)
        payload += blob + b"\0" * (-len(blob) % ALIGN)
    pcrc = zlib.crc32(payload) & 0xFFFFFFFF
    phcrc = zlib.crc32(phdrs) & 0xFFFFFFFF
    sblen = HDR.size + len(phdrs) + len(payload)
    fields = [MAGIC, 1, 0, HDR.size, 0, 0, 0, int(a.git, 16), int(os.environ.get("SOURCE_DATE_EPOCH", time.time())), ROLES[a.role], 0,
              len(parts), PART.size, phcrc, len(payload), pcrc, sblen]
    hdr = HDR.pack(*fields)
    fields[4] = zlib.crc32(hdr) & 0xFFFFFFFF
    hdr = HDR.pack(*fields)
    with open(a.out, "wb") as f:
        f.write(hdr + phdrs + payload)
    print(f"{a.out}: role {a.role}, {len(parts)} parts, {len(hdr) + len(phdrs) + len(payload)} bytes")


if __name__ == "__main__":
    main()
