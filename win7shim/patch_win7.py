#!/usr/bin/env python3
"""Rewrite pcsu.exe import names so the binary starts on Windows 7 x64.

Modern Rust std imports three APIs that do not exist on Windows 7:
  ProcessPrng                        (bcryptprimitives.dll, Windows 10)
  WaitOnAddress/WakeByAddress*       (api-ms-win-core-synch-l1-2-0.dll, Windows 8.1)
  GetSystemTimePreciseAsFileTime     (Windows 8)

The patch replaces those import strings with equal-length names of our own
DLLs (built from pp.c / synch.c in this folder) and the always-present
GetSystemTimeAsFileTime. Keep pcsuwin7.dll and pcsuwin7synch.dll next to the
patched pcsu.exe.

Usage: python3 patch_win7.py <path-to-pcsu.exe>
"""
import sys

REPLACEMENTS = [
    # (old bytes, new bytes, expected minimum hits)
    (b"GetSystemTimePreciseAsFileTime\x00",
     b"GetSystemTimeAsFileTime" + b"\x00" * 8, 1),
    (b"bcryptprimitives.dll\x00",
     b"pcsuwin7.dll" + b"\x00" * 9, 1),
    (b"api-ms-win-core-synch-l1-2-0.dll\x00",
     b"pcsuwin7synch.dll" + b"\x00" * 16, 2),
]

def main() -> int:
    if len(sys.argv) != 2:
        print(__doc__)
        return 2
    path = sys.argv[1]
    data = bytearray(open(path, "rb").read())
    for old, new, min_hits in REPLACEMENTS:
        assert len(old) == len(new), (old, new)
        hits = data.count(old)
        if hits < min_hits:
            print(f"error: {old!r} found {hits} time(s), expected >= {min_hits}. "
                  "The binary may already be patched or built differently.")
            return 1
        data = bytearray(data.replace(old, new))
        print(f"patched {hits:>2} x {old.rstrip(bytes([0])).decode()}")
    open(path, "wb").write(data)
    print("OK. Ship pcsuwin7.dll and pcsuwin7synch.dll next to the exe.")
    return 0

if __name__ == "__main__":
    sys.exit(main())
