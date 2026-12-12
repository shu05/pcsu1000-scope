# Windows 7 compatibility shim

The release binary targets Windows 10+ because the current Rust standard
library imports three APIs that older Windows does not have:

| Missing import | Where it lives | First shipped in |
|---|---|---|
| `ProcessPrng` | `bcryptprimitives.dll` | Windows 10 |
| `WaitOnAddress`, `WakeByAddressSingle/All` | `api-ms-win-core-synch-l1-2-0.dll` | Windows 8.1 |
| `GetSystemTimePreciseAsFileTime` | `kernel32.dll` | Windows 8 |

`patch_win7.py` rewrites those three names in the PE import table to
equal-length substitutes, so the loader looks for our own DLLs instead:

- `pcsuwin7.dll` (from `pp.c` + `pp.def`) — forwards `ProcessPrng` to the old
  `advapi32!SystemFunction036` (`RtlGenRandom`).
- `pcsuwin7synch.dll` (from `synch.c` + `synch.def`) — emulates the
  `WaitOnAddress` trio with critical sections and condition variables.
- `GetSystemTimePreciseAsFileTime` is retargeted to `GetSystemTimeAsFileTime`,
  which exists everywhere; the microsecond precision loss does not matter here.

## Build

```bash
x86_64-w64-mingw32-gcc -shared -O2 -o pcsuwin7.dll      pp.c     pp.def     -Wl,--kill-at
x86_64-w64-mingw32-gcc -shared -O2 -include string.h \
                       -o pcsuwin7synch.dll synch.c synch.def -Wl,--kill-at
```

(On Windows itself any MinGW-w64 or MSVC toolchain works too.)

## Apply

```bash
cargo build --release --target x86_64-pc-windows-gnu
python3 patch_win7.py target/x86_64-pc-windows-gnu/release/pcsu.exe
```

Then ship `pcsu.exe` together with `pcsuwin7.dll` and `pcsuwin7synch.dll`
in the same folder. The patched binary also runs unchanged on Windows 10/11
as long as both DLLs sit next to it.

Why not drop files named `bcryptprimitives.dll` / `api-ms-*.dll` next to the
exe: `bcryptprimitives.dll` is a KnownDLL and the api-set name is resolved by
the loader itself, so both are loaded from the system directory and a local
copy is ignored. Renaming the imports is the only reliable trick.
