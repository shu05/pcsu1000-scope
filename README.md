# pcsu1000-scope

[Русская версия](README.ru.md)

Rust driver + web oscilloscope + MCP server for the **Velleman PCSU1000** USB scope.
One small `pcsu` binary serves a modern-looking web UI to your LAN, exposes a
REST/WebSocket API, an MCP endpoint for AI agents, and runs headless on a
single-board computer. No vendor software, no native GUI, no telemetry.

![Scope](screenshots/scope.png)

## Features

- **Web UI in the browser** — dark theme, 10×8 graticule, two channels with
  per-channel color, coupling and position controls, trigger panel with a
  draggable level, phosphor persistence, on-screen scale labels.
- **Zoom & pan** — horizontal and vertical digital zoom up to ×1000 with
  physical-unit readouts, drag-to-pan, time shift in s/ms/µs/div.
- **Auto measurements** — Vmax / Vmin / Vpp / Vmean / Vrms, frequency, period,
  duty cycle, 10–90 % rise/fall times, plus draggable cursors.
- **Spectrum analyzer** — 4096-point FFT with Hann/Hamming/Blackman windows,
  linear/log frequency axis, dBµV/dBFS scales, reference auto-tune.
- **Waterfall spectrogram** — scrolling single-color intensity view.
- **Snapshots & screen recording** — one click saves a PNG with all scales
  printed on the image *and* embedded into `tEXt` metadata; a second mode
  records video (webm) plus a `scales.json` sidecar.
- **MCP server built in** — seven tools over Streamable HTTP so any MCP client
  or AI agent can measure, capture, configure and wait for triggers
  ([guide](docs/mcp-guide.en.md)).
- **Works without hardware** — `--sim` runs a built-in simulator of the device.

| ![Cursors and zoom](screenshots/cursors.png) | ![Spectrum analyzer](screenshots/spectrum.png) |
|:---:|:---:|
| Cursors + ×4 zoom with Δt/ΔV readouts | FFT with peak marker, dBµV scale |

![Waterfall spectrogram](screenshots/waterfall.png)

## Quick start

### Linux (Ubuntu/Debian, also works on ARM boards)

```bash
# prebuilt binary from Releases
wget https://github.com/shu05/pcsu1000-scope/releases/download/v0.2.0/pcsu-v0.2.0-linux-x86_64
chmod +x pcsu-v0.1.0-linux-x86_64 && sudo mv pcsu-v0.1.0-linux-x86_64 /usr/local/bin/pcsu

# let non-root users touch the device (idVendor 10cf, idProduct 1000)
echo 'SUBSYSTEM=="usb", ATTRS{idVendor}=="10cf", ATTRS{idProduct}=="1000", MODE="0666"' \
  | sudo tee /etc/udev/rules.d/99-pcsu1000.rules
sudo udevadm control --reload && sudo udevadm trigger

pcsu serve            # then open http://<board-ip>:8092/
```

No FTDI system packages are required: the driver statically links FTDI's D2XX
library and rebinds it to the scope's non-standard VID/PID on Linux.

### Windows

1. Install the **FTDI D2XX** driver for the device (the vendor PCSU1000 driver
   package works; the device must be bound to D2XX, not VCP).
2. Download `pcsu.exe` from Releases (or build it yourself, see below) and run
   `pcsu.exe serve` — the browser opens automatically at `http://localhost:8080/`.

**Windows 7 x64**: the plain build needs Windows 10+. On Windows 7 use the
release zip with the two compatibility DLLs, or patch your own build with
`win7shim/patch_win7.py` and keep `pcsuwin7*.dll` next to the exe —
see [`win7shim/README.md`](win7shim/README.md).

Each unit has its own USB serial number. The default target is the first
production serial; set yours with the environment variable `PCSU_SERIAL`
(find it with `pcsu status`, Device Manager, or `lsusb -v -d 10cf:1000`).

## Building

Rust 1.75+ (`rustup` recommended).

```bash
cargo build --release          # Linux: no extra system dependencies
# target/release/pcsu
```

Windows: install *Desktop development with C++* (MSVC) so the static FTDI D2XX
library can be linked, then run the same `cargo build --release`.

Tests: `cargo test --release` (46 core + 7 server tests, no hardware needed).

Try it without a device:

```bash
pcsu serve --sim
```

## Command line

| Command | What it does |
|---|---|
| `pcsu serve [--port N] [--sim]` | HTTP + WebSocket server with the embedded web page |
| `pcsu frame [--single]` | grab one frame to stdout (JSON/base64) for scripts |
| `pcsu status` | print device state and settings as JSON |

## HTTP / WebSocket API

- `GET /api/status` — state, settings, stream fps, sample rate, full scale, ground level
- `GET /api/info` — backend, VID/PID, serial, version
- `POST /api/config` — partial settings patch (indices of the FPGA register map)
- `POST /api/run | /api/stop | /api/single` — acquisition control
- `GET /api/frame?format=json|raw&single=1` — last or forced single capture
- `GET/POST /api/ui` — shared screen state (mode, zoom, cursors, SA): the page and MCP agents keep it in sync
- `GET /ws` — binary frame stream (magic `P`, seq, fs, full scale, ground, two byte planes)
- `GET /api/diag` — USB channel health: endpoint status and a probe write, for field debugging
- `POST /api/wrench?mode=halt|modem|sio|reclaim` — manually kick a stalled digitizer without restarting the server
- `POST /api/recover` — full device reset + firmware reload (unplug-and-replug over HTTP), then resume acquisition

## MCP for agents

`POST http://<host>:8092/mcp` speaks JSON-RPC 2.0 (MCP Streamable HTTP,
stateless). Tools: `scope_status`, `scope_info`, `scope_configure`,
`scope_control`, `scope_capture` (measurements + samples), `scope_spectrum`
(server-side FFT with selectable window), `scope_wait` (trigger wait) and
`scope_ui` — full control of the screen: mode, zoom, cursors, SA settings,
Auto/Fit; the browser view follows every agent command and vice versa. Full description with examples:
[docs/mcp-guide.en.md](docs/mcp-guide.en.md).

A ready-made [DeepSeek Harness plugin](dsh-plugin/) ships in this repository:
it registers the scope as `mcp__pcsu__*` tools and lets you set the scope IP
and port in the plugin settings.

## Limitations & notes

- One device per server; the web page, REST and MCP share one acquisition loop.
- Settings use FPGA register indices; every response includes decoded physical
  scales (`human_scales`) so you never guess units.
- Equivalent-time sampling at 1 GS/s is experimental and disabled by default.
- The embedded FPGA image is generated from the device's own bitstream format;
  the driver uploads it to SRAM on each cold start automatically.
- Rapid mid-stream settings changes (drag storms) can stall the digitizer. The
  server notices within seconds and heals itself by re-opening the USB handle,
  so the picture comes back on its own; the event is logged. An alternative
  libusb transport can be selected with `PCSU_BACKEND=libusb` (experimental).

## License

MIT — see [LICENSE](LICENSE). Velleman and PCSU1000 are trademarks of their
respective owners; this project is independent and not affiliated with Velleman.
