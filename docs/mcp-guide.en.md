# Using the PCSU1000 oscilloscope over MCP — guide

## How it works

The oscilloscope server (`pcsu serve`) exposes a web UI on port 8092 and, right
next to it, an MCP endpoint at **`http://<ip>:<port>/mcp`** (Streamable HTTP,
JSON-RPC 2.0, stateless). The "PCSU1000 oscilloscope (MCP)" plugin adds a
connection to that endpoint in DSH; the device tools then show up to the agent
as `mcp__pcsu__scope_*`.

## Installing and configuring the plugin

1. Make sure the scope server is running: `pcsu serve --port 8092`, and
   `http://<ip>:8092/` opens in a browser.
2. Install the `@local/pcsu-scope-mcp` bundle (Plugin Manager → install from a
   folder, or `plugin_manager install_bundle`).
3. Set the scope **IP** and **port** in the plugin settings (defaults
   192.168.0.110:8092). After saving, the plugin rewrites the MCP connection
   URL and reconnects by itself; tools appear in the next agent session.
4. Verify: ask the agent for "oscilloscope status" — it returns JSON with
   `running/stopped/offline`.

## Tools

| Tool | What it does | Key arguments |
|---|---|---|
| `scope_status` | state, settings, fps, fs, full scale, ground level, plus `human_scales` in volts/seconds | — |
| `scope_info` | VID/PID, serial, backend, software version | — |
| `scope_configure` | partial patch of device settings | `time`, `vdiv1/2`, `coup1/2`, `ypos1/2`, `trgon`, `trgsrc`, `trgedge`, `trglevel` |
| `scope_control` | start/stop acquisition | `action`: `run` \| `stop` \| `single` |
| `scope_capture` | frame + measurements (Vmax/Vmin/Vpp/Vmean/Vrms, frequency, period, duty, 10–90 edges) | `ch`: `ch1/ch2/both`; `samples` 0–4096 — decimated point array in volts; `full`: true — full array of all 4096 consecutive samples (`unit`: `volts`/`counts`, response carries `t0_s`/`dt_s` for arbitrary processing); `single`: true — force a capture. The honest record length is in `samples_real` |
| `scope_spectrum` | 4096-point FFT: floor, peaks in dBµV, top tones, 96-point spectrum | `ch`, `peaks` 1–20, `window`: `rect/hann/hamming/blackman` (defaults to the page setting) |
| `scope_ui` | the shared screen state of page and agent: mode SCOPE/SA/SPECTRO, zoom `hz`/`vz` ×1..1000, pan `vpan`, time shift `shift_n` (samples), channel positions `posv` (volts), `phosphor`, cursors `cursors_on` + positions `cur` (X = sample index, 1024 = trigger; Y = counts), SA panel (`win`, `div_idx`, `log_x`, `unit`, `peak`, `avg_pct`, `ref`, `auto_ref`) and one-shot `cmd`: `auto`/`fit`/`reset_cursors`. Empty arguments read the current screen | all fields optional |
| `scope_wait` | wait for the next frame (trigger) up to a timeout | `timeout_ms` 100–30000 |

The browser and the agent share one screen: a `scope_ui` command instantly
rearranges what the human sees, and the human's own clicks/sliders flow back
into `scope_ui {}` about a second later. Whoever touched the screen last wins;
a 1.5 s quiet window prevents the two sides from overwriting each other.

Device settings are firmware register indices; every reply includes
`human_scales` with decoded physical values:

* `time` 0…14 → seconds per division: 100ms, 50, 20, 10, 5, 2, 1, 0.5, 0.2, **9 = 0.1ms**, 50µs, 20µs, 10µs, 5µs, 2µs;
* `vdiv1/2` 0…8 → volts per division: 2V, 1V, 0.5V, 0.2V, 0.1V, 50mV, 20mV, 10mV, 5mV;
* `coup` 0=AC, 1=DC, 2=GND; `trgsrc` 0=Ch1, 1=Ch2, 2=Ext; `trgedge` 0=falling, 1=rising;
* `trglevel` 0…255 counts (ground ≈ 119, full scale ±1 V); `ypos` −128…127.

## Typical scenarios (just ask the agent in plain language)

**Measure a signal on CH1:** "set 20 µs/div and measure frequency and amplitude" →
`scope_configure {time:11}` → `scope_control {action:"single"}` →
`scope_capture {ch:"ch1"}` → read `measures.ch1.freq_hz / vpp / duty_pct …`.

**Grab a waveform for plotting:** `scope_capture {samples:512, ch:"both"}` —
arrays in volts, step `dt_s`, start `t0_s` (relative to the trigger point).

**Hunt for interference:** `scope_spectrum {ch:"ch1", peaks:8}` — tones in dBµV.

**Catch a rare event:** enable `scope_configure {trgon:true, trgsrc:0, trglevel:140}`,
then call `scope_wait {timeout_ms:30000}` until it returns `ok:true` with a frame.

## Calling directly (no DSH — any MCP client or curl)

```bash
curl -X POST http://192.168.0.110:8092/mcp -H 'content-type: application/json' \
  -d '{"jsonrpc":"2.0","id":1,"method":"tools/call",
       "params":{"name":"scope_status","arguments":{}}}'
```

Methods: `initialize`, `tools/list`, `tools/call`, `ping`. `GET /mcp` returns a
short hint.

## Limitations

- One device per server; when offline, tool replies carry the reason.
- The frequency/edge counters treat noise like a signal — check `vpp` first:
  pure noise measures single-digit microvolts, a real signal is far larger.
- The SPECTRO waterfall stays in the web UI; MCP returns numbers (spectrum/peaks).
