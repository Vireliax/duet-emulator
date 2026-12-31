# Performance policy and benchmark framework

Duet treats performance as a product feature, but only measurable changes are accepted. Correctness is the baseline, not an optional mode.

## Principles

- Correct interpreter before JIT; software renderer before GPU rendering.
- Measure CPU, GPU, memory, and scheduling costs separately where possible.
- Optimize for sustained sessions on low-end hardware, not only short peaks on flagship devices.
- Keep one set of broadly applicable optimizations. Title-specific workarounds need evidence, documentation, and must not reduce compatibility.
- Do not count skipped emulation as a speed improvement. Frameskip may reduce draw work, but it must be reported as a chosen setting.
- Record the build identity, settings, scene/input replay, device, thermal state, and run duration with every result.

## Current status

The core is still a correctness-first interpreter (Milestone 13 plus uncommitted hardware-completion work on `feat/hardware-completion`): both ARM CPUs implement the exception model and ARM/Thumb instruction subsets, and the ARM9 implements the CP15/TCM/cache registers; the shared MMIO bus, timers, DMA, IPC, SPI (with Powerman, firmware flash, and TSC2046), Game Card controller with EEPROM/FRAM/FLASH save chips, host-only `EXTKEYIN` inputs, RTC alarms and IRQ 7, display timing, Engine A 2D renderer, SPU, boot controller, and deterministic master-clock scheduler are all in place. There is still no JIT, no 3D renderer, no display capture, no per-scanline rasterization, and no host save-persistence wiring, and no benchmark tool emits the JSON Lines record below yet, so the format is a target rather than an implemented feature. Any later interpreter optimization or JIT backend must pass the same instruction tests and conformance scenes as this reference path.

### Synthetic host baseline (Milestone 13, reference only)

On 2026-12-30, a temporary standalone benchmark linked against the Milestone 13 core objects was compiled with clang++ `-O1` for x86-64 Windows and run on the development host (not a phone, not an optimized release build). Both CPUs executed an ARM `B .` loop at `0x02000000`; the 2D scene also enabled mode 0 BG0-BG3 on both engines with VRAM bank A mapped to Engine A and bank C to Engine B, filled tile/map data, and different scroll offsets per layer. Frames were produced by `Machine::runMasterCycles()`, which renders each completed frame.

| Scene | Frames | Wall time | Master cycles/s | Frames/s | Real-time factor | ms/frame |
|---|---:|---:|---:|---:|---:|---:|
| `cpu_loop_display_off` | 600 | 63.375 s | 5,303,574 | 9.47 | 0.16x | 105.625 |
| `cpu_loop_2d_4bg_both_engines` | 180 | 21.484 s | 4,693,456 | 8.38 | 0.14x | 119.356 |

These are synthetic, single-run, wall-clock numbers from an unoptimized `-O1` build taken before the hardware-completion additions (save chips, Powerman, RTC alarms/IRQ 7, and extra-input plumbing, which add a small amount of per-cycle work): they show the interpreter/software-renderer order of magnitude (well below real-time) and are **not** real-game performance, an Android measurement, or a benchmark record. Re-measure after the hardware-completion branch lands before treating them as the current baseline. They are recorded only so future optimization work has a baseline to beat; frame-time percentiles, Android device classes, thermal data, and audio health have not been measured yet.

## Metrics

| Metric | Definition | Notes |
|---|---|---|
| **FPS** | Presented frames divided by wall-clock seconds. | Always reported with frame-time percentiles; average FPS alone hides stutter. |
| **Frame time** | Time from one emulated frame start to the next. | Report median, p95, p99, and worst value. |
| **Frame pacing** | Absolute interval error between consecutive presents against the target cadence. | Report late/missed presents and intervals over 1.5x and 2x budget. |
| **Emulation time** | Wall time spent inside the core to produce a frame. | Separate from presentation and audio waiting. |
| **CPU usage** | Process CPU time per wall second, overall and per relevant thread. | Normalize to available cores; record little-core placement where observable. |
| **Memory** | Process RSS/PSS and peak native allocations. | PSS is preferred on Android; record after warm-up and at peak. |
| **Thermals / throttling** | Device skin/battery temperature where available, plus observed clock or frame-time degradation over time. | Availability varies by OEM and Android version. Mark unavailable values, never estimate them silently. |
| **Audio health** | Underruns and audio latency setting. | A fast-looking result with broken audio is not a pass. |

## Proposed benchmark record

Benchmark tooling will emit JSON Lines so runs can be appended and compared without a database. A record should carry at least:

```json
{
  "schema": 1,
  "build": "0.1.0",
  "device": "class/name",
  "android": "API level",
  "scene": "replay identifier",
  "settings": {"renderer": "software", "jit": false},
  "duration_s": 300,
  "fps": {"mean": 0, "p1_low": 0},
  "frame_ms": {"median": 0, "p95": 0, "p99": 0, "max": 0},
  "pacing": {"late_frames": 0, "missed_frames": 0},
  "cpu": {"process_pct": 0},
  "memory": {"pss_mb": 0, "peak_rss_mb": 0},
  "thermal": {"available": false},
  "audio": {"underruns": 0}
}
```

This schema is a target for the first benchmark tool, not an implemented feature yet.

## Hardware classes

Use at least three representative classes and name concrete devices in published results:

- **Low-end:** older 4-core ARM64 phones or Android Go-class hardware with limited GPU bandwidth and thermal headroom.
- **Mid-range:** recent mid-tier phones with a mix of performance and efficiency cores.
- **High-end:** current flagship-class phones.

Do not tune to one SoC or one vendor driver. If a workaround is vendor-specific, keep it isolated and prove the gain.

## Optimization acceptance

An optimization is ready when:

1. It passes the same interpreter/software-renderer conformance tests as the reference path.
2. A recorded A/B run shows a meaningful improvement in a stated metric.
3. The result holds across more than one scene and at least the relevant hardware classes.
4. Sustained/thermal behavior and battery impact do not regress unacceptably.
5. The default setting does not make compatibility or audio worse.

Measurements that cannot be reproduced are treated as hypotheses, not results.
