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

The CPU core is a correctness-first interpreter foundation: architectural state, register banking, flags, ARM/Thumb data-processing and load/store instructions, and a first shared memory bus covering main RAM, shared WRAM, and ARM7 private WRAM. It has no cycle timing, MMIO peripherals, exception model, CP15/TCM/cache behavior, or machine scheduler, so there are no meaningful emulator performance numbers to report yet. The benchmark format below is a target for the first benchmark tool, not an implemented feature. Any later interpreter optimization or JIT backend must pass the same instruction tests and conformance scenes as this reference path.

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
