# Performance

This page reports only measurements that were actually run on the current code. Performance is
machine-dependent and the numbers below are not guarantees.

## Measurement method

`scripts/bench.ts` builds the AF-01 lattice and runs the solver without aerodynamics, ground contact
or rendering. It warms up for 5 frames, then averages 60 calls of `body.step(1/60, { substeps,
iterations, gravity: 9.81 })`. It reports milliseconds per frame for the lattice step only.

Measured on 2026-12-30 with Node.js v24.15.0 on a Windows desktop (Git Bash), AF-01 lattice of 209
nodes / 927 beams:

| Iterations | Substeps | Step only (ms/frame) |
| ---------: | -------: | -------------------: |
|          4 |       24 |                 4.69 |
|          6 |       24 |                 5.64 |
|          8 |       24 |                 6.81 |
|         12 |       24 |                 8.73 |
|          8 |       16 |                 4.60 |
|         16 |       16 |                 7.78 |

The production settings in `FlightSimulator` are 8 iterations and 24 substeps (about 6.8 ms/frame
in this test; aero is refreshed every `AERO_EVERY = 6` substeps). A single run of the bench varies by a few tenths of a millisecond with JIT warm-up
and machine load.

## What these numbers include and exclude

- **Included:** gravity integration, XPBD beam constraints, damping, velocity recovery, typed-array
  synchronization, and the once-per-frame material loop (elastic/plastic/fatigue update over all
  beams).
- **Excluded:** aerodynamic solves, propeller solve, ground contact and friction, telemetry, and any
  rendering.
- `FlightSimulator.step` calls the aerodynamic solver up to `24 / AERO_EVERY = 4` times per frame
  (144 Hz) at 110 fixed-point iterations each, inside the `beforeSubstep` callback. `telemetry.physicsMs` records
  `SoftBody.lastFrameMs`, whose timer starts at `step()` and includes those callbacks, so it is the
  right field for full physics timing per frame.

## Budget implications for a real-time view

A 60 Hz frame is 16.7 ms. The lattice step alone uses about 6.8 ms in the benchmark case. With the
aerodynamic solves, the full physics frame can exceed the 60 Hz budget on this machine. Before a
real-time renderer is connected, measure `telemetry.physicsMs` on the target machine and consider:

- early exit or fewer iterations for the aerodynamic fixed point once the residual is small;
- `AERO_EVERY` tuning (for example 8 instead of 6) with stability checks;
- moving less critical solver work to fewer substeps while checking stiffness and contact quality;
- reducing the strip count or using a precomputed influence matrix for the fixed wake geometry;
- avoiding per-frame allocations in telemetry and rendering.

Do not lower solver settings without re-running the runway, cruise, stall, crosswind, rig and crash
validation criteria (`npm test` and `npm run ci:smoke`).

## Memory and allocation profile

- `SoftBody` keeps hot arrays in typed arrays and syncs to plain objects only at substep callbacks
  and frame end.
- `Aerodynamics.compute` uses preallocated scratch vectors and typed strip arrays.
- The telemetry object is reused; `alerts` and FX queues are rebuilt/cleared as needed.
- `scripts/bench.ts` does not measure memory. A heap or allocation profile has not been recorded yet.

## Future profiling checklist

1. Measure `telemetry.physicsMs` in every scenario for at least 10 s.
2. Separate time spent in the lattice solver, material update and aerodynamic solve.
3. Profile the renderer once it exists (draw calls, triangle count, GPU frame time).
4. Record results with hardware, OS, Node/browser version and solver settings.
