# Testing and validation

FLEXION is validated by unit tests, regression tests and a headless scenario smoke check. The
physics core shipped as `v0.1.0` passes the checks below. This page describes the tools, what each
test covers and how to reproduce the evidence.

## Automated tests

```bash
npm run typecheck
npm test
npm run ci:smoke
```

- **TypeScript:** `npm run typecheck` runs `tsc --noEmit` in strict mode over `src/`. `tsconfig.json`
  sets `strict`, `noFallthroughCasesInSwitch` and `isolatedModules`.
- **Vitest:** `npm test` runs `vitest run`. Tests are discovered from `src/tests/**/*.test.ts` in a
  Node environment (`vite.config.ts`). The suite has **6 files and 17 tests** and takes about 80–120 s
  on the development machine (Node 24, Windows) depending on machine load; most of that time is real
  fixed-step simulation.
- **CI smoke:** `npm run ci:smoke` runs all six scenarios for short windows and fails on non-finite
  state, missing stall onset, a missed crash impact, broken runway/cruise invariants or failed rig
  checkpoints. It takes about 70–90 s locally.

### Test coverage

| File                            | Tests | What it asserts                                                                                                                                                                                                                                                                                      |
| ------------------------------- | ----- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `src/tests/core.test.ts`        | 2     | Single-beam XPBD extension follows `F / (EA/L)` and unloads elastically; AF-01 build sanity (node/beam/strip counts, 1,000 kg mass, finite centre of mass).                                                                                                                                          |
| `src/tests/aero.test.ts`        | 3     | Section lift rises, peaks near the critical angle and drops smoothly after stall; drag grows in separated flow; the negative-angle branch is symmetric; stall fraction is monotonic through the break and a flap bonus delays onset.                                                                 |
| `src/tests/environment.test.ts` | 5     | Mean wind uses the blow-toward convention; shear uses height above ground; crosswind load-time air data matches step one with no sideslip jump; wind does not leak between scenario loads; sideslip sign is correct for wind from the left and from the right.                                       |
| `src/tests/flights.test.ts`     | 3     | Runway settles on three wheels without damage; the stall scenario starts genuinely stalled (AoA above critical, `stall` true, severity above the alert threshold) and recovers with forward stick and power; hands-off cruise holds altitude, bank, heading and speed without damage.                |
| `src/tests/crosswind.test.ts`   | 1     | The crosswind scenario descends from short final, touches down on the runway and rolls out with the engine at idle or above, without broken beams.                                                                                                                                                   |
| `src/tests/structure.test.ts`   | 3     | A single beam yields, keeps residual deformation after unload and does not fail below ultimate; the crash scenario sets crash flags, breaks structure, produces plastic deformation and settles without NaN; the rig holds 100/120/150% DLL checkpoints with plastic wing beams and no wing failure. |

## Headless tools

| Command                                             | Purpose                                                                                                                                                                                                                                                                                                                                        |
| --------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `npx tsx scripts/tune.ts <scenario[,..]> <seconds>` | Diagnostic runner for `runway`, `cruise`, `stall`, `crosswind`, `rig`, `crash`. Prints air data, attitude, thrust, rpm, broken beams, integrity, stress, wing flex, stall severity, rig state and wheel count once per second (or every two seconds above 20 s). Log lines are printed at the end. It is diagnostic, not an assertion harness. |
| `npx tsx scripts/takeoff.ts`                        | Scripted runway takeoff: applies takeoff power, rotates after 34 m/s and holds a low climb pitch. Useful for checking rotation, lift-off and climb.                                                                                                                                                                                            |
| `npx tsx scripts/bench.ts`                          | Measures solver cost for different iteration and substep counts; see [performance.md](performance.md).                                                                                                                                                                                                                                         |
| `npx tsx scripts/ci_smoke.ts`                       | Coarse integration checks used by CI.                                                                                                                                                                                                                                                                                                          |

## Measured validation evidence

These numbers come from the regression tests and smoke check on the `v0.1.0` physics core:

- **Stall onset and recovery:** first frame at roughly 21° angle of attack with `stallSeverity`
  about 0.69, wing lift below weight, stalled for about 0.38 s; forward stick and power clear the
  stall, and the aircraft recovers with no broken beams. The section curve is smooth, with a wing
  force CL peak of about 1.31 near 16° clean and about 1.39 near 12° with flaps, then lift loss and
  rising drag.
- **Crosswind:** load-time sideslip is near 0° with a zero-sideslip crab; the approach descends
  hands-off, touches down on the runway, settles on three wheels and rolls out with heading near
  runway 09 and no broken beams.
- **Cruise:** hands-off with assist on, the aircraft holds about 820–830 m, bank within a few
  degrees, heading near 090° and zero broken beams over the test window.
- **Runway and takeoff:** three wheels grounded at rest, bank near zero, zero broken beams; scripted
  takeoff lifts off cleanly around 20 s with zero broken beams.
- **Load rig:** 100%, 120% and 150% DLL checkpoints pass; at 150% the wing holds without broken
  beams, shows plastic wing beams, tip deflection about 0.46 m and wing stress about 60%.
- **Crash:** impact triggers the crash flags, breaks more than 100 beams across components,
  produces plastic deformation on hundreds of beams, leaves all state finite and settles without
  ground penetration.
- **Plasticity:** a single beam loaded past yield accumulates plastic strain, changes its rest
  length permanently and survives below ultimate stress.

## Regression criteria

These are the measurable targets for changes to the physics core. They mirror the assertions in
`src/tests/`.

### Aerodynamic section and lifting line

- `evaluateSection` returns finite `cl`, `cd` and `stall` over α from −0.6 to 0.6 rad.
- Below the stall threshold `stall = 0`; inside the blend `0 < stall < 1`; beyond it `stall → 1`.
- Lift rises, peaks near the critical angle, then falls; separated drag rises to several times the
  attached profile drag. The blend is continuous, not a binary switch.
- Flap deflection shifts the zero-lift angle and stall boundary consistently.
- Induced velocity at a control point includes trailing wake legs only; no bound-vortex double
  count. Fin side force is zero at zero sideslip; sign follows sideslip; yaw moment opposes sideslip.
- No NaN or non-finite strip state across stall onset.

### Stall scenario

- Within the first steps, angle of attack is above the critical angle, `stall` is true,
  `stallSeverity` is clearly above the alert threshold (0.09) and the stall alert is present.
- Wing lift is below the peak attached value, drag is elevated, and pitch drops naturally.
- A recovery input (ease forward, add power, level wings) reduces angle of attack below the stall
  threshold, clears the stall flag and restores controlled flight within 4 s of sim time.
- Normal stall recovery does not break primary structure; high-speed pull-out overloads may still
  break the fin or stabiliser and are reported as overload, not as stall failure.

### Crosswind and wind

- `Atmosphere.setParams({ windSpeed: 9, windDirDeg: 90 })` followed by an update produces mean wind
  `(0, 0, 9)`. Direction 0 is `+X`, 90 is `+Z` (blow-toward).
- Loading a scenario refreshes weather before telemetry: load-time `betaDeg`, `tas` and wind match
  the first simulation step, with no sign jump. Loading another scenario does not leak the previous
  wind.
- Crosswind start: zero or small sideslip at load, heading crabbed into the wind, approach speed
  and flaps stable, AGL decreasing under the assisted approach.
- Assisted crosswind approach descends, flares, touches down on the runway and rolls out with
  heading near the runway axis and zero broken beams.
- Parked in a 9 m/s crosswind with parking brake set, the aircraft stays near its position and
  heading over several seconds.
- Full braking near 36 m/s decelerates in the expected 0.5–0.8 g range, not hub-mass-scaled braking.

### Structure and crash

- A single beam loaded past yield accumulates plastic strain, changes rest length, unloads with
  permanent set and does not break; a subsequent overload breaks it.
- Compression yield occurs at the material compressive yield factor.
- Rig: 100%, 120% and 150% DLL checkpoints are recorded and pass; at 150% the wing holds without
  broken beams and shows plastic beams.
- Crash: impact triggers `crashed` telemetry, beam breaks across several components, plastic strain
  on surviving or broken beams, finite state everywhere and a large drop in kinetic energy as the
  wreck settles.
- No primary structure failures during the normal runway stance, cruise or crosswind approach.

### Runway, cruise and controls

- Runway: three wheels grounded at rest, bank near zero, heading on the runway axis, pitch near the
  three-point attitude, zero broken beams.
- Takeoff: aircraft accelerates, rotates, lifts off with zero broken beams and climbs without
  diverging.
- Control signs: positive roll rolls right, positive pitch input pulls nose up, positive yaw yaws
  right, positive rudder deflects yaw right.
- Cruise hands-off with assist on: altitude near 820 m, bank and heading bounded, speed near the
  trimmed value, zero broken beams.

## Reporting failures

When a validation check fails, record the scenario, settings, time series, and whether the failure
is physical (the aircraft behaves wrongly), numerical (NaN, explosion, instability) or a test bug.
Do not relax tolerances or hide failures. Open an issue with the `needs-validation` and `physics`
labels if the failure is not fixed in the same change.

## Known limits of the validation

- The stall is quasi-steady; there is no dynamic stall or hysteresis, and no asymmetric stall
  trigger. Wing drop comes only from initial bank, turbulence or perturbation.
- The stall scenario recovers quickly hands-off; pilot input changes the recovery path but is not
  required to stop the nose drop.
- Full-suite runtime is about 80–120 s locally; CI runs it on Node 20 and Node 22.
- Tests check simulation state, not a rendered view, because no renderer exists yet.
