<p align="center">
  <img src="assets/banner.svg" alt="FLEXION — soft-body flight simulation" width="100%">
</p>

<p align="center">
  <a href="LICENSE"><img alt="License: MIT" src="https://img.shields.io/badge/license-MIT-2f6f7e.svg"></a>
  <a href="https://github.com/rasperrypy/FLEXION/actions/workflows/ci.yml"><img alt="CI" src="https://github.com/rasperrypy/FLEXION/actions/workflows/ci.yml/badge.svg"></a>
  <img alt="TypeScript" src="https://img.shields.io/badge/TypeScript-strict-3178c6.svg">
  <img alt="Node 20+" src="https://img.shields.io/badge/Node-20%2B-3c873a.svg">
  <img alt="Vitest" src="https://img.shields.io/badge/tested%20with-Vitest-6da13a.svg">
  <a href="CHANGELOG.md"><img alt="Status: v0.1.0 physics core" src="https://img.shields.io/badge/status-v0.1.0%20physics%20core-2f6f7e.svg"></a>
</p>

# FLEXION

**FLEXION is a real-time soft-body aircraft simulator.** The airframe is not a rigid model with animated
flex. It is a lattice of point masses and axial beams. Aerodynamic loads are computed from the
deformed geometry and fed back into the nodes. Beams stretch, buckle, yield, accumulate fatigue and
break.

The current repository contains the **simulation core and its headless validation harness**. A real-time
3D interface is not built yet. This README describes only what exists in the source tree.

> **Project status — v0.1.0 Physics Core Preview.** The solver, aerodynamic model, material model,
> scenarios, regression suite and headless validation harness are implemented and validated. The
> next milestone is the Three.js renderer and flight interface. That interface is not built yet.

---

## Why FLEXION exists

Most flight simulators treat an aircraft as a rigid body and add visual flex as an effect. FLEXION asks
a different question: **what happens when the structure that produces lift is the same structure that
can fail?**

- Every wing, stabiliser and fin strip reads its chord, span and normal from live lattice nodes.
- Every beam carries axial stress, plastic strain, fatigue damage and a fracture state.
- A stalled strip loses lift and gains drag from its local flow angle, not from a scripted flag.
- A hard landing, an overspeed pull-up or a failed wing root changes the loads on the rest of the
  airframe through the same lattice.

The test aircraft is the **AF-01 Kestrel**: a 1,000 kg single-engine, low-wing aircraft with a
10.8 m span, a three-blade constant-speed propeller and a steel spring gear. It is built procedurally
in code, with 209 nodes, 927 beams and 38 aerodynamic strips.

---

## Implemented capabilities

| Area                    | What is implemented                                                                                                                                                                                                                                                                                     |
| ----------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| **Soft-body solver**    | Node/beam lattice integrated with small-step XPBD. 24 substeps and 8 solver iterations per 1/60 s frame. Typed-array hot loop.                                                                                                                                                                          |
| **Material response**   | Seven effective materials (CFRP spar, CFRP skin, composite rib, aluminium frame, aluminium stringer, steel joint, spring-steel gear). Elastic range, compressive buckling factors, 1D plastic return mapping with linear hardening, damage softening, half-cycle fatigue and ductile/ultimate fracture. |
| **Aerodynamics**        | Nonlinear lifting-line over 38 strips with trailing-leg horseshoe wakes, a 3/4-chord collocation point, mutual wing/tail/fin interference and wake carry-over. Stall is a smooth blend from the attached lift curve to flat-plate flow.                                                                 |
| **Controls**            | Ailerons, elevator, rudder and flaps deflect trailing-edge strip sections. Control surface rates and deflections are limited.                                                                                                                                                                           |
| **Propulsion**          | Blade-element 3-blade propeller with radial elements, constant-speed pitch governor, engine power/torque limits, slipstream and torque reaction on the engine ring.                                                                                                                                     |
| **Atmosphere**          | ISA density and speed of sound, mean wind, terrain-relative wind shear, Ornstein–Uhlenbeck turbulence and discrete gust fronts. Seeded RNG for reproducible runs.                                                                                                                                       |
| **Ground and gear**     | Heightfield contact with runway, terrain and water. Normal-load Coulomb friction, lateral tyre grip, rolling resistance, main-wheel braking, nose-wheel steering and a three-point gear stance.                                                                                                         |
| **Flight scenarios**    | Runway takeoff, cruise, stall recovery, crosswind approach, wing load rig and crash impact. All run headlessly without a browser.                                                                                                                                                                       |
| **Flight assistance**   | Stability augmentation through the real control surfaces: roll bank hold, pitch damping with vertical-speed hold, landing-configuration approach hold, yaw damper and ground heading hold.                                                                                                              |
| **Structural test rig** | Pinned fuselage, distributed wing loads, automatic ramp through 100/120/150/175/200% design limit load with checkpoint recording.                                                                                                                                                                       |
| **Instrumentation**     | Per-frame telemetry (air data, attitude, rates, g-load, structural integrity, stress, plastic/fatigue counts, stall severity, rig state), alerts, event log and FX events for a future view layer.                                                                                                      |

---

## Architecture

```mermaid
flowchart TB
  subgraph Runtime["Headless runtime"]
    SIM["FlightSimulator<br/>fixed-step loop · scenarios · assist · telemetry"]
    SIM --> ENV["Atmosphere<br/>ISA · wind · gusts"]
    SIM --> WORLD["World<br/>runway · terrain · water"]
    SIM --> AC["Aircraft (AF-01 Kestrel)<br/>lattice · strips · gear · propeller · controls"]
    AC --> BODY["SoftBody<br/>XPBD solver · contacts · material update"]
    AC --> AERO["Aerodynamics<br/>lifting-line · section stall · propeller"]
    AERO -->|"strip forces on nodes"| BODY
    BODY -->|"live node positions, velocities, damage"| AERO
    BODY -->|"contacts, breaks, impact events"| SIM
    SIM -->|"telemetry · alerts · log · fx events"| UI["View / UI layer<br/><em>not implemented yet</em>"]
    UI -. "sticks · throttle · brakes · weather · scenario" .-> SIM
  end
```

The full module map, coordinate system, loop order and data flow are in
[docs/architecture.md](docs/architecture.md).

### How one frame runs

1. `FlightSimulator.step(dt)` clamps the frame step to 1/60 s (accepted range 1/240–1/30 s) and advances time.
2. The centre-of-mass velocity and position are sampled. `Atmosphere.update` refreshes ISA density, mean wind and gusts.
3. `applyControls` smooths stick inputs, drives actuators, brakes, nose-wheel steering, and (when enabled) the stability assist.
4. `SoftBody.step` runs 24 substeps in the fixed substep loop. Every 6th substep (`AERO_EVERY = 6`, 144 Hz) the aircraft updates its live strip geometry and `Aerodynamics.compute` applies forces to the nodes.
5. During each substep, XPBD resolves beam constraints, drag damping, and ground contacts. Wheel friction uses the accumulated normal load.
6. After all substeps, the material update runs once per frame: elastic/plastic return mapping, damage, fatigue and fracture.
7. Events are drained, telemetry is updated, alerts are evaluated, and events are queued for the view layer.

### Physics in brief

- **Lattice:** Beams transmit axial force only. Bending and torsion come from triangulated box sections, not beam bending stiffness. A beam's rest length is mutable state: plastic flow changes it, and a broken beam is removed from the load path.
- **Aerodynamics:** Each strip has a bound vortex at the quarter chord and trailing legs. The collocation point sits at 3/4 chord. The section lift-curve slope already includes the 2D bound-vortex effect, so the solver induces velocity from the **trailing legs only**. That avoids counting chordwise self-induction twice. Induced velocities, lift and stall fraction are relaxed and mixed spanwise for stability.
- **Stall:** The shared section model blends attached flow (`a0 · (α − α0)`) into separated flat-plate flow (`sepLift · sin(2α)`) with a smoothstep wider than the raw section width. Profile drag blends to a separated drag term. There is no binary stall switch.
- **Materials:** Each beam performs a 1D trial-stress update. Beyond yield, plastic strain accumulates and the rest length changes, so unloading leaves permanent deformation. Damage lowers stiffness and strength. Reversed stress cycles accumulate fatigue below the ultimate load. Exceeding ultimate stress, the plastic strain limit or fatigue life breaks the beam.
- **Propeller:** Blade-element momentum integrates thrust and torque along three blades. A governor drives pitch to hold 2,350 rpm. Thrust acts along the live engine axis; the reaction torque is applied as a force couple on the nose ring.

Details and constants: [docs/physics.md](docs/physics.md) and [docs/aerodynamics.md](docs/aerodynamics.md).

---

## Installation

Requirements: **Node.js 20 or newer** and npm. The project was developed and measured on Node 24.15.

```bash
git clone https://github.com/rasperrypy/FLEXION.git
cd FLEXION
npm install
```

There is no web page to open yet. Use the headless scripts below to run the simulation.

## Build and checks

```bash
npm run typecheck     # tsc --noEmit, strict TypeScript
npm run lint          # ESLint over src/ and scripts/
npm run format:check  # Prettier formatting check
npm test              # Vitest unit and regression tests (6 files, 17 tests)
npm run ci:smoke      # headless integration check across all six scenarios
npm run build         # typecheck + ES physics library bundle in dist-physics/
npx tsx scripts/tune.ts cruise 10
npx tsx scripts/bench.ts
```

`npm run build` produces the headless physics library bundle (`dist-physics/flexion-physics.js`,
with `three` kept external). There is **no `index.html` or browser bundle yet**; the 3D application
build arrives with the interface in v0.2.

---

## Using the simulation core

```ts
import { FlightSimulator } from './src/physics/FlightSimulator';

const sim = new FlightSimulator();
sim.loadScenario('cruise');

const dt = 1 / 60;
for (let frame = 0; frame < 600; frame++) {
  sim.setStickInputs(0, 0, 0); // pitch, roll, yaw in [-1, 1]; +pitch = pull
  sim.step(dt);
}

const t = sim.telemetry;
console.log(t.tas, t.altitude, t.bankDeg, sim.log);
```

`setStickInputs(pitch, roll, yaw, throttleAxis?)` accepts optional throttle rate. Stick axes follow
pilot convention: `+pitch` pulls (nose up), `+roll` rolls right, `+yaw` yaws right. `+throttleAxis`
increases throttle.

### Scenarios

| ID          | Purpose              | Setup                                                                                     |
| ----------- | -------------------- | ----------------------------------------------------------------------------------------- |
| `runway`    | Takeoff              | Parked on Runway 09 with engine warm, brakes set, three wheels on the ground.             |
| `cruise`    | Free flight          | Trimmed level flight near 820 m with stability assist on and live wind and turbulence.    |
| `stall`     | Stall recovery       | Flaps half, nose high and slow, assist off. Unload the wing and recover.                  |
| `crosswind` | Approach and landing | Short final with a 9 m/s left crosswind, flaps and assisted approach.                     |
| `rig`       | Static wing test     | Pinned fuselage, distributed upward wing loads, automatic ramp to 150% design limit load. |
| `crash`     | Impact test          | Steep descent into the terrain with engine off, to exercise plastic collapse and breakup. |

Scenario parameters live in `src/physics/FlightSimulator.ts`. The starts, assist behaviour and
structural outcomes are exercised by the regression suite in `src/tests/`.

### Headless runner

```bash
npx tsx scripts/tune.ts runway 10
npx tsx scripts/tune.ts cruise,stall,crosswind 10
npx tsx scripts/tune.ts rig 26
npx tsx scripts/tune.ts crash 6
```

`scripts/tune.ts` prints air data, attitude, thrust, rpm, broken beams, integrity, stress, wing flex,
stall severity, rig load, wing-tip deflection and wheel count at fixed intervals. It is a diagnostic
runner, not an assertion suite. Regression tests live in `src/tests/`.

### Public API summary

| Method                                                   | Function                                                                                          |
| -------------------------------------------------------- | ------------------------------------------------------------------------------------------------- |
| `loadScenario(id)`                                       | Rebuild the aircraft and load a scenario. Calls `onAircraftReplaced` for a view layer.            |
| `step(dt)`                                               | Advance physics by one rendered frame.                                                            |
| `setStickInputs(pitch, roll, yaw, throttleAxis?)`        | Set pilot stick axes and optional throttle axis.                                                  |
| `adjustThrottle(axis, dt)` / `setThrottleTarget(v)`      | Change throttle target directly.                                                                  |
| `setBrake(held)` / `toggleParkingBrake()`                | Wheel brakes and parking brake.                                                                   |
| `quickTakeoff()`                                         | Runway only: release brakes and set takeoff power.                                                |
| `toggleEngine()`, `cycleFlaps()`, `setFlapsSetting(v)`   | Engine and flap controls.                                                                         |
| `toggleAssist()`, `addTrim(delta)`                       | Stability assist and elevator trim.                                                               |
| `togglePause()`, `setPaused(v)`                          | Pause state.                                                                                      |
| `setWeatherPreset(id)`, `setWeatherParams(partial)`      | Weather presets (`calm`, `breezy`, `gusty`, `storm`) and custom wind, turbulence and temperature. |
| `setRigAutoRun(run, limitPct?)`, `setRigLoadTarget(pct)` | Load-rig control.                                                                                 |

Telemetry fields, alerts, log and FX event contracts are described in
[docs/simulation.md](docs/simulation.md).

---

## Testing and validation

```bash
npm run typecheck
npm test
npm run ci:smoke
npx tsx scripts/tune.ts cruise,stall,crosswind,rig,crash,runway 10
```

- Unit and regression tests use **Vitest** and live in `src/tests/` (6 files, 17 tests). They cover
  the section stall curve, wind conventions and scenario isolation, runway stance, cruise hold,
  stall onset and recovery, crosswind approach and rollout, plasticity, crash response and the rig.
- `npm run ci:smoke` runs all six scenarios and fails on clear physics or stability regressions.
- `scripts/tune.ts` is the diagnostic scenario runner. `scripts/bench.ts` measures solver cost, and
  `scripts/takeoff.ts` runs a scripted takeoff.

See [docs/testing.md](docs/testing.md) for the validation approach and
[docs/performance.md](docs/performance.md) for measured numbers and method.

---

## Status and roadmap

**Available now:** physics core, material model, lifting-line aerodynamics with smooth stall, propeller
model, atmosphere and gusts, ground contact and gear, flight assistance, six headless scenarios,
telemetry and diagnostic scripts.

**Not built yet:** 3D renderer, web page, cockpit/HUD, camera system, audio, visual effects, keyboard
and pointer controls, save/load, settings UI.

**Next (planned, v0.2):** Three.js scene, live lattice and strip rendering, debug views, cameras and
the interactive flight interface. These are not built yet.

See [ROADMAP.md](ROADMAP.md) for the staged plan. Planned items are not presented as existing features.

---

## Documentation

| Document                                               | Contents                                                                      |
| ------------------------------------------------------ | ----------------------------------------------------------------------------- |
| [docs/architecture.md](docs/architecture.md)           | Modules, frames, coordinates, loop order, view-layer contract.                |
| [docs/physics.md](docs/physics.md)                     | XPBD solver, materials, plasticity, damage, fatigue, fracture, contacts, rig. |
| [docs/aerodynamics.md](docs/aerodynamics.md)           | Lifting-line solver, stall model, controls, propeller, atmosphere.            |
| [docs/simulation.md](docs/simulation.md)               | Scenarios, assist logic, telemetry, events, public API.                       |
| [docs/testing.md](docs/testing.md)                     | Tests, headless validation and acceptance metrics.                            |
| [docs/performance.md](docs/performance.md)             | Measured solver cost, method and limits.                                      |
| [docs/build-and-release.md](docs/build-and-release.md) | Toolchain, checks, versioning and release process.                            |
| [docs/research.md](docs/research.md)                   | Historical background research and original design notes.                     |

---

## Contributing

Read [CONTRIBUTING.md](CONTRIBUTING.md) and [CODE_OF_CONDUCT.md](CODE_OF_CONDUCT.md). In short:

1. Branch from `main`.
2. Keep changes focused. For physics changes, include the scenario or test evidence.
3. Run `npm run typecheck` and `npm test`.
4. Update docs, `CHANGELOG.md` and `ROADMAP.md` when behaviour changes.
5. Open a pull request using the repository template.

## Security

Report vulnerabilities as described in [SECURITY.md](SECURITY.md). Do not open public issues for
unfixed security problems.

## License

FLEXION is released under the [MIT License](LICENSE).
