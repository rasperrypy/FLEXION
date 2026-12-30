# Architecture

## Scope and status

FLEXION is currently a headless TypeScript simulation core. The simulation runs in Node through
`tsx` scripts and exposes a frame-stepped API. A real-time 3D view and browser UI are not implemented
yet; [View-layer contract](#view-layer-contract-not-yet-implemented) describes what such a layer will
need.

## Source layout

| Path                             | Role                                                                                                                                                               |
| -------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| `src/physics/FlightSimulator.ts` | Runtime facade. Owns the aircraft, atmosphere, scenario state, controls/assist, rig, telemetry, alerts and events.                                                 |
| `src/physics/SoftBody.ts`        | Node/beam lattice, typed-array XPBD solver, ground contact and friction, once-per-frame material update, break events.                                             |
| `src/physics/Aerodynamics.ts`    | Section coefficient model, trailing-wake horseshoe influence, lifting-line fixed-point solve, strip forces, blade-element propeller, slipstream and fuselage drag. |
| `src/physics/Aircraft.ts`        | Procedural builder for the AF-01 Kestrel: nodes, beams, masses, gear, propeller, control surfaces and aerodynamic strips.                                          |
| `src/physics/Atmosphere.ts`      | ISA atmosphere, mean wind, terrain-relative shear, Ornstein–Uhlenbeck gusts, discrete gust fronts, weather presets.                                                |
| `src/physics/World.ts`           | Analytic test range: runway, airfield, coast, sea and mountains; ground sampler for the solver.                                                                    |
| `src/physics/materials.ts`       | Effective material definitions and per-beam material parameters.                                                                                                   |
| `src/tests/`                     | Vitest tests.                                                                                                                                                      |
| `scripts/`                       | Curated headless runners, benchmarks, CI smoke checks and library build config.                                                                                    |
| `docs/research.md`               | Historical background research and original design notes.                                                                                                          |

The AF-01 builder currently produces 209 nodes, 927 beams and 38 aerodynamic strips with a total mass
of 1,000 kg. `src/tests/core.test.ts` checks the lower bounds and mass.

## Coordinate system and units

- **World frame:** `+X` forward/east along Runway 09, `+Y` up, `+Z` right/south toward the sea.
  Mountains rise toward `-Z`.
- **Aircraft frame:** `+X` forward along the fuselage, `+Y` up, `+Z` right. Heading is measured from
  `+X` toward `+Z`; telemetry reports compass-style heading where `90°` is `+X`.
- **Angles:** control deflections, strip angles and rates are in radians internally. Telemetry
  reports attitude, angle of attack and sideslip in degrees.
- **Units:** SI throughout (metres, seconds, kilograms, newtons, pascals, kelvin, watts).
- **Gravity:** `9.81 m/s²`, passed to the solver by `FlightSimulator`.

World landmarks are defined in `src/physics/World.ts`: `RUNWAY` spans `x = -260…1140` with half-width
14 m and a paved surface at `y = 0.035`; the flat `AIRFIELD` spans `x = -420…1280` and
`|z| ≤ 205`; sea level is `y = -2.4`. Terrain is exactly flat across the airfield and blends into
coastal noise, foothills and ridged mountains outside it.

## Runtime flow

`FlightSimulator.step(dtRequest)` is the only frame entry point.

1. **Clamp and clock.** `dt` is clamped to `[1/240, 1/30]` s and time counters advance. Paused
   simulations return without changing state.
2. **Reference state and atmosphere.** Centre-of-mass velocity and position are sampled.
   `Atmosphere.update(dt, altitude, tas)` refreshes density, speed of sound, mean wind, gust state
   and turbulence intensity.
3. **Controls and assistance.** `applyControls(dt)` smooths stick deflections, moves throttle spool,
   sets brake values on the gear hubs, updates steering and (if enabled) computes stability-assist
   surface commands. Actuator targets are rate-limited.
4. **Solver frame.** Node force accumulators are cleared; rig loads are applied if the load rig is
   active. `SoftBody.step` runs `SUBSTEPS = 24` substeps with `SOLVER_ITERATIONS = 8`.
   - Every sixth substep (`AERO_EVERY = 6`, 144 Hz), the live strip and prop geometry is refreshed, nose
     steering is applied, and `Aerodynamics.compute(..., subDt * AERO_EVERY, true)` writes forces
     into node `aero` accumulators. Those forces are held for the following substeps.
   - Each substep solves beam constraints and contacts, then applies ground friction.
5. **Material update.** After the substeps, `SoftBody` runs `updateMaterials` once for the frame:
   stress, plasticity, damage, fatigue, fracture and break events.
6. **Publish and observe.** The aircraft updates live geometry, body events are drained into
   alerts/log/FX events, the body frame is recomputed, telemetry and alerts are refreshed, and
   `physicsMs` is recorded.

## Key constants

| Constant                       | Value                    | Location             |
| ------------------------------ | ------------------------ | -------------------- |
| `FIXED_DT`                     | `1/60 s`                 | `FlightSimulator.ts` |
| `SUBSTEPS`                     | 24                       | `FlightSimulator.ts` |
| `SOLVER_ITERATIONS`            | 8                        | `FlightSimulator.ts` |
| `AERO_EVERY`                   | 6 substeps (144 Hz aero) | `FlightSimulator.ts` |
| Aero fixed-point iterations    | 110                      | `Aerodynamics.ts`    |
| Aero relaxation                | 0.03                     | `Aerodynamics.ts`    |
| AF-01 target mass              | 1,000 kg                 | `Aircraft.ts`        |
| Design limit / ultimate factor | 4.4 g / 1.5              | `Aircraft.ts`        |

## Physics and rendering synchronization

The simulation uses a fixed frame step of 1/60 s and a fixed substep count. `SoftBody` keeps its hot
state in flat typed arrays and synchronizes positions and velocities to `BodyNode` objects at each
substep callback and at the end of the frame. Strip geometry (`pA`, `pB`, `pC`, `pMid`, `eChord`,
`eSpan`, `eNormal`) and `Aircraft.controls` are refreshed after the solver and before telemetry, so a
view can read a consistent post-frame snapshot.

### View-layer contract (not yet implemented)

No renderer exists. The following exported state is intended for a future view layer:

- `FlightSimulator.onAircraftReplaced(aircraft)` fires when a scenario builds a new aircraft. Mesh,
  gear and propeller bindings must be rebuilt from the new object.
- `sim.aircraft.body.nodes` and `.beams` give live node positions, beam stress ratios, plastic
  strain, fatigue damage, material name, component, kind and broken state.
- `sim.aircraft.strips` gives live strip geometry, angle of attack, `cl`, `cd`, `stall`, lift, drag
  and force vectors.
- `sim.aircraft.gearUnits` gives hub node indices, wheel radius and width; `sim.aircraft.prop` gives
  axis, origin, radius, blade count, angle and rpm.
- `sim.telemetry` is the per-frame instrument snapshot; `sim.alerts`, `sim.log` and `sim.fxEvents`
  carry display and effect data.
- `sim.noseSteerRad` is the current nose-wheel steering angle.

A renderer must not mutate solver state. It should rebuild geometry on `onAircraftReplaced`, read
post-frame data, and consume or clear `fxEvents` after handling them. `fxEvents` is a plain array;
there is no automatic drain method yet.

## Extension points

- **New aircraft:** add a builder alongside `createAircraft` that returns the same `Aircraft`
  structures (nodes, beams, strips, gear, prop, controls).
- **New scenario:** add an entry to `SCENARIOS` and a `switch` case in `loadScenario`.
- **New weather:** add a preset in `Atmosphere.ts`; presets are data, not code paths.
- **New material:** add a `MaterialName` and definition in `materials.ts`; beams reference materials
  by name.

## Known architectural limits

- The aerodynamic solve repeats up to four times per frame and uses 110 fixed-point iterations. This
  is the main cost to address before real-time rendering.
- The material update runs once per frame, while strain is integrated inside substeps. Very fast
  impacts are therefore resolved by the substep contact solver but damage is sampled at frame rate.
- Aeroelastic coupling has no explicit lag or hysteresis; loads update at 144 Hz on the current
  structural state.
- The aerodynamic wake is fixed at each solve; it does not roll up or persist between frames.
