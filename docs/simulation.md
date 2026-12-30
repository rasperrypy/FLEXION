# Simulation layer, API and scenarios

`FlightSimulator` (`src/physics/FlightSimulator.ts`) is the public entry point to the simulation.
It owns the current `Aircraft`, the `Atmosphere`, input state, assist integrators, scenario setup,
the load rig, telemetry, alerts, log and FX events.

## Scenarios

Six headless scenarios are defined in `SCENARIOS` and created in `loadScenario`. Each scenario builds
a fresh AF-01, places and orients it, sets weather, power, flaps, assist and brakes, then refreshes
the atmosphere and primes the propeller.

| ID          | Intent                   | Key configuration                                                                                                                                           |
| ----------- | ------------------------ | ----------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `runway`    | Takeoff from Runway 09   | Three-point stance near the threshold, engine warm, parking brake set, assist on, live light wind. `quickTakeoff()` releases brakes and sets 0.88 throttle. |
| `cruise`    | Trimmed free flight      | ~820 m altitude, flaps up, assist on, live wind and turbulence.                                                                                             |
| `stall`     | Departure stall recovery | Flaps half, high pitch and low speed, assist off, nose-high attitude.                                                                                       |
| `crosswind` | Short-final approach     | 26 m AGL, 9 m/s crosswind from the left, flaps 0.5, zero-sideslip crab, assisted approach.                                                                  |
| `rig`       | Static wing load test    | Fuselage pinned at the rig site, automatic ramp to 150% design limit load.                                                                                  |
| `crash`     | Impact test              | Steep descent with engine off into the terrain to exercise plastic collapse and breakup.                                                                    |

Scenario parameters live in the `switch` in `loadScenario`. The starts, assist behaviour and
structural outcomes are exercised by the regression suite in `src/tests/`.

### Load rig

The rig pins selected fuselage frames, applies a distributed upward force on wing nodes, and ramps
`rigPercentTarget` toward `rigLimitPct` at 6.5% DLL/s. Checkpoint percentages are
`[100, 120, 150, 175, 200]`. When a wing beam breaks, the automatic ramp stops and holds the current
load; the result is logged and recorded. Checkpoint records contain tip deflection, maximum wing
stress percent, broken-wing count, plastic-wing count and pass/fail. `setRigLoadTarget(pct)` pauses
the automatic ramp and sets a manual target; `setRigAutoRun(run, limitPct?)` restarts or pauses it.

## Controls and flight assistance

Pilot inputs are axes in `[-1, 1]`: `+pitch` pulls (nose up), `+roll` rolls right, `+yaw` yaws right.
`+throttleAxis` increases throttle. Inputs are smoothed with a 55 ms time constant. Control surface
targets are rate-limited (ailerons 3.4 rad/s, elevator 2.4 rad/s, rudder 2.8 rad/s, flaps 0.42 rad/s
of command). Deflection limits are ±0.20 rad ailerons, ±0.22 rad elevator, ±0.24 rad rudder and
±0.36 rad flaps. The elevator trim input is clamped to ±0.22 rad.

Stability assist (`assistEnabled`, on by default) acts only through the real control surfaces:

- **Roll:** rate damping, direct bank stiffness when the roll stick is near neutral, and a slow
  integral term that cancels engine torque and holds bank near level. The integral unwinds while
  the pilot commands roll.
- **Roll detail:** roll-rate damping gain 0.14, bank stiffness gain 0.34, and an integral term
  clamped to ±0.06 rad.
- **Pitch:** pitch-rate damping (0.105 gain) plus vertical-speed feedback and a trim integrator
  while the pitch stick is released. Clean-configuration gains are 0.011 (vertical speed) and 0.005
  (integral); landing configuration uses 0.024 and 0.008. Clean configuration targets zero vertical speed. In landing
  configuration (flaps > 0.25 and either low speed or the `crosswind` scenario) and below 0.55
  throttle, it targets a gentle sink (`−min(2.6, max(1.0, 0.6·AGL))` m/s), trims approach speed
  toward 44 m/s with throttle, and reduces power to near idle below 4 m AGL for the flare. Pilot
  pitch/throttle input, or throttle above 0.55, releases the approach hold.
- **Yaw:** yaw-rate and sideslip damping, weakened on the ground and at low speed. A clamp limits
  the sideslip term.
- **Ground handling:** on the ground with assist on, rudder and nose-wheel steering hold runway
  heading and ease toward the centreline. The pilot yaw stick fades the hold out. Nose steering is
  limited to ±0.6 rad. Assist also applies a small main-wheel brake bias for yaw authority.
- **Auto-brake:** with assist on, flaps out, wheels on the ground, throttle below 0.45 and pitch
  stick near neutral, main-wheel brakes apply at 0.6 for rollout.
- **Nose-wheel planting:** a small nose-down elevator bias (0.03 rad) is added during the ground
  roll between 12 and 45 m/s to keep the nose wheel loaded; pitch input fades it out.

With assist off, the pilot has direct, rate-limited control of all surfaces.

## Engine and propeller handling

The engine follows a first-order spool with time constant 0.34 s when on and 0.6 s when off. Throttle
target changes at 0.62/s with `adjustThrottle` or the throttle axis. `primePropeller` sets initial
pitch and rpm. `toggleEngine` shuts down or starts the engine. Propeller outputs include thrust,
propeller torque, engine torque, efficiency, rpm and slipstream strength.

## Public API

```ts
import { FlightSimulator, SCENARIOS, FIXED_DT } from './src/physics/FlightSimulator';
```

| Member                                            | Description                                                                          |
| ------------------------------------------------- | ------------------------------------------------------------------------------------ |
| `loadScenario(id)`                                | Rebuild the aircraft and reset all state for a scenario. Calls `onAircraftReplaced`. |
| `step(dtRequest)`                                 | Advance one frame. `dt` is clamped to 1/240–1/30 s.                                  |
| `setStickInputs(pitch, roll, yaw, throttleAxis?)` | Set pilot axes.                                                                      |
| `adjustThrottle(axis, dt)`                        | Integrate throttle target at `0.62 · axis · dt`.                                     |
| `setThrottleTarget(v)`                            | Set throttle target in `[0, 1]`.                                                     |
| `setBrake(held)`                                  | Hold or release wheel brakes.                                                        |
| `toggleParkingBrake()`                            | Toggle parking brake.                                                                |
| `quickTakeoff()`                                  | Runway only: release brakes, set takeoff power.                                      |
| `toggleEngine()`                                  | Start or shut down the engine.                                                       |
| `cycleFlaps()`, `setFlapsSetting(v)`              | Cycle 0 → 0.5 → 1 or set flap setting directly.                                      |
| `toggleAssist()`                                  | Toggle stability assist.                                                             |
| `togglePause()`, `setPaused(v)`                   | Pause state; paused `step` calls do nothing.                                         |
| `addTrim(delta)`                                  | Adjust elevator trim, clamped to ±0.22 rad.                                          |
| `setWeatherPreset(id)`                            | Apply `calm`, `breezy`, `gusty` or `storm`.                                          |
| `setWeatherParams(partial)`                       | Set custom weather and refresh mean wind immediately.                                |
| `setRigAutoRun(run, limitPct?)`                   | Start or pause the rig load ramp.                                                    |
| `setRigLoadTarget(pct)`                           | Set a manual rig load target.                                                        |

Public state read by callers and tools: `aircraft`, `telemetry`, `scenarioId`, `scenario`, `log`,
`alerts`, `fxEvents`, `crashed`, `crashSpeed`, `impactKick`, `weatherPresetId`, `rigCheckpoints`,
`rigFailurePct`, `noseSteerRad`, `onAircraftReplaced`.

## Telemetry

`sim.telemetry` is refreshed once per frame and has these groups:

- **Air data:** `ias`, `tas`, `gs`, `mach`, `q` (dynamic pressure), `rho`, `altitude`, `agl`, `vs`,
  `aoaDeg`, `betaDeg`, `headingDeg`, `pitchDeg`, `bankDeg`.
- **Loads and propulsion:** `gLoad`, `gPeak`, `gMin`, `thrust`, `rpm`, `propEfficiency`, `powerKW`.
- **Attitude rates:** `rollRate`, `pitchRate`, `yawRateRight` (rad/s).
- **Structure:** `integrity`, `fuselageIntegrity`, `wingLIntegrity`, `wingRIntegrity`,
  `tailIntegrity`, `gearIntegrity`, `brokenBeams`, `totalBeams`, `plasticBeams`, `fatigueBeams`,
  `maxStressRatio`, `maxWingStressRatio`, `maxFatigueDamage`, `maxPlasticStrain`,
  `wingTipDeflectionL/R`, `wingTipFlexPct`.
- **Status and forces:** `stall`, `stallSeverity`, `overspeed`, `crashed`, `gearOnGround`,
  `weightOnWheels`, `brake`, `flapsSetting`, `engineOn`, `assist`, `paused`, `wingLift`, `wingDrag`,
  `liftToDrag`.
- **Timing and solver:** `time`, `simSteps`, `physicsMs`, `aeroActiveStrips`, `aeroResidual`.
- **Rig:** `rigActive`, `rigAppliedPct`, `rigTargetPct`, `rigAutoRun`, `rigLimitPct`,
  `rigTipDeflectionCm`, `rigMaxWingStressPct`, `rigBrokenWing`, `rigPlasticWing`, `rigFailurePct`,
  `rigCheckpoints`.

Air data uses local wind at the centre of mass (not the raw mean wind). `crashed` reflects the
simulator's impact state. Plastic and fatigue counts include beams that later broke.

## Alerts, log and FX events

- `sim.alerts` is the current alert list (`level`, `title`, `detail`), covering items such as stall
  warning, overspeed, structural failure, hard landing and crash state. It is refreshed each frame.
- `sim.log` is a bounded chronological event list (`id`, `time`, `level`, `text`). Repeated messages
  are throttled.
- `sim.fxEvents` is a queue of pending events for a view layer: `type` is `break`, `impact`,
  `touchdown` or `smoke`, with world position, strength and an optional gear flag. The queue is reset
  on scenario load; the future view layer should handle and clear consumed events.
- `sim.onAircraftReplaced(aircraft)` lets a view rebind its mesh when a scenario creates a new
  aircraft.

## Crash and impact handling

Ground contacts report normal impact speeds. The simulator turns significant impacts into FX events,
alerts and log entries; an airframe impact above the crash threshold sets `crashed`, stores
`crashSpeed` and adds `AIRFRAME IMPACT`. Beam breaks are reported with their utilisation. Gear
strut yield/failure and skin/rib failures get their own log entries. Post-impact the wreck remains
in the solver and settles under gravity, friction and damping.

## Known limits and integration needs

- There is no UI or key mapping yet; a future UI must map keyboard, pointer or gamepad input to the
  axes and buttons above.
- The view layer must rebuild bindings on `onAircraftReplaced` and read post-frame node/strip state.
- Telemetry has no history buffers; a UI that needs plots should record samples itself.
- The assisted approach hold is a simple heuristic for the crosswind scenario, not a general
  autopilot or autoland system.
