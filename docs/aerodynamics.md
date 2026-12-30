# Aerodynamics and atmosphere

The aerodynamic model lives in `src/physics/Aerodynamics.ts`; strip and section definitions and the
AF-01 propeller are built in `src/physics/Aircraft.ts`. Atmosphere and wind are in
`src/physics/Atmosphere.ts`.

## Live strip geometry

The AF-01 has 38 strips: 24 wing strips (7 span stations per side, 6 bays, two strips per bay per
side), 8 horizontal-tail strips (3 stations per side, two strips per bay per side) and 6 fin strips
(4 stations, two strips per bay). Each strip is defined on **live lattice nodes**:

- `pA`, `pB`: quarter-chord endpoints across the strip span;
- `pMid`: force reference point between them;
- `pC`: collocation/control point at three-quarter chord;
- `eChord`, `eSpan`, `eNormal`: chord, span and normal unit vectors rebuilt from deformed geometry
  before each aerodynamic solve.

Forces are distributed to the strip's fixed set of attachment nodes with static weights, so wing
bending, twist and tail flex feed directly back into local flow angles. A wing strip is active only
if its structural bay retains at least 34% integrity.

## Section model

The shared section model is exported as `evaluateSection`. It blends an attached-flow curve into a
separated flat-plate curve:

- **Attached lift:** `clAtt = a0 · (alphaAtt − alphaZero)`, clamped to ±2.2.
- **Separated lift:** `clSep = sepLift · sin(2 · alphaSep)`.
- **Blend fraction:** `s` is a smoothstep from 0 to 1 over `stallWidth · STALL_BLEND_SCALE` radians
  beyond the positive or negative stall threshold. `STALL_BLEND_SCALE = 1.6` widens the raw section
  width so the coupled wing does not jump between branches. The simulator can pass a converged,
  spanwise-mixed stall fraction back into the section model (`stallOverride`) so lift and drag use
  the same separation state.
- **Drag:** attached profile drag plus lift-dependent drag blends to separated drag:
  `cd = cd0 + 0.012·clAtt²·(1−s) + (1.18·sin²(alphaSep) + 0.06)·s`.

There is no binary stall switch. Separation is continuous, and drag rises as lift falls.

Section definitions in `Aircraft.ts`:

| Surface         | `a0` (1/rad) | `alphaZero` |    Positive stall | Raw width |  `cd0` | `sepLift` |
| --------------- | -----------: | ----------: | ----------------: | --------: | -----: | --------: |
| Wing            |          5.8 |  −0.036 rad | 0.225 rad (12.9°) |  0.11 rad | 0.0085 |      1.06 |
| Horizontal tail |          4.9 |           0 | 0.240 rad (13.8°) |  0.10 rad |  0.011 |      1.00 |
| Fin             |          4.4 |           0 | 0.250 rad (14.3°) |  0.10 rad |  0.012 |      1.00 |

Flaps and control surfaces shift the local section angle and stall threshold through `stallBonus`.
Flap deflection is positive trailing-edge-down; ailerons move differentially, elevator positive is
trailing-edge-down on the tail (nose down), and rudder positive yaws the nose right.

## Lifting-line solver

The solver is a nonlinear lifting line over all active strips:

1. Build local air-relative velocity at each strip from wind (with shear and turbulence), strip
   velocity, prop slipstream and the fuselage/wake influence.
2. Iterate (default 110 iterations, relaxation 0.03):
   - compute geometric and effective angles of attack for each active strip;
   - accumulate induced velocity from all other strips' trailing wake legs using a viscous vortex
     core (`r² + 0.15²`) to bound close passes;
   - update target circulation from the section model and current local speed;
   - relax toward the target, clamp circulation changes and apply a light spanwise smoothing pass
     over neighbouring strips on each surface half.
3. On the final pass, recompute induced velocity, set strip force from the Kutta–Joukowski relation
   using the live chord, span and local speed, resolve it into lift and drag directions, and apply
   ground effect and separated-flow drag.
4. Add fuselage drag from a coarse axial/cross-flow model attached to fuselage nodes.

Important implementation detail: **the wake uses the two trailing legs only.** A horse-shoe vortex
includes a bound segment at the quarter chord, but the 2D bound-vortex effect at the 3/4-chord
collocation point is already represented by the section slope `a0`. Including the bound segment in
the induced-velocity sum counts that self-induction twice and roughly halves the lift slope. The
wake legs start at the 3/4-chord line, the inboard root legs across the fuselage are omitted so the
left and right halves act as one continuous surface, and induced normal velocity and stall fraction
are lightly filtered spanwise. This was corrected in the current validation pass.

Mutual interference is automatic: every strip's wake contributes velocity at every other strip's
control point, so wing downwash reaches the horizontal tail and fin, and tail/fin wakes interact.
The wake is fixed at each solve (no free wake roll-up or time history).

### Ground effect and slipstream

Wing strips inside a height-dependent ground-effect zone receive a lift-slope modification; the
exact height and span factors are in `Aerodynamics.compute`. The propeller slipstream is modelled as
an axisymmetric velocity increment in a tube behind the propeller, added to the local wind for
surfaces and nodes inside it.

## Propeller

The propeller is a 3-blade, 6-radial-element blade-element model:

- Radius 1.1 m, root chord 0.145 m, tip chord 0.08 m, 0.26 rad root twist, 6.0 kg·m² inertia.
- Pitch range 0.16–0.68 rad at 75% radius, target 2,350 rpm.
- Engine limits: 260 kW, 1,150 N·m, starter/idle assist below 70 rad/s.
- For each radial element, inflow angle, angle of attack, local lift/drag and thrust/torque are
  integrated along the blade. `evaluatePropeller` is exported for calibration.
- In operation a governor drives pitch with RPM error and acceleration (rate-limited), while a
  simple spool model follows throttle. With the engine off, pitch moves toward fine and the
  propeller windmills down.
- Thrust is applied along the live prop axis at the engine mount nodes. Reaction torque is applied
  as a force couple on the nose ring. The engine acceleration torque is represented through the
  propeller reaction; the small `qEng − qProp` transient is not separately applied to the airframe
  (a known limitation).

`Aircraft.primePropeller` places the propeller at the equilibrium pitch and rpm for a scenario's
initial speed, power and density so a run does not start with a transient.

## Atmosphere and wind conventions

`Atmosphere` implements the ISA troposphere (density, pressure, temperature, speed of sound, Mach) up
to 11 km with a temperature offset; above that it clamps gently. `DEFAULT_WEATHER` is 4 m/s,
direction 155°, turbulence 0.12, temperature offset 0.

- **Wind direction is the direction the air moves toward**, in degrees: 0° = `+X`, 90° = `+Z`,
  180° = `−X`. Mean wind is `speed · (cos(dir), 0, sin(dir))`. The `windFromLabel()` helper converts
  to the direction the wind comes from for display. The crosswind scenario uses 9 m/s toward +Z,
  which is a wind from the left/north for an eastbound aircraft.
- **Wind shear** uses height above ground: `shear = 0.72 + 0.28·min(1, agl/28)`. The simulator
  registers a terrain-height provider so `windAt` works over the mountains, and samples local wind
  at the centre of mass for air data.
- **Turbulence** is an Ornstein–Uhlenbeck process per axis with correlation times 1.6 s
  (longitudinal), 0.9 s (vertical) and 1.15 s (lateral). Sigmas grow with airspeed and mean wind.
  A discrete gust front is added when intensity exceeds 0.45. A seeded PRNG makes a run repeatable.
- **Scenario refresh:** on `loadScenario`, the simulator refreshes the atmosphere with zero gusts
  at the spawn point before priming the propeller and computing telemetry, so weather does not leak
  between scenarios and load-time air data matches the first step.

Weather presets: `calm` (0.5 m/s, 0.02 turbulence), `breezy` (6 m/s, 0.2), `gusty` (11 m/s, 0.58),
`storm` (17 m/s, 1.0). Custom values are set with `FlightSimulator.setWeatherParams`.

## Known limitations

- Fixed wake, no roll-up or dynamic wake memory.
- No asymmetric stall trigger; wing drop comes only from bank, sideslip, turbulence or existing
  perturbations. There is no buffet model.
- No dynamic stall, hysteresis, Reynolds-number or compressibility corrections.
- Flap deflection still affects the stall boundary and local angle through the same strip control
  path; a sharp branch break remains possible at some flap settings before the spanwise blend fully
  smooths it.
- Fuselage aerodynamics is a coarse drag-only model, not a panel method.
