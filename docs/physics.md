# Physics engine

The physics stack lives in `src/physics/SoftBody.ts`, `src/physics/materials.ts` and
`src/physics/Aircraft.ts`. `FlightSimulator.ts` drives it. This document describes the implemented
models and their limits.

## Node/beam lattice

The airframe is a 3D truss of point masses (`BodyNode`) and axial beams (`Beam`). Beams carry axial
force only. Bending stiffness and torsion come from closed, triangulated box sections (spars, ribs,
skin panels, braces), not from independent bending elements.

Each node stores mass, inverse mass, collision radius, role (`structure`, `wheel`, `engine`,
`support`), flags, velocity, accumulated external force and aerodynamic force. Each beam stores its
two node indices, material, area, rest length, compliance, damping, component, segment key, label,
stress state, plastic strain, damage, fatigue state and broken flag.

The AF-01 Kestrel lattice is generated procedurally:

- **Fuselage:** 10 octagonal ring frames with nose and tail cone nodes; longerons, frame rings and
  diagonal skin panels.
- **Wings:** 7 span stations per side, 6 nodes per station; front and rear spar caps, leading-edge
  and hinge stringers, ribs, spar webs, torsion diagonals and shear panels. Root fittings connect
  every root node to the nearest fuselage nodes; carry-through beams join left and right root
  stations.
- **Horizontal stabiliser:** 3 stations per side around a 4-node section, with root fittings and a
  carry-through spar.
- **Vertical fin:** 4 stations on a 4-node section, with root fittings.
- **Gear:** main gear hubs are attached to the wing front spar, rear spar and fuselage; the nose hub
  attaches to the forward fuselage. Gear struts use the compliant `gear` material.
- **Propeller:** a separate blade-element model; its thrust and reaction forces attach to the nose
  ring. A spinner node adds mass at the nose.
- **Ballast:** extra mass is distributed across forward fuselage rings to reach 1,000 kg and put the
  centre of mass ahead of the main gear.

Beams may belong to `fuselage`, `wingL`, `wingR`, `htailL`, `htailR`, `vtail`, `gearNose`, `gearL`,
`gearR` or `engine`. Component integrity and wing-strip deactivation are derived from these groups.

## XPBD solver

`SoftBody.step(dtFrame, options)` is a small-step eXtended Position Based Dynamics solver:

1. Pull node and beam state into flat typed arrays.
2. For each substep (`dt = dtFrame / substeps`):
   - integrate gravity and external forces into velocities, predict positions;
   - if a ground sampler is provided, run the normal contact projection inside the constraint loop;
   - for each of `iterations`: solve beam distance constraints with compliance
     `alpha = L0 / (E A)` and damping, and re-project ground penetration;
   - recover velocities from positions and apply ground restitution, Coulomb friction and wheel
     behaviour using the accumulated normal contact load;
   - run the `beforeSubstep` callback (the simulator uses this to refresh geometry and run
     aerodynamics every sixth substep).
3. Publish positions and velocities back to `BodyNode` objects.
4. Run `updateMaterials` once for the frame (plasticity, damage, fatigue, fracture).
5. Refresh stress, displacement and timing metadata.

`FlightSimulator` sets `SUBSTEPS = 24`, `SOLVER_ITERATIONS = 8`, gravity `9.81 m/s²`, and calls aero
every 6 substeps (144 Hz). The solver state is stored in typed arrays to avoid per-substep
allocations.

### Ground contact and tyres

`sampleGround(x, z, out)` from `World.ts` returns height, normal and surface flags (runway, water).
Colliding nodes are approximated as spheres of their stored radius. Penetration is projected out
along the surface normal inside each iteration; incoming normal velocity is removed with a small
restitution (0.04 for wheels, 0.02 for structure).

Normal contact impulse is accumulated per node during the substep and converted to a relaxed normal
load (25 ms time constant). Friction is applied after velocity recovery:

- **Wheel lateral grip:** cancels sideways slip up to `0.85 · N · dt / m` (0.5 in water), where `N` is the relaxed normal load and `m` is the hub mass.
- **Rolling resistance:** removes forward speed up to `0.022 · N · dt / m` (0.25 in water).
- **Brakes:** removes forward speed up to `0.78 · brake · N · dt / m` (0.5 in water; main wheels only in the simulator).
- **Non-wheel skin:** Coulomb limit `mu · N · dt / m` with `mu` 0.5 on runway, 0.58 on terrain, 1.4 in water.

The tangential speed budget is therefore proportional to real contact load, not to gravity alone. At rest on flat ground, `N/m ≈ g`, so the limits are close to `0.85 g`, `0.022 g` and `0.78 g` for grip, rolling and full braking.

- Wheel heading follows the projected wheel forward vector; the nose wheel can be steered up to
  ±0.6 rad by the simulator.

The brake value is set per wheel hub node. `FlightSimulator` applies brakes to the main gear only;
the nose wheel steers and rolls free.

## Material models

Materials are defined in `src/physics/materials.ts`. Each definition contains effective axial
modulus, tensile yield and ultimate stress, linear hardening modulus, failure strain, compressive
yield and ultimate factors (buckling relief for thin members), fatigue limit, rate, exponent, damping,
density and a debug colour.

| Material     | Use                                 | E (GPa) | Yield (MPa) | Ultimate (MPa) | Failure strain | Comp. yield factor |
| ------------ | ----------------------------------- | ------: | ----------: | -------------: | -------------: | -----------------: |
| `carbonSpar` | CFRP spar caps                      |     118 |         860 |           1280 |          0.013 |               0.74 |
| `carbonSkin` | CFRP sandwich skins and shear webs  |      48 |         270 |            410 |          0.018 |               0.50 |
| `rib`        | Composite ribs and stringers        |      58 |         330 |            470 |          0.022 |               0.72 |
| `frame`      | Aluminium fuselage frames           |      72 |         330 |            470 |          0.065 |               0.78 |
| `stringer`   | Aluminium stringers and skin panels |      72 |         295 |            420 |          0.052 |               0.60 |
| `joint`      | Steel root fittings                 |     190 |         920 |           1180 |          0.040 |               0.90 |
| `gear`       | Spring-steel gear struts            |     6.0 |         580 |            860 |           0.22 |               0.86 |

The `gear` modulus is deliberately an effective lumped value: compliant enough to show oleo-like
travel, while its stress scale can still break on a hard landing. Values are calibrated engineering
parameters, not certified allowables.

### Elasticity, plasticity and damage

Once per frame, for every intact beam:

1. Total strain is `epsTotal = len / restLength - 1` using the current rest length.
2. Effective modulus and strengths include accumulated damage:
   - `Eeff = E · max(0.12, 1 − 0.85·damage)`
   - `yieldEff = yieldStress · compYield · max(0.25, 1 − 0.5·damage)`
   - `ultEff = ultimateStress · compUlt · max(0.2, 1 − 0.62·damage)`
   - `compYield`/`compUlt` are the compressive factors when strain is negative.
3. Trial stress is `sigmaTrial = Eeff · epsTotal` (strain clamped to `[-0.85, 4.0]`).
4. If `|sigmaTrial| > ultEff`, the beam breaks immediately.
5. Otherwise, if damage is enabled and `|sigmaTrial| > yieldEff`, a 1D return mapping with linear
   isotropic hardening runs:
   `dGamma = (|sigmaTrial| − yieldEff) / (Eeff + H)`, plastic strain accumulates, stress becomes
   `sign · (yieldEff + H·dGamma)`, and the **rest length is updated** to
   `len / (1 + sigma / Eeff)`. The beam is now permanently longer or shorter after unloading.
6. Ductile damage grows with plastic strain (`0.55 · plasticStrain / failureStrain`, capped at
   0.85). Exceeding `failureStrain` breaks the beam with reason `plastic strain limit`.

The effective yield clamp was corrected during the current validation pass; before that fix a
`25×` factor prevented plastic flow. The model now produces permanent set before fracture.

### Fatigue

Fatigue is a half-cycle counting model driven by stress peaks. A cycle opens when stress exceeds
75% of the fatigue limit (`fatigueLimitFraction · ultimateStress`). When stress reverses sign above
10% of ultimate, a half cycle is recorded; the cycle closes when stress drops below 6% of ultimate.
Each recorded peak above the limit adds damage:

`0.5 · fatigueRate · ((peakRatio − limit)/(1 − limit))^(fatigueExponent·0.6) · peakRatio`

with `peakRatio = peakStress / ultimateStress`. Fatigue damage combines with ductile damage, reduces
stiffness and strength, and breaks the beam when fatigue damage reaches 1.0. The model is not a
full rainflow or S-N curve; it is designed to make repeated high-load cycles accumulate visibly.

### Fracture and failure accounting

A beam can fail by three paths: stress above the effective ultimate, plastic strain above the
material failure strain, or fatigue damage reaching 1.0. Broken beams are excluded from the solver
and from component integrity. `SoftBody` emits break events with beam label, component, position and
utilisation. The simulator turns them into FX events, alerts, log messages and telemetry counts.

Overall integrity is the fraction of all beams that are still intact; component integrity uses the
surviving fraction within that component's beams (fuselage, wing left/right, empennage, gear). A wing
segment whose own integrity falls below the stall cutoff (0.34) deactivates its aerodynamic strips,
so a failed bay stops producing lift.

## Load rig

The `rig` scenario pins selected fuselage rings and applies a distributed upward load across the
wing nodes proportional to a target percentage of design limit load (DLL). The automatic ramp runs
at 6.5% DLL per second up to a limit (default 150%, configurable to 200%), records checkpoints at
100/120/150/175/200%, and stops the ramp when wing beams break. Checkpoints store tip deflection,
maximum wing stress, broken-wing count, plastic-wing count and pass/fail. The rig uses the same
lattice and material update as flight; it is not a separate simplified beam model.

## Numerical guarantees and limits

- Beam and strip loops are allocation-free after construction; state is kept in typed arrays.
- Aero forces are refreshed every 6 substeps (144 Hz) and held between refreshes.
- Ground contact uses a heightfield; cliffs and overhangs are not represented.
- Material update is once per frame; sub-frame fracture growth is not modelled.
- No explicit thermal, aeroelastic flutter, buckling mode or composite ply failure model is present.
  Compression factors approximate local buckling.
- Fatigue is stress-reversal based and does not model mean-stress effects or variable-amplitude
  spectra beyond the half-cycle rule above.
