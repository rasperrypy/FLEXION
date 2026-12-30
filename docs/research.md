# FLEXION (formerly AeroFlex) — Research and Technical Design

> **Historical document — superseded.** This is the pre-implementation research record. It uses the
> early working name AeroFlex and early design constants (for example 8 substeps and 2 constraint
> iterations). Current architecture and constants are in [architecture.md](architecture.md),
> [physics.md](physics.md) and [aerodynamics.md](aerodynamics.md).
>
> Status: written before implementation. This document records what the references actually say, what we observed in NASA test photography, the resulting engineering decisions, and the implementation roadmap.

## 1. Reference Findings

### 1.1 BeamNG.drive — node–beam soft bodies

Source inspected: <https://beamng.com/game/about/physics/>

The official physics page describes vehicles as **node–beam skeletons**:

- Nodes are point masses that move freely. Beams are massless distance constraints between two nodes.
- A beam transmits axial force only. It has no bending resistance of its own. Rigidity emerges from geometry: a square without a diagonal is a mechanism; with cross-bracing it becomes a stiff structure.
- Beam spring, damping, deformation and strength values are data. Beams can deform permanently and can break.
- The page explicitly separates **rigid-body simulation** from BeamNG's **deformable** node–beam approach.

Lessons adopted:

- Build the airframe as a triangulated 3D truss with closed box sections. Bending and torsion come from the lattice, not from scripted wing rotation.
- Treat rest lengths as mutable state. Elastic strain changes length; plastic flow changes the rest length; fracture removes the beam.
- Store structural damage per beam and derive component-level health from the remaining load path.

Limit: the page is conceptual. It does not publish solver internals. AeroFlex uses a different constraint formulation (XPBD) and its own aircraft-specific material model.

### 1.2 Rigs of Rods — inspected source

Sources inspected (master branch):

- `source/main/physics/SimConstants.h` — `#define PHYSICS_DT 0.0005f` (2 kHz physics step).
- `source/main/physics/SimData.h` — `node_t` and `beam_t`: rest length `L`, reference length `refL`, stiffness `k`, damping `d`, `maxposstress`, `maxnegstress`, `strength`, `stress`, `plastic_coef`, broken flags.
- `source/main/physics/ActorForcesEuler.cpp` — `CalcBeams()`, `CalcAircraftForces()`, `CalcFuseDrag()`.
- `source/main/physics/air/Airfoil.cpp` — reads X-Plane `.afl` tables (`alpha`, `cl`, `cd`, `cm`) and offsets drag/moment with control deflection.
- `source/main/physics/flex/FlexAirfoil.cpp` — eight-node lifting panels, local angle of attack, lift/drag/induced drag, force split between leading and trailing nodes.
- `source/main/physics/air/TurboProp.cpp` — five radial blade elements per blade, local inflow angle, lift, drag, thrust, torque and momentum-based propwash.

Key mechanics found in `CalcBeams()`:

```
difftoBeamL = |p1 - p2| - L
v           = (v1 - v2) · normalize(p1 - p2)
slen        = -k * difftoBeamL - d * v
```

- If `slen` exceeds the tensile or compressive yield stress, Rigs of Rods **ratchets `L`** toward the current length. The amount relaxed depends on `plastic_coef`. After an overload, unloading leaves a new, longer or shorter rest length: permanent deformation.
- Tensile overload also reduces `strength`; compressive deformation keeps strength for stability.
- If stress exceeds `strength`, the beam is marked broken. Detacher groups remove whole groups of beams together.
- Beam force is accumulated on nodes as equal and opposite forces (explicit force integration at 2 kHz).
- `FlexAirfoil::updateForces()` builds local chord and span vectors from deformed nodes, computes local angle of attack, applies lift along `span × wind`, drag along the wind, and splits the resultant 75/25 between front and rear node sets. Propwash is subtracted from local wind.

Lessons adopted:

- **X-Plane-style tables are not enough** for a deforming aircraft. Aero must read its geometry from the deforming structure every step. AeroFlex does this with strip frames built from the live structural nodes.
- RoR's **rest-length ratchet** is the right conceptual model for plasticity. AeroFlex replaces the heuristic with a small-strain return-mapping update and explicit yield, hardening, damage, fatigue and ultimate-stress fields.
- **Break-group safety**: never let a colliding node lose all support instantly in a single pass; AeroFlex removes one beam at a time and lets load redistribute.
- RoR's 2 kHz explicit loop is expensive. AeroFlex instead uses XPBD with 8 small substeps per 60 Hz frame. XPBD handles stiff members with compliance and is far less sensitive to the highest stiffness.

### 1.3 X-Plane — blade-element flight model

Source inspected: <https://www.x-plane.com/desktop/how-x-plane-works/>

X-Plane breaks wings, stabilizers and propellers into a finite number of elements at startup. Every cycle it:

1. Computes each element's local velocity including downwash, propwash and induced effects.
2. Applies finite-wing corrections (lift-slope reduction, `CLmax` reduction, induced drag, aspect-ratio effects) and compressibility correction.
3. Computes dynamic pressure and builds lift and drag element by element.
4. Integrates forces and repeats at least 15 times per frame.

AeroFlex adopts the **geometry-driven element** approach and the **local velocity sampling**, but integrates forces directly into the soft-body nodes. AeroFlex adds a nonlinear lifting-line coupling so induced velocity is solved from the deformed strip geometry rather than applied as a single global factor.

### 1.4 Flyout

Source inspected: <https://store.steampowered.com/app/777390/>

Flyout's public description emphasizes free-form fuselage and wing editors, configurable piston/turbine/electric engines and propellers, configurable landing gear, an earth-sized procedural planet, weather and realistic physics. It is a design sandbox first; no formula-level solver documentation is published.

Lessons adopted:

- Keep the aircraft **data-driven**: stations, nodes, beams, strips, control surfaces, gear and mass are declared in one builder so the structure can be tuned and validated.
- Expose scenario presets and environment controls (wind, gust, turbulence) so users can reproduce flights.
- Allow control surfaces and landing gear to be structural, not decorative.

### 1.5 Besiege

Closed-source; only public product information is available. Its machines use rigid blocks with joints. Destruction is discrete: joints/blocks fail as units, with little continuous plasticity.

Lesson: rigid-jointed machines are robust for mechanisms but cannot crumple progressively. AeroFlex uses soft members for the airframe and treats landing gear and control-surface actuators as stiff sub-mechanisms attached to the soft lattice. Control surfaces are driven around a hinge line and stop working when their supporting bay loses integrity.

## 2. NASA and Structural Test Research

### 2.1 NASA Armstrong F/A-18E loads calibration

Source inspected: <https://www.nasa.gov/centers-and-facilities/armstrong/nasa-armstrong-completes-f-a-18e-tests/>

Findings:

- NASA Armstrong's Flight Loads Laboratory calibrated strain gauges against known applied loads on an F/A-18E, in three phases: horizontal tails (Oct 2021), wings (ended Mar 2022), vertical tails (three days).
- The test articles are supported by blue steel rigs while distributed hydraulic actuators load the wings. The aircraft is not flown; load frames sit under the wing panels and at the tail.
- The purpose is to derive real-time flight-load equations that can be compared with design limits, not to destroy the aircraft. NASA's stated goal is to return customer hardware undamaged unless the test objective is failure.
- **Photographs viewed** (`afrc2022-0025-122large.jpg`, `-124large.jpg`, `-003large.jpg`): a grey Super Hornet with wings stripped of paint/fairings, covered in white strain-gauge wiring and black-and-white circular targets; blue A-frame supports under the wings; yellow/grey hydraulic actuators pushing vertically under the wing box; a rear view from behind the tail shows the horizontal stabilizers supported by tall electrical-mechanical loading frames. The top view shows the dense instrumentation and the wing boxes sitting on pedestals. This directly motivated AeroFlex's "Wing Load Rig" scenario: supported fuselage, distributed upward wing loads, live tip deflection, stress heat map and a load ramp to 100–150% design load.

### 2.2 X-57 Maxwell flutter and correlation (NASA NTRS 20240009430)

Source inspected: <https://ntrs.nasa.gov/api/citations/20240009430/downloads/2024_Bhamidipati_ppt.pdf> (Bhamidipati et al., 2024 AIAA AVIATION Forum).

Findings:

- X-57 Mod II/III/IV are modified Tecnam P2006T airframes. Mod II maximum takeoff mass is 2,712 lb; Mod IV projected about 3,200 lb. Mod II carries about 800 lb of batteries and 72 kW electric motors; Mod III moves motors to the wingtips.
- A **beam-only FEM** for the Mod II aircraft failed correlation with Ground Vibration Test (GVT) data. Deficiencies included wing/fuselage interface and stabilator modelling. The team moved to shell-element fuselage/wing models plus detailed interfaces.
- GVT used bungee soft support with >6× separation between rigid-body and elastic modes and 324 accelerometer channels. Closely spaced modes existed around 14–20 Hz (wing fore-aft, tail porpoising, stabilator rotation).
- The Mod III wing static loads test applied normal shear, bending and torsion to **120% Design Limit Load (DLL)**; control surfaces had to move freely at **100% DLL**.
- Flutter predictions depended on structural damping assumptions; at Mach 0.5 both flutter mechanisms crossed the 2% damping boundary. Mode interactions between wing and empennage dominated.

Lessons adopted:

- Pure beam lattices are efficient for bending and torsion but under-represent stiff joints and thin skins. AeroFlex uses a **hybrid lattice**: stiff axial spar caps, softer triangulated skin/shear members, high-strength root joint beams, and explicit local frames for skins. Joints have distinct material properties and higher strength.
- Test measurable outputs: wing-tip deflection as percent of span, max stress ratio, broken-member count, and free control-surface deflection at 100% load.
- Provide a static load rig that ramps to 120–150% of design load, not just flight loads.
- Closely spaced structural/acoustic modes are hard to capture with a coarse real-time lattice, so AeroFlex exposes structural damping and visualizes beam stress instead of claiming certified flutter prediction.

### 2.3 NACA TN 786 — stainless-steel wing panel by hydrostatic loading (1940)

Source inspected: <https://ntrs.nasa.gov/api/citations/19930081585/downloads/19930081585.pdf> (Upson, NACA TN 786).

Findings:

- A spot-welded stainless-steel wing panel was tested with water pressure so that the loading approximated aerodynamic pressure distribution. The report notes test pressures chosen to model flight; water pressure of about 0.026 psi per inch of head is discussed, and test conditions were tabulated by load, skin pressure, tip deflection, twist and internal stress.
- Design intent: pre-tensioned skin carries part of the load; internal pressure stiffens the panel. Buckling of thin skin occurs before material failure, and the report separates skin buckling from ultimate failure.
- Table IV reports 30–140+ lb loads, roughly 2.1–3.3 in tip deflection, and measured skin stresses around 79–134 psi; tests track deflection, twist and internal stress, not just failure.

Lessons adopted:

- Thin skins **buckle** under compression before breaking. AeroFlex gives skin/diagonal members a lower compressive yield stress than tensile strength, and visualizes compression separately from tension.
- Surface loads should be distributed across the structure, not applied to a single node. AeroFlex distributes each strip force across front and rear spar nodes at two span stations using weights that preserve the quarter-chord centroid.
- Report deflection, twist and stress alongside failure, as the 1940 tests did.

### 2.4 Additional engineering references

- Thin-airfoil flap effectiveness: `θ = acos(2f - 1)`, `τ = 1 - θ/π + sin(θ)/π` (Abbott & von Doenhoff). For `f = 0.28` hinge chord, `τ ≈ 0.59`.
- Induced drag / finite wings: `C_Di = C_L² / (π A e)`; lifting-line theory gives downwash from bound and trailing vorticity (Prandtl).
- XPBD: Macklin, Müller, Chentanez, *XPBD: Position-Based Simulation of Compliant Constrained Dynamics* (2016). Compliance `α = 1/k`; with `α̃ = α/Δt²`, `Δλ = (-C - α̃ λ) / (Σ w_i |∇C|² + α̃)`.
- Plasticity: 1D return mapping with linear hardening `H`: `Δγ = (|σ_tr| - (σ_y + Hκ)) / (E + H)`; evolve rest length so the remaining elastic strain matches the returned stress. Conceptually from Simo & Hughes, *Computational Inelasticity*.
- Buckling: `σ_cr ∝ E (t/b)²`; compression strength reduced for thin shear/skin members.

## 3. Observed Failure Phenomena and Visual Target

From the NASA photographs and the engineering references, the visual target is not "bending wings as decoration". It is:

- **Cantilever flex**: wingtip rises under positive G, most curvature near the root; aileron effectiveness changes.
- **Torsion**: swept/tapered wings twist under load; stress concentrates in shear diagonals and root carry-through beams.
- **Crash crumple**: localized plastic hinges where beams yield first; riveted skin/shear beams snap; disconnected clusters (wingtip, gear leg, tail) fall free.
- **Buckles / slack skin**: compression members and skins show high compression but may survive if thin; visual stress map separates compression (cool/violet) and tension (warm).
- **Test rig look**: steel load frames, hydraulic actuators, black/yellow hazard markings, white strain-gauge graphics on a stripped panel.
- **Flight look**: clean carbon/navy livery over a procedural coastal test range, realistic sky/haze, cloud shadows, moving ocean, runway markings, trees and hangars.

## 4. Proposed Architecture

### 4.1 Core: aircraft-specific XPBD node–beam lattice

- **Nodes**: mass, position, previous position, velocity, inverse mass, collision radius, aero/force accumulators, component ID, pinned flag.
- **Beams**: two nodes, rest length, original rest length, axial stiffness `EA/L`, material `E`, yield strength, ultimate strength, hardening modulus, failure strain, ductile damage, fatigue damage, plastic strain, cycle tracking, segment key, broken flag.
- **Materials**: `spar` (carbon, stiff, strong), `skin` (thin composite, weaker in compression), `rib` (medium), `frame` (aluminium fuselage), `stringer` (aluminium), `joint` (steel, very strong), `gear` (spring steel). Values are tuned and validated in tests.
- **Time stepping**: 60 Hz frame, 8 substeps (`Δt = 1/480 s`), 2 constraint iterations. Aero solve at 240 Hz with forces held between aero updates.
- **XPBD step**:
  1. Add cached aero/prop/actuator/gravity forces, semi-implicit Euler predict.
  2. Distance constraints with `α = L₀/(EA)`.
  3. Ground/runway contact projection (plus post-solve friction/restitution velocity pass); wheel nodes roll, belly nodes scrape.
  4. Recover velocities; apply axial structural damping impulse.
  5. Constitutive update: trial elastic stress, return mapping, rest-length evolution, damage/fatigue, break test.
- **Elastic vs plastic vs failure**:
  - Elastic: `|σ| < σ_y`; rest length unchanged; unload restores original length.
  - Plastic: `|σ| > σ_y`; plastic strain and damage grow; rest length moves so the residual elastic strain corresponds to the returned stress. Unload leaves permanent set.
  - Failure: `|σ| > σ_ult (1 - D)` or accumulated plastic strain exceeds ductile limit; beam removed. Load redistributes through remaining lattice. Topology is not duplicated; detached clusters become free debris automatically.
  - Fatigue: cycle-counting between stress sign reversals. Each full cycle adds `k_f (Δσ/σ_ult)^m` damage when above the endurance limit; damage lowers stiffness and strength.
- **Collision**: sphere-vs-heightfield/runway, one-sided; contact projection inside solver, impact speed recorded for crash events and particles.
- **Bending**: no rotational springs. Bending stiffness comes from closed 6-node wing rings (top/bottom spar caps), longitudinal spars, perimeter ribs, and diagonal shear webs.

### 4.2 Aerodynamics: nonlinear lifting-line over deformed strips

- **Stations and frames**: every lifting surface (wing, horizontal tail, vertical fin) stores station frames live from nodes: LE, chord vector, thickness vector, span vector. Skins and aero strips read the same frames.
- **Strips**: wing 24, horizontal tail 8, vertical fin 6. Each strip has bound-vortex endpoints at quarter chord, a control point, chord, width, area, control gain, bay segment key and node attachment weights.
- **Local flow**: ambient wind + turbulence + prop slipstream − local structural velocity. Geometry, dihedral, twist, bend and breakage affect local angle of attack directly.
- **Nonlinear lifting line**:
  - For each strip, section model gives `C_l(α_eff)` with smooth stall blend from attached slope to flat-plate separated flow, and `C_d(α_eff)`.
  - Downwash matrix `A_ij` is built from finite vortex segments (bound + semi-infinite trailing horseshoe legs) at the control points; wake direction follows local flow.
  - Iterate `Γ_i ← (1−ω)Γ_i + ω · ½ V_perp c_i C_l(α_eff)` with under-relaxation, 5–8 iterations.
  - Section force `F = ρ Γ (W_eff × s) Δy`; profile and separated drag added along local wind. Induced drag emerges from the tilted effective velocity.
  - Ground effect scales downwash close to the runway.
- **Controls**: actual surface deflections with actuator rate limits. Aileron/elevator/rudder/flap strips shift effective incidence by `τ δ`. Surfaces lose effect when their bay integrity collapses. Flaps shift incidence and raise effective `CLmax`.
- **Fuselage**: axial skin-friction/form drag and crossflow drag from live fuselage frame.
- **Propeller**: three blades × six radial blade elements; local inflow angle from airspeed and rotation; lift/drag → thrust and absorbed torque. Engine power, RPM dynamics and torque reaction; momentum-theory slipstream added to downstream strips. Engine can be stopped or windmill.
- **Atmosphere**: ISA density/pressure/temperature up to 11 km; base wind vector; Ornstein–Uhlenbeck gust components with correlation times; weather presets; vertical shear near ground.

### 4.3 Structure of the AF-01 "Kestrel"

- Single-engine, low-wing, carbon/aluminium soft-body aircraft, about 7.8 m long, 10.8 m span, ~1,060 kg.
- **Fuselage**: 10 octagonal rings + nose, longitudinal stringers, ring frames, diagonal bracing; ~81 nodes.
- **Wings**: 7 stations per side, 6-node rings, 3 spars (front/upper, rear/upper, lower) and shear webs; strong root joints to fuselage and carry-through beams.
- **Tail**: horizontal stabilizer (3 stations/side, 4-node box) and swept vertical fin (4 stations, 4-node box) attached to aft fuselage.
- **Control surfaces**: left/right ailerons, left/right flaps, elevators, rudder. Meshes hinge around live structural hinge lines; deflections driven by rate-limited actuators; support integrity required.
- **Landing gear**: tricycle gear with three wheel nodes connected by spring-steel strut beams to fuselage mounts; rolling contact, lateral grip, brakes; struts can bend/break on hard landings.
- **Engine/prop**: nose-mounted flat-six equivalent, 3-blade constant-speed propeller; hub forces and torque reaction applied to nose structure.

### 4.4 Rendering and deformation visualization

- Three.js/WebGL2, procedurally generated textures/meshes, no external art assets.
- Deforming geometry is rebuilt every frame from live station frames:
  - Fuselage: lofted rings, per-segment meshes that can hide when a ring bay loses integrity; procedural livery texture, clearcoat.
  - Wings/tail/fin: NACA-style section loft up to the hinge line, bay-segmented so torn bays open; wrapped procedural livery; moving control surfaces.
  - Wheel struts and hubs follow gear nodes; propeller follows RPM.
- PBR materials + physical sky + PMREM environment + sun shadows + ACES tonemapping + restrained bloom.
- Environment: analytic terrain matching the physics heightfield, coastal ocean shader, runway with markings, hangars/tower, instanced conifers, cloud sprites, fog/haze. Separate load-rig set with steel frames and actuators.
- Visualization modes:
  - **Livery**: clean PBR paint and carbon.
  - **Stress**: per-vertex stress ratio from incident beams, tension warm / compression violet, broken edges dark.
  - **Strain**: deformation magnitude from original shape.
  - **Fatigue**: remaining fatigue life.
  - **Structure**: wireframe beam lattice colored by stress, node points, deforming skin hidden or ghosted.
- Debug overlays: beams (color by stress/utilization), nodes, aero strips with lift vectors, resultant force vectors, lift distribution bars, load-rig actuators.
- Effects: wingtip vapor ribbons at high load, dust/smoke and sparks on impacts/breaks, camera shake from buffet/G/turbulence, motion-blur prop disc.

### 4.5 UI / UX

- Visual direction: modern aerospace test instrumentation. Near-black translucent glass, warm off-white type, "signal orange" accent, teal/cyan telemetry; Space Grotesk + JetBrains Mono bundled locally.
- Layout:
  - Top bar: AeroFlex mark, scenario chips, view mode selector, camera selector.
  - Left: flight instrument card (canvas attitude indicator, airspeed, altitude, vertical speed, AOA, G, throttle/RPM).
  - Right: airframe monitor (integrity ring, component bars, load envelope, stress/fatigue, broken count) with tabs for Airframe / Atmosphere / Load Rig.
  - Bottom: flight control strip (pitch/roll/yaw deflection, flap/throttle, engine, pause, reset) + compact key legend.
  - Center alerts: stall, overspeed, high G, structural failure, crash, weight-on-wheels, load test pass/fail.
- Scenarios: Runway, Cruise, Stall Recovery, Crosswind Landing, Wing Load Rig, Crash Test.
- Keyboard: Up/Down pitch, Left/Right roll, A/D yaw, W/S throttle, E engine, F flaps, B wheel brake, P pause, R reset, C cycle camera, 1–5 view mode, H help. On-screen buttons for engine, pause, reset and camera. Controls remain usable without keyboard for view mode/weather/scenario/rig load.

### 4.6 Performance strategy

- Single fixed-step simulation thread; no per-frame allocations in hot loops (preallocated arrays/vectors, plain numbers where practical).
- Lattice: ~320 nodes, ~2,500 beams → 20k constraint projections/frame; well within budget in JS.
- Aero: ~38 strips, O(n²) downwash build + ~6 iterations at 240 Hz; lightweight.
- Render geometry: rebuild position/normal buffers in place, no geometry reallocation; bay meshes small; texture/material switching for modes.
- Terrain: single static mesh from the same analytic height function; ocean shader; instanced trees; cloud sprites; pixel ratio capped at 2; adaptive quality via settings (shadow resolution/quality).
- Cache beam segment statistics for O(1) bay integrity queries.

### 4.7 Validation plan

Automated tests (Vitest, headless Node):
1. XPBD single beam elastic: static extension matches `F = k Δx` within tolerance; returns to rest when unloaded.
2. Plastic set: overload beyond yield, unload, verify permanent rest-length change; verify elastic loading below yield leaves no set.
3. Failure: ultimate stress causes break; duplicate parallel beams retain load path; broken segments decrement integrity.
4. Fatigue: cyclic loading above endurance limit increases damage and weakens yield; cycles below limit do not.
5. Compression asymmetry: thin skin member yields earlier in compression.
6. Nonlinear aero: zero alpha symmetric, linear region slope positive, stall limits circulation and increases drag, control deflection changes lift in the expected direction, downwash reduces lift vs isolated strip.
7. Full AF-01: level flight trim check (with a simple stabilizer/trim search), no NaN, reasonable sink/climb, symmetric wings at symmetric input, full aileron roll right rolls right (positive X rotation from +Z wing down? check convention), elevator pulls nose up, rudder yaws right, throttle increases speed.
8. Load rig: symmetric wing loads raise wingtips; ramp to design limit stays elastic; ramp past ultimate produces broken beams and permanent set.
9. Crash test: downward impact at 25 m/s produces beam breaks, permanent deformation, and no NaN.
10. Performance micro-benchmark: 10 seconds of simulated flight (600 steps) in under a few seconds.

In-app validation:
- Load Rig tab shows live G-equivalent, tip deflection in cm and % span, max stress utilization, pass/fail at 100%, 120%, 150% DLL.
- Flight readouts and diagnostics panel show step time (ms), beam count, broken count, constraint residual, FPS.

## 5. Implementation Roadmap

1. **Scaffold**: Vite + TypeScript + Three.js, fonts, CSS tokens, Vitest.
2. **Core physics**: materials, soft-body lattice, XPBD solver, plasticity/fatigue/fracture, heightfield contact, tests.
3. **Aerodynamics**: ISA/turbulence, nonlinear lifting line strips, control surfaces, fuselage drag, blade-element prop, ground effect.
4. **AF-01 builder**: lattice, control surfaces, gear, weights, attachment weights, segment stats.
5. **Flight simulator orchestration**: fixed-step loop, controls/actuators, engine, gear/brakes, telemetry, events, scenarios, load rig.
6. **Validation and tuning**: automated tests, headless flight trim, load-rig and crash experiments, performance measurements.
7. **Rendering world**: sky/env/shadows/bloom, terrain/ocean/runway/buildings/trees/clouds, load-rig set.
8. **Aircraft rendering**: live skins, livery textures, control surfaces, gear, prop, effects, debug modes.
9. **UI/UX**: HUD/PFD, panels, alerts, scenario switching, environment controls, accessibility/responsive layout.
10. **Final validation**: build, tests, browser run, visual review, performance check; audit and fix.

## 6. Known Limitations and Honest Claims

- The lattice is not a continuum finite-element model. Stiffness and failure depend on member sizing; results are qualitatively physical and quantitatively self-consistent, not certified against a real aircraft.
- The aerodynamic model is a nonlinear lifting-line strip method, not RANS/LES CFD. Compressibility is modeled with a simple Prandtl–Glauert-like correction; transonic and supersonic flow are out of scope.
- Fracture is member-level, not a tracked crack surface. Ductile damage softening precedes deletion.
- Structural modes above the lattice's resolution (roughly tens of Hz) are damped and not resolved. Flutter is deliberately made hard to trigger and is not validated.
- Web research tools were partly unavailable; direct page/source/PDF retrieval succeeded for the references listed above. Images from NASA were viewed, not embedded in the product.
