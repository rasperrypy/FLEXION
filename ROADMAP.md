# FLEXION Roadmap

This roadmap records the real state of the project. Items are marked as **Done**, **In progress**,
**Planned** or **Research**. Planned work is not a promise or a release date. Only items under
**Done** are present in the repository.

## Status legend

| Status          | Meaning                                                              |
| --------------- | -------------------------------------------------------------------- |
| **Done**        | Implemented in the repository and covered by the validation harness. |
| **In progress** | Partly implemented or awaiting final repository verification.        |
| **Planned**     | Designed but not started. No code exists yet.                        |
| **Research**    | Open question; no implementation decision has been made.             |

## Physics core preview — v0.1.0

### Done

- **XPBD soft-body solver.** Node/beam lattice, 24 substeps and 8 iterations per 1/60 s frame,
  typed-array hot loop, configurable ground sampling.
- **Material behaviour.** Elastic range, compressive buckling, plastic return mapping with
  permanent rest-length change, damage softening, half-cycle fatigue and fracture.
- **Aerodynamics.** Nonlinear lifting-line over 38 strips with trailing-leg wakes, mutual
  interference, smooth section stall blend, fuselage drag and ground effect.
- **Propulsion.** Blade-element three-blade propeller with constant-speed pitch governor,
  engine torque limits, slipstream and torque reaction.
- **Atmosphere.** ISA density, seeded turbulence, gust fronts and terrain-relative wind shear.
- **Ground handling.** Heightfield contact, normal-load tyre friction, main-wheel braking,
  nose-wheel steering and a three-point gear stance.
- **Scenarios.** Runway takeoff, cruise, stall recovery, crosswind approach, wing load rig and
  crash impact, all headless.
- **Stall validation.** The scenario starts stalled with the stall flag and severity active, then
  recovers with forward stick and power; section lift peaks and falls smoothly with rising drag.
- **Crosswind validation.** Zero-sideslip crab at load, no wind leak between scenarios, assisted
  approach, touchdown and rollout on the runway.
- **Instrumentation.** Telemetry, alerts, log and FX events for a future view layer.
- **Regression coverage.** 6 test files with 17 tests plus a CI smoke check covering all six
  scenarios.
- **Repository infrastructure.** Documentation, CI workflows, issue forms, visual identity and
  release automation.

### In progress

- **Release verification.** First push and tag `v0.1.0` are complete. The CI, CodeQL and Release
  workflow runs are queued by a GitHub Actions incident (standard runner start delays); confirm the
  runs and the uploaded release assets when the queue clears.

## Next — v0.2: real-time rendering and flight interface

All items below are **Planned**. None of them exists in the current source tree.

- Three.js scene with terrain, runway, sea, sky and lighting.
- Live mesh generation from lattice nodes, beams and aerodynamic strips.
- Stress, plasticity, fatigue and break visualization; debug overlays for loads and wake.
- Chase, orbit, cockpit and fly-by cameras with smooth transitions.
- Interactive flight interface: primary flight display, engine and structural instruments,
  scenario selection, weather controls, assist and trim controls.
- Effect hooks for touchdown, impact, smoke and structural failure events.
- Browser production build and preview smoke check in CI.

## Later — v0.3: aircraft systems and content

All items below are **Planned** unless noted.

- Additional aircraft definitions built from the same lattice and strip builder.
- Damage-dependent handling checks and emergency scenarios.
- Sound design driven by engine, airflow and structural events.
- Flight recording and telemetry export.
- Performance profiling tools and adaptive solver quality settings.
- Accessibility and input-device support for the interface.

## Research

These questions are open. They are listed to show direction, not committed features.

- Dynamic stall and hysteresis beyond the quasi-steady section blend.
- Asymmetric stall onset and wing-drop behaviour from turbulence or small perturbations.
- Aeroelastic flutter limits and damping validation at high speed.
- Wake roll-up beyond fixed trailing legs.
- Compressibility effects at higher Mach numbers.
- Deterministic replay across platforms and browser engines.

## Non-goals for v0.1.0

- No 3D user interface, web page or interactive editor.
- No claims of certification-level flight dynamics or structural certification.
- No published benchmark numbers beyond the local measurements documented in
  `docs/performance.md`.
