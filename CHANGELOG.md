# Changelog

All notable changes to FLEXION are documented in this file.

The format follows [Keep a Changelog 1.1.0](https://keepachangelog.com/en/1.1.0/).
Versioning follows [Semantic Versioning 2.0.0](https://semver.org/).

## [Unreleased]

### Planned

- Three.js real-time renderer, cameras and interactive flight interface (v0.2).

## [0.1.0] - 2026-12-30

First public **Physics Core Preview** of FLEXION. It contains the headless simulation core, its
regression suite and repository infrastructure. It does **not** contain a 3D renderer, web page or
user interface. The package manifest is aligned with this release as `flexion` `0.1.0` under MIT.

### Added

- **Soft-body structural core** (`src/physics/SoftBody.ts`): node/beam lattice solved with
  small-step XPBD (24 substeps, 8 iterations per 1/60 s frame), typed-array hot loop, ground contact
  and event output.
- **Material model** (`src/physics/materials.ts`): CFRP, aluminium and steel variants with elastic
  response, compressive buckling factors, plastic return mapping with linear hardening, damage
  softening, half-cycle fatigue and fracture.
- **Aerodynamics** (`src/physics/Aerodynamics.ts`): nonlinear lifting-line solver over 38 strips,
  trailing-leg horseshoe wakes with mutual interference, shared section model with smooth
  attached-to-flat-plate stall blend, fuselage drag, ground effect and blade-element propeller with
  constant-speed governor and slipstream.
- **Aircraft definition** (`src/physics/Aircraft.ts`): procedural AF-01 Kestrel lattice of 209 nodes
  and 927 beams, wing/tail/fin strips, control surfaces, three-point landing gear and propeller.
- **Atmosphere and world** (`src/physics/Atmosphere.ts`, `src/physics/World.ts`): ISA density,
  seeded Ornstein-Uhlenbeck turbulence, gust fronts, terrain-relative wind shear, runway, terrain
  and water sampling.
- **Simulation scenarios** (`src/physics/FlightSimulator.ts`): runway, cruise, stall recovery,
  crosswind approach, wing load rig and crash impact, with flight assist, landing-configuration
  approach hold, ground heading hold, telemetry, alerts, event log and FX events.
- **Regression suite** (`src/tests/`, 6 files, 17 tests): stall curve, wind conventions and scenario
  isolation, runway stance, cruise hold, stall onset and scripted recovery, crosswind approach and
  rollout, single-beam plastic deformation, crash response, load rig checkpoints and structural
  sanity.
- **Headless tools** (`scripts/`): scenario runner, scripted takeoff, solver benchmark, CI smoke
  check and physics library build configuration.
- **Repository infrastructure**: README, technical documentation in `docs/`, visual identity in
  `assets/`, contributing and security documents, code of conduct, issue forms, pull request
  template, labels, and GitHub Actions workflows for CI, release, CodeQL and dependency review.

### Fixed

- Lifting-line solver counted the bound-vortex term twice, which suppressed lift and pushed stall
  beyond the intended angle; the solver now uses trailing-leg induced velocity only, starts wakes at
  the 3/4-chord line, removes cross-fuselage root wake legs and applies spanwise mixing.
- Yield strength was clamped 25 times too high, which disabled plastic deformation; plastic flow and
  permanent rest-length change now trigger at the intended stress.
- Wheel friction was scaled by hub mass instead of contact load; ground contact now applies Coulomb
  friction using accumulated normal load, giving physical braking and parked grip.
- Wind state was not refreshed on scenario load and could leak between scenarios; telemetry now uses
  the local sampled wind and load-time air data matches step one.
- Crosswind scenario started with a mismatched crab and ground track, and level-flight assist
  defeated the approach with flaps extended; the scenario and landing-configuration assist were
  reworked.
- `telemetry.crashed` was never set after impact, and plastic/fatigue counts skipped broken members;
  telemetry reporting was corrected.
- Main landing gear attached to near-horizontal fuselage struts and could not carry vertical load;
  main gear now attaches to the wing spar with a drag brace and fuselage brace, and ballast was
  moved forward for a stable three-point stance.

### Removed

- Exploratory diagnostic scripts, research downloads and temporary artifacts were removed before
  the first public commit; curated validation tools remain in `scripts/`.

### Not included

- 3D renderer, web page, cameras, cockpit or HUD.
- Audio, interactive aircraft editor, multiplayer or telemetry export.
- Published performance benchmarks; `docs/performance.md` records local measurements and their
  method only.

[Unreleased]: ../../compare/v0.1.0...HEAD
[0.1.0]: ../../releases/tag/v0.1.0
