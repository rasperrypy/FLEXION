# FLEXION technical documentation

These documents describe the software that exists in this repository today. Planned work is marked
as planned. For the project overview, start with the [README](../README.md).

| Document                                  | What it covers                                                                                                       |
| ----------------------------------------- | -------------------------------------------------------------------------------------------------------------------- |
| [Architecture](architecture.md)           | Source layout, coordinate system, frame loop, data flow and the contract for a future view layer.                    |
| [Physics engine](physics.md)              | Node/beam lattice, XPBD substeps, materials, plasticity, damage, fatigue, fracture, ground contact and the load rig. |
| [Aerodynamics](aerodynamics.md)           | Lifting-line solver, section model, smooth stall blend, controls, propeller and atmosphere.                          |
| [Simulation](simulation.md)               | Scenarios, flight assistance, public API, telemetry, alerts, log and event queues.                                   |
| [Testing](testing.md)                     | Test suite, headless scripts, regression strategy and known validation gaps.                                         |
| [Performance](performance.md)             | Measured solver cost, measurement method and current limits.                                                         |
| [Build and release](build-and-release.md) | Toolchain, scripts, CI checks, versioning and the iteration maintenance cycle.                                       |

## Current scope

Implemented: the soft-body physics core, its aerodynamic and propulsion models, ground contact,
scenarios, flight assistance, telemetry, regression tests, CI and curated headless tools. Version
`0.1.0` is the validated physics-core preview.

Not implemented: a browser page, 3D renderer, HUD, cameras, audio, visual effects, and interactive
input mapping. `vite.config.ts` exists, but there is no `index.html` entry and no `src/main.ts`.

Background research and the original design record are in [research.md](research.md). Some early
sections of that document describe pre-implementation assumptions; where documents disagree, the
source code and these technical docs take precedence.
