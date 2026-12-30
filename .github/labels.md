# Label taxonomy

This file is the source of truth for repository labels. The 14 project labels
below are applied to `rasperrypy/FLEXION`. GitHub's default labels outside this
taxonomy (`accessibility`, `duplicate`, `invalid`, `question`, `wontfix`) remain
for general triage. Keep the list small; add a label only when it helps route
real work.

| Label                  | Color    | Description                                                          |
| ---------------------- | -------- | -------------------------------------------------------------------- |
| `physics`              | `5319E7` | Soft-body solver, integration, and simulation behaviour.             |
| `aerodynamics`         | `0E8A16` | Lifting-line model, stall/separation, propeller, atmosphere.         |
| `structural-mechanics` | `0052CC` | Beams, materials, plasticity, fatigue, fracture, gear loads.         |
| `rendering`            | `F9D0C4` | 3D rendering and visual debugging (future interface work).           |
| `performance`          | `FBCA04` | Frame cost, solver speed, memory, CI runtime.                        |
| `bug`                  | `D73A4A` | Something behaves incorrectly against the documented design.         |
| `enhancement`          | `A2EEEF` | New capability or improvement.                                       |
| `documentation`        | `0075CA` | README, technical docs, diagrams, contribution guides.               |
| `research`             | `BFD4F2` | Reference gathering, model comparison, background design notes.      |
| `experimental`         | `E99695` | Unstable or incomplete work that is not ready to rely on.            |
| `needs-validation`     | `FEF2C0` | Reported result needs independent reproduction or measured evidence. |
| `ci`                   | `C2E0C6` | GitHub Actions, checks, build and release automation.                |
| `good first issue`     | `7057FF` | Small, well-scoped task with clear acceptance criteria.              |
| `help wanted`          | `008672` | Maintainers welcome outside help or specialist review.               |

## Usage rules

- A bug report about simulation output usually gets `bug` + `needs-validation`
  plus its domain label (`physics`, `aerodynamics`, or `structural-mechanics`).
- Do not close a `needs-validation` issue until someone reproduces it or records
  why it cannot be reproduced.
- Use `experimental` for code or docs that are explicitly not stable. Do not use
  it as a replacement for `needs-validation`.
- Remove labels when they stop being true.
