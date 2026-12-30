# FLEXION agent swarm

FLEXION is developed with a coordinated multi-agent workflow. The goal is simple:
specialists investigate independently, implement inside clear ownership boundaries,
and an independent reviewer checks the result before work is treated as done.
This is a working method, not a claim that every future change must use the same
number of agents.

## Roles

| Role                            | Responsibility                                                                                                                     |
| ------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------- |
| Physics Lead                    | Owns the overall physics plan, resolves design conflicts, integrates contributions, and writes the final technical report.         |
| Aerodynamics Specialist         | Investigates lift, drag, stall, separation, wake, propeller, and atmosphere behaviour.                                             |
| Crosswind Specialist            | Investigates wind conventions, initial conditions, relative airflow, sideslip, lateral-directional stability, and ground handling. |
| Structural Physics Specialist   | Investigates solver stability, load paths, materials, plasticity, fatigue, fracture, gear contact, and impact response.            |
| Testing & Validation Specialist | Reproduces failures independently, proposes measurable regression tests, and reports discrepancies without weakening assertions.   |
| Repository Architect            | Owns repository layout, community templates, labels, and project conventions.                                                      |
| Documentation Engineer          | Owns README, technical documentation, installation guides, and diagrams.                                                           |
| Git & Release Engineer          | Owns branching, commit hygiene, version tags, changelog, roadmap, and release notes.                                               |
| CI/CD Engineer                  | Owns GitHub Actions workflows, caching, build/test automation, and release artifacts.                                              |
| Visual Identity Designer        | Owns logo, banner, and diagram presentation.                                                                                       |
| Security Engineer               | Audits secrets, permissions, dependencies, ignore rules, and repository hygiene.                                                   |
| Independent Reviewer            | Audits deliverables and verifies that documentation and CI match the implementation.                                               |

## Working cycle

```mermaid
flowchart LR
    A[Phase 1: read-only investigation] --> B[Findings and proposed fixes]
    B --> C[Phase 2: scoped implementation]
    C --> D[Phase 3: independent validation]
    D --> E[Repository maintenance]
    E --> F[Independent review]
    F -->|significant gaps| C
    F -->|accepted| G[Report results]
```

1. **Phase 1: investigation.** Specialists read the code and run existing
   scenarios before editing anything. Temporary diagnostic scripts stay outside
   version control or are removed before publishing, and agents report numbers,
   not opinions. Curated runners live in `scripts/`; permanent tests live in
   `src/tests/`.
2. **Fix design.** The lead collects findings, separates root causes from tuning
   issues, and assigns one owner per file.
3. **Phase 2: implementation.** Each owner edits only the files assigned to it.
   Shared files are edited serially. If a fix needs another owner's file, the
   owner reports the required change instead of editing across boundaries.
4. **Phase 3: validation.** The testing specialist and the lead rerun affected
   scenarios and tests. Claims are backed by commands and measurements. If a
   check fails, the cause is fixed; assertions are not weakened.
5. **Repository maintenance.** Update docs, changelog, roadmap, run typecheck,
   tests and build checks, then commit and push the validated state.
6. **Independent review.** A separate reviewer checks structure, documentation
   accuracy, CI, git state, and hygiene. The lead fixes worthwhile findings and
   checks them again.

## Ownership rules in practice

- Temporary diagnostic scripts are cheap, but they are removed before publishing
  and do not replace production tests.
- Production tests live in `src/tests/` and assert measured physical behaviour.
- Documentation never describes planned features as existing. The 3D interface
  is currently future work; only the TypeScript physics core and headless tools
  exist.
- The lead is responsible for the final integration, even when most of the code
  came from specialists.
- No agent commits, pushes, tags, or opens pull requests unless the lead
  assigns that step.

## Why this method

The physics is coupled: lift changes trim, trim changes loads, loads change
deformation, and deformation changes lift again. Parallel specialists find
problems faster, but parallel edits to a shared solver create conflicts. Clear
file ownership plus independent validation keeps the speed advantage without
letting unverified changes into the main branch.
