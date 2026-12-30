# Contributing to FLEXION

Thank you for your interest. FLEXION is a physics-first project, so contributions are judged on
physical correctness, clear evidence and maintainability, not only on whether the code runs.

## Ground rules

- Be respectful. See [CODE_OF_CONDUCT.md](CODE_OF_CONDUCT.md).
- Preserve existing work. Do not rewrite or discard another contributor's changes.
- Do not commit secrets, tokens, local paths, `node_modules`, build output or `.tmp-research`.
- Do not document planned features as if they exist. Mark them as planned or experimental.
- Do not weaken a test to make a change pass. Fix the cause or explain the failure.

## Development setup

Requirements: Node.js 20 or newer and npm.

```bash
npm install
npm run typecheck
npm test
npx tsx scripts/tune.ts cruise 5
```

Read [docs/architecture.md](docs/architecture.md) before changing the solver or the coupling between
the solver and aerodynamics.

## Workflow

1. Open an issue or start from an existing one. Use the issue templates for bugs, features, physics
   problems and performance problems.
2. Create a focused branch from `main`, for example `fix/stall-start` or `feat/panel-drag`.
3. Make small, logical commits. Use conventional prefixes: `feat:`, `fix:`, `docs:`, `test:`,
   `perf:`, `refactor:`, `chore:`. Say why in the body when the change is not obvious.
4. Run the checks that cover your change.
5. Open a pull request and complete the template: summary, motivation, technical changes, tests,
   performance impact, potential regressions and documentation updates.

## Checks

| Change                       | Minimum checks                                                                                                    |
| ---------------------------- | ----------------------------------------------------------------------------------------------------------------- |
| Docs or templates only       | Proofread links and code references.                                                                              |
| TypeScript code              | `npm run typecheck`, `npm test`                                                                                   |
| Solver, materials, contacts  | `npm run typecheck`, `npm test`, `npm run ci:smoke`, plus `scripts/tune.ts` runs for the affected scenarios       |
| Aerodynamics or propeller    | `npm run typecheck`, `npm test`, plus lift/drag or scenario evidence from `npm run ci:smoke` or `scripts/tune.ts` |
| Scenario, assist or controls | `npm run typecheck`, `npm test`, and before/after tables from `scripts/tune.ts`                                   |
| Performance                  | `npm run bench` before and after, with the machine and Node version noted                                         |

For physics changes, include the measured quantities in the pull request: lift coefficient versus
angle of attack, stress or plastic strain, altitude or heading over time, broken beam count, or
whatever the change affects. Screenshots are not evidence for physics.

## Physics-specific guidance

- **No fake behaviour.** Deformation, plasticity and failure must come from the lattice and material
  update. Do not add scripted visual flex or scripted failure states.
- **Respect the sign conventions.** Coordinates are +X forward/east, +Y up, +Z right/south. Positive
  elevator pitches the nose down. Wind direction is the direction the air blows toward.
- **Keep the loop stable.** The solver runs 24 substeps with 8 iterations. Stiffness and damping
  changes affect the whole vehicle. Run the runway, cruise, rig and crash scenarios after solver
  changes.
- **Document limits.** If a model has no hysteresis, no asymmetric stall or no compressibility
  correction, say so in the docs.
- **Use typed arrays in hot paths.** Per-frame allocations in the solver and aerodynamic loops are
  treated as regressions.

## Documentation and iteration close-out

Every iteration that changes behaviour must leave the repository consistent:

1. Update the affected files in `docs/` and the README if user-facing capabilities change.
2. Add an entry under `[Unreleased]` in [CHANGELOG.md](CHANGELOG.md).
3. Update [ROADMAP.md](ROADMAP.md): completed, in progress and remaining work.
4. Remove temporary files and verify that no secrets or machine-specific paths remain.
5. Commit with a descriptive message and push the branch or `main` as appropriate.
6. Confirm the remote contains the commit and check the CI result.

Do not create empty commits or documentation-only commits for tiny edits unless the history stays
clearer that way.

## Releases

The project uses semantic versioning. Releases are created from `main` only after typecheck, tests
and required scenario checks pass. See [docs/build-and-release.md](docs/build-and-release.md).

## Questions

Open a discussion or an issue with the `documentation` or `research` label. For sensitive matters,
follow [SECURITY.md](SECURITY.md).
