# Build, CI and release process

## Toolchain

- **Runtime:** Node.js 20 or newer; developed on Node 24.15.
- **Language:** TypeScript 5.9 in strict mode, ES2022 modules, bundler resolution.
- **Physics library dependency:** `three` is used for `Vector3` math in the simulation core.
- **Bundler:** Vite 8 is installed. `vite.config.ts` holds the Vitest include pattern; the physics
  library build uses `scripts/ci_vite.lib.config.ts`. There is no `index.html` entry yet, so the
  browser application has nothing to bundle until the 3D interface is added.
- **Tests:** Vitest 4, Node environment, `src/tests/**/*.test.ts`.
- **Headless scripts:** `tsx`.

## npm scripts

| Script                 | Command                                                             | Status                                                                         |
| ---------------------- | ------------------------------------------------------------------- | ------------------------------------------------------------------------------ |
| `npm run build`        | `tsc --noEmit && vite build --config scripts/ci_vite.lib.config.ts` | Working. Builds the physics ES library bundle in `dist-physics/`.              |
| `npm run typecheck`    | `tsc --noEmit`                                                      | Working.                                                                       |
| `npm run lint`         | `eslint src scripts`                                                | Working: ESLint 10 with TypeScript ESLint recommended rules.                   |
| `npm run format:check` | `prettier --check .`                                                | Working: checks TypeScript, Markdown, YAML and JSON formatting.                |
| `npm run format`       | `prettier --write .`                                                | Formats the repository (assets, lockfile and historical research are ignored). |
| `npm test`             | `vitest run`                                                        | Working: 6 files, 17 tests, about 80–120 s locally depending on machine load.  |
| `npm run test:watch`   | `vitest`                                                            | Working.                                                                       |
| `npm run ci:smoke`     | `tsx scripts/ci_smoke.ts`                                           | Working: coarse headless checks for all six scenarios (about 70–90 s locally). |
| `npm run bench`        | `tsx scripts/bench.ts`                                              | Working: solver timing.                                                        |

Use `npx tsx scripts/tune.ts <scenario> <seconds>` for diagnostics and `npx tsx scripts/takeoff.ts`
for a scripted takeoff. There are no `dev` or `preview` application scripts until the browser
interface exists.

## Continuous integration

Workflows live in `.github/workflows/` and run real checks:

- **`ci.yml`** (push and pull request to `main`, manual):
  - strict TypeScript typecheck;
  - ESLint and Prettier format check;
  - Vitest unit and regression tests on Node 20 and Node 22;
  - headless physics integration across runway, cruise, stall, crosswind, crash and rig;
  - physics library build, bundle existence check and artifact upload;
  - repository hygiene check for tracked generated/local files, `.env` variants, common secret
    patterns and machine-specific absolute paths.
- **`codeql.yml`**: CodeQL `security-extended` analysis for JavaScript/TypeScript on push, pull
  requests, a weekly schedule and manual dispatch.
- **`dependency-review.yml`**: blocks pull requests that add dependencies with high or critical
  advisories. This requires the repository Dependency Graph to be enabled.
- **`release.yml`** (tags `v*` and manual dispatch): validates typecheck, tests, smoke check and
  physics build, packages the physics bundle and a `git archive` source tarball, uploads workflow
  artifacts, and on version tags publishes a GitHub Release with those files. Tag names containing
  a hyphen are marked as prereleases.

If a check fails, inspect the workflow log and reproduce the command locally. Do not merge with a
known red check unless the failure is unrelated and documented in the pull request. When
`index.html` and the renderer land, add the web production build and a preview smoke check to CI.

## Versioning

The project uses semantic versioning (`MAJOR.MINOR.PATCH`):

- **PATCH:** documentation, tooling, small fixes, physics corrections that keep scenarios and API
  compatible.
- **MINOR:** new implemented features (for example the renderer, new scenarios, new aircraft).
- **MAJOR:** breaking API or data changes.

`package.json` is named `flexion`, version `0.1.0`, license MIT, and is not private. `0.1.0` is a
**Physics Core Preview**, not a stable simulator application; there is no 3D interface yet. The
changelog and roadmap are the source of truth for status. Do not tag incomplete functionality and
do not describe the project as a finished flight simulator before the interface and validation
gates exist.

## Release checklist

1. All required checks pass on `main`: typecheck, lint, format check, tests and smoke check.
2. `CHANGELOG.md` has an entry for the version with the real changes.
3. `ROADMAP.md` reflects what is done, in progress and planned.
4. Documentation matches the implementation; no planned feature is described as existing.
5. README status, badges and any screenshots are accurate.
6. No secrets, local paths, `node_modules`, `.tmp-research` or build output are tracked.
7. Tag the commit `vX.Y.Z` and create a GitHub Release with notes from the changelog. Attach only
   artefacts that were actually produced by CI.
8. Verify the release and the remote branch point at the expected commit.

## End-of-iteration maintenance

Every development iteration that changes behaviour ends with repository synchronization:

1. Inspect modified and new files and review the diff.
2. Remove temporary files, generated junk and unnecessary artefacts.
3. Confirm no secrets, credentials, personal data or machine-specific files are included.
4. Run the relevant tests and checks; fix failures caused by the change.
5. Update README for user-facing changes, `CHANGELOG.md` under `[Unreleased]`, and `ROADMAP.md`.
6. Update technical docs when architecture or implementation changes.
7. Add screenshots or clips only when a visual change exists and a real capture can be taken.
8. Create a clean, descriptive commit and push to the correct branch.
9. Verify the remote contains the commit and check GitHub Actions results when available.

If a push fails (network, authentication, permissions), keep the local commit, report the exact
problem and retry later. Never rewrite or discard someone else's work.
