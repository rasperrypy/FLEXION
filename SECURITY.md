# Security Policy

## Supported versions

FLEXION is currently in a **physics-preview** stage. There is no browser interface yet, and no
stable application release has been published.

| Version                            | Status                        | Security support                 |
| ---------------------------------- | ----------------------------- | -------------------------------- |
| `0.1.x`                            | Physics preview (pre-release) | Supported on a best-effort basis |
| Older / unreleased local snapshots | Development only              | Not supported                    |

Security fixes are applied on the `main` branch. `v0.1.0` is published as a pre-release of the
physics preview; this table will be updated as later releases ship.

## Reporting a vulnerability

Please report suspected vulnerabilities privately through
[GitHub Security Advisories](https://docs.github.com/en/code-security/security-advisories/guidance-on-reporting-and-writing-information-about-vulnerabilities/privately-reporting-a-security-vulnerability)
for this repository (**Security → Report a vulnerability**). Do not open a public issue for a
security problem.

Include the affected version or commit, steps to reproduce, impact, and any suggested fix. We aim
to acknowledge reports within a few days, but this is a volunteer project and response times are
not guaranteed.

## Scope

- **This is a simulation research project, not flight software.** The physics core is not certified
  for real aircraft design, operation, training, or safety-of-life use. Do not rely on its output
  for any real-world aeronautical decision.
- The current attack surface is the TypeScript/Node.js package, headless scripts, and future CI
  workflows. There is no hosted service, database, authentication system, or user account system in
  this repository.
- In scope: code execution or dependency issues, unsafe CI workflow configuration, leaked
  credentials, and published package tampering.
- Out of scope: inaccurate simulation results (please use the bug report or physics issue template),
  missing features, and findings that require a compromised local machine or browser extension.

## Secrets and private data

- Do not commit API keys, tokens, passwords, private keys, `.env` files, or machine-specific paths.
- `.gitignore` excludes local environment files, credentials patterns, build output, dependencies,
  local tool state (`.freebuff/`) and research downloads (`.tmp-research/`).
- GitHub Actions workflows request minimal permissions and use the repository-scoped
  `GITHUB_TOKEN` only where required for releases or code scanning.
- If a credential is committed by mistake, revoke it first, then open a private report so the
  history can be cleaned.
- Third-party research material (papers, source snapshots, screenshots) is not part of the
  repository and must not be committed.

## Dependency and supply-chain policy

- Dependencies are locked with `package-lock.json`; CI installs with `npm ci`.
- Dependabot checks the `npm` and `github-actions` ecosystems weekly (see
  `.github/dependabot.yml`).
- Dependency-review CI blocks pull requests that introduce high- or critical-severity advisories.
- New runtime dependencies need a clear reason. Prefer the existing stack (TypeScript, Three.js,
  Vite, Vitest, tsx).
- Review dependency updates like code changes: run typecheck, tests and the headless smoke checks
  before merging.
