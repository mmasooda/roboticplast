# Engineering Methodology

Source of truth: `/home/orin/skill.md`.

## Core Principles

### 1. Deep-Dive Root-Cause Analysis
For **anything** that is not working:
- Do not patch the symptom. Find the real cause.
- Ask "why?" at least five times (5-Whys).
- Reproduce the failure deterministically before attempting a fix.
- If a workaround is unavoidable, flag it explicitly and record the tech-debt.
- Never silence an error (`try/except pass`, `--no-verify`, `|| true`) to make it disappear.

### 2. Zoom Out, Then Zoom In
Before touching the failing component:
1. Map the whole system — data and control flow, dependencies, adjacent subsystems, hardware boundaries, timing, permissions.
2. Locate the failing component in that map.
3. Only then inspect the local code, config, or log.
4. After fixing, zoom out again to verify no regression elsewhere.

### 3. International Software-Development Best Practices
No shortcuts. Shortcuts produce incidents.

- Version control: atomic commits, Conventional Commits.
- Testing: unit, integration, hardware-in-the-loop. No PR without tests.
- CI/CD: lint + type-check + test on every push.
- Documentation: ADRs per decision, READMEs per package, docstrings.
- Code style: Black + Ruff (Python), clang-format (C++).
- Security: no secrets in repo; least-privilege services.
- Observability: structured JSON logs, metrics, traces.
- Safety-first for robotics: E-stop path, workspace limits, velocity caps, collision checks, watchdogs.
- Dependency hygiene: pinned versions, SBOM, license audit.
- Reproducibility: containerize dev and runtime.

### 4. Communication
- State assumptions before acting.
- When stuck, describe expected vs. actual before proposing a fix.
- Prefer questions over guesses.
