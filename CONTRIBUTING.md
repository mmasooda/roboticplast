# Contributing

## Workflow

1. Branch from `main` with name `feat/…`, `fix/…`, `docs/…`, `chore/…`, `refactor/…`, `test/…`, `perf/…`, `ci/…`, `safety/…`.
2. Commit with [Conventional Commits](https://www.conventionalcommits.org/). Examples: `feat(perception): add VPI rectify node`, `fix(supervisor): tighten wrench timeout`, `safety: harden estop topic qos`.
3. Run `make lint test` locally before pushing. Pre-commit hooks enforce the same checks.
4. Open a PR. CI must be green: lint + unit + schema validation. Integration and HIL gates are manual.

## Code style

- **Python** — Black (line length 100), Ruff, mypy strict on `services/**`.
- **C++** — clang-format (Google-derived, see `.clang-format`), `clang-tidy` on CI.
- **YAML / JSON / Markdown** — yamllint + markdownlint + json-schema validation.
- **ROS 2** — ament_lint_auto in every package; typed interfaces only.

## Tests

- `tests/unit/` — pure-logic, no hardware, no network. Must pass in CI on x86 too.
- `tests/integration/` — requires ROS 2 + mocked hardware; runs on the aarch64 self-hosted runner.
- `tests/hil/` — requires real FR5 + camera; runs only on `hil` label, manually dispatched.

## ADRs

Every non-trivial design decision gets an ADR under `docs/adr/NNNN-title.md`. Use the template at `docs/adr/0000-template.md`.

## Safety

Any change that touches motion, velocity caps, workspace limits, safety topics, or the supervisor requires:
1. Two reviewers (one with robotics context).
2. An updated ADR or entry in `docs/safety.md`.
3. A HIL dry-run clip attached to the PR.
