# ADR-0001: Dual-track architecture (Track A lab teleop, Track B spray plastering)

- **Status:** accepted
- **Date:** 2026-04-12
- **Deciders:** E1, E2, E3, Judge
- **Context tags:** `track-A`, `track-B`, `safety`, `scope`

## Context

The operator's near-term goal (today) is natural-language control of a FR5 arm to move known lab objects via text chat. The far-term goal is spray-only wall plastering on a mobile lift column with a rigid nozzle end-effector. These are different problems — one is free-space teleoperation with an LLM in the loop; the other is a construction-grade material-process task where the LLM must not drive motion. Conflating them into one MVP produces a plan that is wrong for both.

Independent review (Plaster.txt critique) argued persuasively that plastering is a material-process problem (force, angle, speed, overlap), not a path-planning problem, and that the MVP should explicitly be force-controlled. Our end-effector is currently rigid with no wrist F/T sensor and no compliant tool, so true admittance control is off the table.

The operator added a TF-Luna single-point LiDAR (0.2–8 m, UART/I²C). This enables a reduced-scope spray-only Track B that uses standoff distance — not force — as the contact proxy.

## Options

1. **Unified MVP.** One track, one pipeline, LLM in the loop for both teleop and plastering. Rejected: puts the LLM in a safety-critical contact loop, and builds plastering on an architecture tuned for free-space teleop.
2. **Track A only.** Delay plastering until force/compliance hardware is available. Rejected: user has already committed to a spray-only path with the TF-Luna; a standoff-controlled sprayer is legitimate without force sensing.
3. **Dual-track, shared foundation.** Build one Jetson platform, one perception stack, one motion stack, two orchestration surfaces: Track A (LLM-in-loop, free-space, lab) and Track B (deterministic, standoff-controlled spray, LLM operator-facing only).

## Decision

Option 3. Two tracks, one codebase. Track A proceeds today. Track B proceeds in parallel for the components that do not depend on contact force (description, perception, wall-plane estimation, standoff control, lift driver, relay driver). The contact-stroke execution for Track B is **spray-only** (no trowel) and uses TF-Luna distance + nvblox point-cloud cross-check to keep the nozzle within a standoff envelope. No trowelling is attempted until proper F/T hardware is installed.

## Consequences

- Positive:
  - Honest scope, no hidden hybrid control burden.
  - Track A delivers a demo today; Track B delivers a reduced-but-real sprayer when it stabilizes.
  - Shared code: description, hardware interface, safety supervisor, perception.
- Negative:
  - Two sets of orchestration logic; two sets of tests; two sets of runbooks.
  - Track B cannot do finishing work without upgrading hardware. This must be stated in the user-facing docs.
- Follow-up:
  - ADR-0002 LLM placement.
  - ADR-0003 Jetson-native transport.
  - ADR-0004 Safety chain.
  - ADR-0006 Track-B scope ("spray only").
