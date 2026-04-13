# ADR-0006: Track B scope — spray only, no trowel, TF-Luna standoff control

- **Status:** accepted
- **Date:** 2026-04-12
- **Deciders:** E1, Judge
- **Context tags:** `track-B`, `safety`, `scope`

## Context

The FR5 end-effector is rigid. No wrist 6-axis F/T sensor is planned. No compliant or spring-loaded tool. Industrial plastering papers and our own Plaster.txt critique agree that trowelling, finishing, and patch repair are fundamentally contact tasks that require hybrid position-force control or at least a compliant mechanism. We do not have that hardware.

The operator added a Benewake TF-Luna single-point LiDAR (0.2–8 m, UART or I²C). It is not a force sensor. It gives a fast, cheap, dust-tolerant distance measurement along the nozzle axis.

## Decision

Track B is scoped strictly to **spray-only application** of cement-sand paste. The robot never touches the wall; it maintains a standoff envelope governed by:

1. Primary: TF-Luna distance along the nozzle axis, target `d_target = 10–20 cm` (tunable in `config/spray.yaml`).
2. Cross-check: RGB-D point cloud (nvblox TSDF); if TF-Luna and camera disagree by > threshold, retract.
3. Trajectory: deterministic raster (boustrophedon) in wall coordinates, with tool-width overlap.
4. Spray control: ROS 2 service `set_spray(on|off)` maps to an FR5 digital output wired to the pump relay. Spray is never on during approach, retract, or standoff violation.
5. Lift column: ROS 2 service `set_lift_height(meters)` maps to FR5 DO/AI. Commanded only when the arm is in a known safe retract pose.

Explicitly **out of scope** until hardware upgrade:
- Any trowelling, smoothing, finishing, scraping.
- Contact force control.
- Surface-following that requires the tool to touch the wall.

## Consequences

- Positive:
  - Scope is achievable with current hardware.
  - Safety model is simpler: "no contact, ever" is easier to verify than "bounded force".
  - TF-Luna gives a deterministic contact-proximity signal independent of vision.
- Negative:
  - Finishing quality is limited to what spray alone achieves. Cannot produce a smooth plaster surface — only an applied coat.
  - Wind, material variation, and pump pressure will be the dominant quality factors; this is a process-engineering problem outside the software.
- Follow-up:
  - `services/lidar_tfluna/` TF-Luna driver (UART + I²C).
  - `config/spray.yaml` with standoff envelope, spray speed, overlap.
  - ADR-00XX when F/T hardware is added — that triggers scope expansion.
