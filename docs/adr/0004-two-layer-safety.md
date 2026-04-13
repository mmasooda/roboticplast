# ADR-0004: Two-layer safety — hard (outside ROS) and execution (inside ROS)

- **Status:** accepted
- **Date:** 2026-04-12
- **Deciders:** E1, Judge
- **Context tags:** `safety`, `track-A`, `track-B`

## Context

A single safety node inside ROS is not sufficient for a robot that will carry hoses, pumps, and spray material. ROS failures (crashes, DDS discovery issues, memory pressure, topic stalls) must not be able to remove safety. Conversely, a purely external hardware safety chain cannot express context-aware guards (workspace box, per-object velocity cap, vision-loss retract). Both layers are needed.

## Decision

Two layers with a well-defined interface:

### Layer 1 — Hard safety (no ROS dependency)

1. **FR5 built-in E-stop** button wired into the controller's safety circuit. Hard-cuts motor power.
2. **Pump/compressor contactor** driven by the FR5 safety digital output. De-energized on E-stop, power loss, or safety fault.
3. **FR5 controller soft limits** on joint ranges, Cartesian speed, and collision. Configured through the teach pendant and locked.
4. **Deadman switch** (optional, Track B) for commissioning and tuning: operator must hold to allow motion.

Layer 1 does not depend on the Jetson, on ROS, or on the LLM. Removing the Jetson entirely must not make the robot unsafe.

### Layer 2 — Execution safety (ROS node, supervisor)

A dedicated ROS 2 node `safety_supervisor` runs in its own process and its own container. It publishes `/motion_enabled` (`std_msgs/Bool`). The hardware interface ignores motion commands when `/motion_enabled == false`. The supervisor enforces:

- Cartesian velocity cap (Track A: 5 cm/s; Track B: 3–10 cm/s tangential, 0 cm/s wall-normal during spray).
- Workspace box containment in `base_link`.
- Standoff envelope (Track B): TF-Luna distance must stay in `[d_min, d_max]`; violation triggers retract.
- Heartbeat watchdogs: `/joint_states` ≥ 50 Hz, `/camera/*/image_raw` ≥ 15 Hz, TF freshness < 100 ms. Any stall → stop.
- TF consistency: `base_link → camera_color_optical_frame` must be valid and recent.
- Current-draw spike (proxy for wrench): monitors FR5 motor current; sudden rise > threshold → stop.
- LLM vetoing: any motion request whose origin is an LLM tool call must also pass supervisor checks; supervisor does not trust the LLM.

The supervisor is the **only** component authorized to set `/motion_enabled = true`. Every other node must `Bool.data = false` any request that fails its local checks.

## Consequences

- Positive:
  - A ROS crash or LLM misbehavior cannot drive the robot into hazards.
  - Defense in depth: even if the supervisor fails, hard safety remains.
- Negative:
  - More plumbing; more state to reason about.
  - `safety_supervisor` becomes a single point of veto — it must be simple, well-tested, and have the highest code-review bar in the repo.
- Follow-up:
  - `ros2_ws/src/safety_supervisor` package with unit tests and fault injection.
  - `docs/safety.md` enumerating every invariant and its test.
  - Pull `fr5_safety_inputs.yaml` from controller configuration into the repo and version it.
