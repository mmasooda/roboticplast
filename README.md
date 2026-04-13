# FR5 + VLM Cobot

Natural-language controlled Fairino FR5 collaborative robot for lab teleoperation (Track A) and construction-site wall plastering (Track B), running on NVIDIA Jetson Orin Nano 8 GB (JetPack 6.2 / L4T 36.5 / Ubuntu 22.04).

## Tracks

- **Track A — Lab chat teleop** (LLM-in-loop, free-space, non-contact). Move known objects (water bottle, coffee cup, credit card) by text command. Safety envelope: 5 cm/s max, strict workspace box, human supervisor present. Uses Gemma-4 E2B-it (multimodal) for scene reasoning and tool-call generation.
- **Track B — Spray-only wall plastering** (deterministic core, LLM as operator-facing assistant only). RGB-D + TF-Luna single-point LiDAR for wall-normal standoff. Rigid end-effector + spray nozzle + relay-controlled pump + motorized lift column. No trowelling (requires force/compliance hardware we do not yet have).

## Architecture at a glance

```
Chat UI (FastAPI+WS) ──► Orchestrator (ROS 2 node)
                          │
                          ├─► LLM service (llama.cpp, Gemma-4 E2B Q4, OpenAI-compat)
                          │
                          ├─► Perception (Isaac ROS + NITROS)
                          │   realsense2_camera → rectify (VPI) → detector (TRT/NITROS)
                          │   → nvblox TSDF → MoveIt planning scene
                          │   + TF-Luna driver (wall-normal standoff)
                          │
                          ├─► Safety supervisor (execution layer)
                          │   velocity cap, workspace box, TF staleness,
                          │   frame-rate watchdogs, wrench-proxy (current-based)
                          │
                          └─► Motion (ros2_control + MoveIt 2)
                              FR5 hardware interface (native TCP protocol client
                              if vendor SDK is x86_64-only on aarch64)
                              ↓
                          FR5 controller (192.168.58.2)
                          Nozzle relay (FR5 DO)
                          Lift column (FR5 DO/AI)
```

**Hard safety layer** lives outside ROS: FR5 built-in E-stop, pump/compressor power contactor, controller-enforced joint and Cartesian limits.

## Hardware

| Component | Identifier |
|---|---|
| Compute | Jetson Orin Nano 8 GB Super Developer Kit |
| OS / BSP | Ubuntu 22.04.5 + L4T R36.5.0 (JetPack 6.2) |
| Robot | Fairino FR5, controller FRC100-AC, IP 192.168.58.2 |
| Camera | Intel RealSense D435i (USB 3, `8086:0b3a`) |
| LiDAR | Benewake TF-Luna (UART or I²C, 0.2–8 m single point) |
| End effector | Rigid nozzle (Track B) / none (Track A) |
| Actuators | Spray pump via FR5 digital output relay; lift column via FR5 DO/AI |

## Network

| Interface | IP | Purpose |
|---|---|---|
| `eno1` | 192.168.58.5/24 static, no gateway | Dedicated link to FR5 controller |
| `wlP1p1s0` | DHCP | Internet / default route |

## Repository layout

- `docs/adr/` — Architecture Decision Records
- `docs/runbooks/` — operational procedures
- `docs/architecture/` — component diagrams
- `ros2_ws/src/` — ROS 2 packages (fairino_client, perception, orchestrator, supervisor, description, moveit_config, bringup)
- `services/` — non-ROS microservices (llm, ui) and ROS-adjacent helpers
- `docker/` — Dockerfiles and docker-compose.yml
- `scripts/` — operator and bring-up scripts (`net_check.sh`, `doctor.sh`)
- `tests/` — unit, integration, HIL test suites
- `ansible/` — reproducible host configuration
- `calibration/` — camera intrinsics, hand-eye extrinsics, workspace boxes
- `models/` — TensorRT engines, GGUF quantizations (gitignored large)
- `config/` — YAML configs (safety limits, vocab, network)

## Methodology

See `/home/orin/skill.md` (copied to `docs/METHODOLOGY.md`): deep-dive root-cause, zoom out → zoom in, international SWE best practices, no shortcuts.

## Status

Phase 0 in progress. See `docs/runbooks/progress.md` and the live task list.

## License

MIT — see `LICENSE`.
