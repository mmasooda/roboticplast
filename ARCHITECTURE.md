# Architecture

## Component map

```
┌─────────────────────────────────────────────────────────────────────────┐
│  Operator                                                                │
│    │ text                                                                │
│    ▼                                                                     │
│  Chat UI (FastAPI + HTMX + WebSocket, port 8080)                        │
│    │ /chat, /estop, /camera                                              │
│    ▼                                                                     │
│  Orchestrator ROS 2 node (services/orchestrator)                         │
│    ├─► /llm (HTTP to llama.cpp-server)   ─────►  LLM service            │
│    │                                              Gemma-4 E2B Q4_K_M     │
│    │                                              OpenAI-compat API      │
│    │                                                                     │
│    ├─► /detections (topic)             ◄───────  Perception graph       │
│    │   /scene_description (topic)                (Isaac ROS + NITROS)    │
│    │   /object_poses (tf2 + topic)               realsense2_camera       │
│    │                                              ↓ NITROS               │
│    │                                             image_pipeline (VPI)    │
│    │                                              ↓                      │
│    │                                             detector (TRT)          │
│    │                                              ↓                      │
│    │                                             nvblox TSDF             │
│    │                                              ↓                      │
│    │                                             /planning_scene         │
│    │                                                                     │
│    ├─► /tfluna/range (topic) ◄───────────────── TF-Luna driver          │
│    │                                             (UART @ 115200 or I²C)  │
│    │                                                                     │
│    ├─► /motion_enabled (topic)  ◄──────────────  Safety supervisor      │
│    │                                              - vel cap 5 cm/s (A)   │
│    │                                              - workspace box        │
│    │                                              - TF staleness         │
│    │                                              - frame-rate watchdog  │
│    │                                              - wrench proxy         │
│    │                                              (current draw)         │
│    │                                                                     │
│    └─► /fr5/command (action)  ─────────────────► Motion stack           │
│                                                   MoveIt 2 + ros2_control│
│                                                    ↓                     │
│                                                  FairinoHardwareInterface│
│                                                    ↓ TCP 20003/20004     │
│                                                   FR5 controller         │
│                                                   (192.168.58.2)         │
│                                                    │                     │
│                                          ┌─────────┴──────────┐          │
│                                          ▼                    ▼          │
│                                     Nozzle relay         Lift column     │
│                                     (DO)                 (DO/AI)         │
└─────────────────────────────────────────────────────────────────────────┘

Hard safety layer (independent of ROS):
  FR5 built-in E-stop ──► controller-level motor cut
  Pump/compressor contactor ──► cut by FR5 safety DO
  Controller soft-limits on joints and Cartesian speed
```

## Data flow highlights

1. **Camera frames stay on GPU** end-to-end via NITROS (NvSciBuf zero-copy). No CPU round-trip until the detection result (`vision_msgs/Detection3DArray`) is serialized for the orchestrator.
2. **nvblox** maintains a GPU-resident TSDF that feeds MoveIt's collision world at ≥5 Hz, replacing naive point-cloud downsampling.
3. **TF-Luna** is a cross-check on wall standoff, not the primary sensor; it becomes authoritative only in contact approach for spray-only Track B (when camera depth is corrupted by dust/splatter).
4. **Orchestrator** is the only component that calls the LLM. It translates natural language into *structured* tool calls with clamped parameters and dispatches them through the safety supervisor.
5. **Safety supervisor** has veto power over every motion request. It is a separate process with its own watchdog.

## Deployment

- Each subsystem is a Docker container. `docker-compose.yml` orchestrates them.
- Containers share a host-mode network for ROS 2 discovery (simplest path on Jetson; revisit DDS config if multi-host).
- The ROS 2 graph is visible via `ros2 topic list` from the host.

## Track A vs. Track B differences

| Aspect | Track A | Track B |
|---|---|---|
| Purpose | Chat-driven lab teleop | Wall spraying |
| LLM role | In-the-loop, emits tool calls | Out-of-loop, operator-facing only |
| End effector | None (free-space) | Rigid nozzle + relay |
| Additional sensor | — | TF-Luna LiDAR |
| Workspace | Lab table box (0.6×0.6×0.4 m) | Wall plane + standoff envelope |
| Max Cartesian speed | 5 cm/s | 3–10 cm/s along stroke; 0 cm/s into wall |
| Objects | Bottle, cup, credit card | Wall, window, door, pipe, hole, column, obstacle |
| Safety emphasis | Workspace box + velocity cap | Standoff envelope + current-draw spike + TF staleness |

## References

- `docs/adr/` for every major decision.
- `docs/safety.md` for the safety chain.
- `docs/runbooks/` for operational procedures.
