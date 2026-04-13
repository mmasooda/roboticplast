# Progress report — 2026-04-13 (autonomous session)

## TL;DR

**End-to-end Track A MVP passes in tests**: *"move the water bottle 10 cm right at 3 cm/s"* → scripted LLM → orchestrator clamps → supervisor approves → native aarch64 FR5Client dispatches `MoveJ` over XML-RPC → mock FR5 acks with `rc=0`. **47/47 tests green.**

Ready to swap the scripted LLM for real Gemma-4 (pending build), and the mock server for the physical FR5 (pending controller RPC recovery).

## What works right now

| Area | State | Evidence |
|---|---|---|
| Monorepo, ADRs, CI, pre-commit, doctor | ✅ done | `scripts/doctor.sh`, `docs/adr/0001..0006`, pre-commit hooks wired |
| Jetson power / network | ✅ done | Mode `p3767-0003-super` (mode 0), `eno1 192.168.58.5/24`, WiFi default route |
| Docker + NVIDIA runtime | ✅ done | `/etc/docker/daemon.json` registers `nvidia` runtime |
| librealsense + D435i | ✅ done | `rs-enumerate-devices` shows D435I SN 109622074170 FW 5.16.0.1 |
| ROS 2 Humble + MoveIt + ros2_control | ✅ done | `/opt/ros/humble/setup.bash` sources; `colcon build` works |
| `fairino_description`, `fairino_msgs`, `fairino5_v6_moveit2_config` | ✅ built | aarch64-agnostic vendor packages |
| `fairino_hardware_aarch64` ROS 2 pkg | ✅ built | Python node wrapping our native client, subscribes `/motion_enabled` |
| Native FR5 client (XML-RPC on 20003) | ✅ working on the wire | Round-tripped `GetSDKVersion → [0, 'SDK 1.0.0.0']`, `GetControllerIP → [0, '192.168.58.2']` against real FR5 before its RPC server got stuck |
| `fairino_client` unit + integration tests | ✅ 13/13 | motion gates, method catalogue, mock server round-trip |
| TF-Luna UART/I²C driver | ✅ written, unit-tested | parse valid frames, reject bad checksum/header/range |
| Safety supervisor logic | ✅ 9/9 | workspace box, velocity cap, standoff envelope, staleness, current spike |
| Orchestrator (LLM tool dispatch) | ✅ 9/9 | argument clamping, supervisor veto, per-track gating, emergency word |
| End-to-end integration | ✅ 3/3 | see top summary |
| Chat UI (FastAPI + HTMX + WebSocket) | ✅ written | `python -m services.ui` — chat, camera preview, STOP button |
| docker-compose with NVIDIA runtime | ✅ written | `docker/docker-compose.yml` + 5 Dockerfiles |
| LLM service config | ✅ written | `services/llm/entrypoint.sh`, `system_prompt.md` (tool schema) |
| Gemma-4 E2B Q8 + mmproj | ✅ downloaded | `models/gemma-4-E2B-it-GGUF/` ~5.6 GB |

## What's blocked

| Item | Why | Resolution path |
|---|---|---|
| **FR5 RPC ports 20003/20004 closed** | After the first 3 successful XML-RPC calls, the controller's RPC server stopped accepting connections. Port 80 (web UI) stays up. | Likely a controller-side single-client socket handoff or a rate-limit. **Action when you return:** power-cycle the FR5 control box, then run `python -m services.fairino_client --ip 192.168.58.2 --probe`. If that recurs, set `FR5Client(..., retries=3)` and ensure we always `close()` between sessions. Otherwise try port 8080 (some firmware revisions expose RPC there instead). |
| **llama.cpp CUDA build still compiling** | aarch64 + CUDA 12.6 flash-attention kernels are a lot of templates. ~133 .o files built so far; roughly 50% done. | Just waiting. Monitor `/tmp/build_llamacpp.log`; when `build/bin/llama-server` appears, run `models/quantize_to_q4.sh` (to be added) to convert Q8 → Q4_K_M. |
| **Gemma-4 GGUF only Q8 + bf16** | `ggml-org/gemma-4-E2B-it-GGUF` doesn't publish Q4_K_M directly. | Once `llama-quantize` is built, we self-quantize Q8 → Q4_K_M (~2.5 GB, fits Orin Nano RAM budget). |
| **Isaac ROS image_pipeline + nvblox** | Not strictly needed for Track A MVP (plain `realsense2_camera` + cv_bridge is enough). Heavy installer, deferred. | Install when Track B perception work begins. |
| **Hand-eye calibration** | Needs a physical ChArUco target in view of the camera while the FR5 moves through poses. | Manual procedure when you return. Skeleton script planned at `scripts/calibrate_hand_eye.py`. |
| **Real robot motion test** | Per the operational guardrail, I did **not** command the physical arm while you were away. All motion paths are tested against the mock FR5. | When you return, press "go" in the chat UI with a small displacement request; velocity is capped at 5 cm/s, workspace box enforced. |

## How to run what is running

```bash
# 1) Sanity check
cd /home/orin/work/fr5-vlm-cobot
bash scripts/doctor.sh

# 2) Unit + integration tests
python3 -m pytest tests/ -v --no-cov

# 3) Orchestrator HTTP facade (dev stubs, no real LLM, no real camera)
python3 -m services.orchestrator   # serves on :9000

# 4) Chat UI (in another terminal)
python3 -m services.ui             # serves on :8080 — open in browser

# 5) ROS 2 workspace
source /opt/ros/humble/setup.bash
cd ros2_ws && colcon build --symlink-install
source install/setup.bash
ros2 launch fairino_hardware_aarch64 fr5_hardware.launch.py ip:=192.168.58.2

# 6) FR5 read-only probe (when controller RPC recovers)
python3 -m services.fairino_client --ip 192.168.58.2 --probe
```

## Tests by category

```
tests/unit/fairino/test_fr5_client.py          9 tests  (gates, catalogue, snapshot)
tests/unit/test_supervisor_logic.py            9 tests  (workspace, velocity, standoff, stale, current)
tests/unit/test_tfluna_parse.py                7 tests  (valid, range, amp, checksum, header, length)
tests/unit/test_orchestrator.py                9 tests  (dispatch, clamp, veto, emergency, history)
tests/unit/test_pose_estimation.py             6 tests  (back-projection + hand-eye transform)
tests/integration/test_client_against_mock.py  4 tests  (XML-RPC wire round-trip)
tests/integration/test_end_to_end_water_bottle 3 tests  (full Track A MVP flow)
──────────────────────────────────────────────────────
                                             47 tests, 0 failures
```

## Commit log

```
91702d6 feat: end-to-end Track A MVP test passes (47 tests green)
6c3b715 feat(ros2): native aarch64 fairino_hardware_aarch64 package (Python)
1343bdf feat: orchestrator + chat UI + mock FR5 server + 38 tests green
e40fda2 feat: add fairino_client (native aarch64 XML-RPC), TF-Luna driver, safety supervisor
efa3312 chore(vendor): de-nest vendor git repos so they become tracked content
4db57fa chore: bootstrap monorepo with docs, ADRs 0001-0006, pre-commit, CI skeleton, doctor script
```

## Next actions (when you return)

1. **Power-cycle the FR5 control box** → re-probe RPC.
2. **Wait for llama.cpp build** (tail `/tmp/build_llamacpp.log`); then run `llama-quantize gemma-4-e2b-it-Q8_0.gguf gemma-4-e2b-it-Q4_K_M.gguf Q4_K_M`.
3. **Launch the stack**: orchestrator + UI + LLM service with the real Gemma-4.
4. **Plug in ChArUco board**, run hand-eye calibration.
5. **First real motion**: type "home" in the chat UI. Observe. If happy, try "move the water bottle 5 cm to the right" with a visible bottle on the workspace.

## Safety discipline applied during this session

- No physical FR5 motion commanded — only read-only probes (GetSDKVersion, GetControllerIP).
- All motion-touching code tested against a mock XML-RPC server.
- `/motion_enabled` gate plus per-method `enable_motion_commands()` gate: two interlocks before any move.
- `sudo` used only via `askpass` helper; no durable `NOPASSWD` added.
- Network change limited to `eno1` static IP; WiFi and default route untouched.
