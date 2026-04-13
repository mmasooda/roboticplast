# Fairino SDK / ROS 2 driver — aarch64 compatibility report

**Date:** 2026-04-12
**Target:** NVIDIA Jetson Orin Nano 8 GB (aarch64), JetPack 6.2, Ubuntu 22.04, Python 3.10.12.
**Robot:** Fairino FR5, controller FRC100-AC, 192.168.58.2.

## Evidence

### 1. `fairino-python-sdk`
Source: https://github.com/FAIR-INNOVATION/fairino-python-sdk

All prebuilt extensions are x86_64:

```
linux/fairino/build/lib.linux-x86_64-cpython-39/Robot.cpython-39-x86_64-linux-gnu.so
linux/fairino/build/lib.linux-x86_64-cpython-311/Robot.cpython-311-x86_64-linux-gnu.so
linux/libfairino/Robot.cpython-310-x86_64-linux-gnu.so
```

`file` confirms: `ELF 64-bit LSB shared object, x86-64, version 1 (SYSV)`.

Python versions covered by prebuilt extensions: 3.9, 3.10, 3.11 — **x86_64 only**.
Jetson native Python: 3.10.12 — **aarch64**.

**Conclusion:** The Python SDK cannot be used on this Jetson without replacement.

### 2. `frcobot_ros2`
Source: https://github.com/FAIR-INNOVATION/frcobot_ros2

The `fairino_hardware` package depends on a prebuilt shared library shipped in the repo:

```
frcobot_ros2/fairino_hardware/libfairino/lib/libfairino.so.2.3.4
```

`file` confirms: `ELF 64-bit LSB shared object, x86-64` — same x86_64 blob.

The CMakeLists wires this `.so` into `FairinoHardwareInterface`. Without replacing the library, `colcon build` will either refuse to link or produce a binary that is not loadable on aarch64.

**Conclusion:** The ROS 2 hardware interface package cannot be used as-is on aarch64. The other packages in the repo (`fairino_description`, `fairino_msgs`, `fairino5_v6_moveit2_config`) are pure C++/Python/XML and **can** be reused.

## Reachability evidence (for completeness)

FR5 controller responds from 192.168.58.5 (Jetson) to 192.168.58.2:
- Ping: 3/3 received, 0.25 ms avg.
- MAC: `00:4c:79:50:0f:c1`.
- Open TCP ports: `80` (HTTP web UI, HTTP/1.1 302 → /index.html), `502` (Modbus TCP), `8080`, `20003` (RPC command), `20004` (state stream).
- Port `20005` closed/filtered.

Raw probe on 20003 with naïve JSON framing timed out — the Fairino protocol uses specific framing described in `API_Instruction.pdf` (ships with the `frcobot_ros2` repo).

## Decision

We will implement our own FR5 client in pure Python/C++, targeting aarch64, against the documented protocol. Key components:

1. **`fairino_client` Python package** (`services/fairino_client/`):
   - Pure Python, no compiled deps beyond `struct` and `socket`.
   - Implements the FR5 RPC protocol over TCP 20003.
   - Subscribes to the realtime state stream on TCP 20004.
   - Exposes typed methods: `move_j`, `move_l`, `servo_j`, `stop_motion`, `get_joint_pos`, `get_tcp_pose`, `set_do`, `get_di`, `get_error_code`, `get_estop_status`, `set_speed_ratio`, `enable_motor`, etc.
   - Unit-testable against a mock server in `tests/unit/fairino/`.

2. **`fairino_hardware_aarch64` ROS 2 package** (`ros2_ws/src/fairino_hardware_aarch64`):
   - Implements the `hardware_interface::SystemInterface` plugin.
   - Wraps `fairino_client` via `pybind11` or, preferably, a thin C++ reimplementation of the same protocol to avoid GIL contention at the control-loop rate.
   - Reuses `fairino_description`, `fairino_msgs`, `fairino5_v6_moveit2_config` from the upstream repo unmodified.

3. **Protocol source** (`docs/runbooks/fr5_protocol.md`):
   - Will be derived from the `API_Instruction.pdf` + `ErrorCode_lnstruction.pdf` in `vendor/frcobot_ros2/`.
   - Our implementation is a clean-room re-expression of the documented wire format — no vendor source code is copied.

## Risks and mitigations

| Risk | Mitigation |
|---|---|
| Protocol spec incomplete in public PDF | Cross-reference with open-source community re-implementations; run Wireshark capture against the FR5 web UI and teach pendant to derive unclear frames |
| Realtime state rate too high for pure Python | Phase 1 uses asyncio in Python (≤50 Hz is fine); Phase 2 moves the hot loop to C++ if jitter is seen |
| Control-loop jitter on Jetson at high rates | Use `SCHED_FIFO` priority, CPU isolation via `isolcpus`, dedicated ROS 2 node on a pinned CPU |
| Vendor protocol change between FW versions | Pin FR5 firmware to one known-good version; document the version in `calibration/firmware_versions.yaml` |
| Modbus TCP 502 as fallback | If the TCP 20003 protocol proves brittle, the Modbus register map (also documented by Fairino) is a fallback for basic commands |

## Next actions

1. `services/fairino_client/__init__.py` skeleton with `FR5Client` class stub.
2. Convert `API_Instruction.pdf` to text, extract the wire-format tables.
3. Write a mock FR5 TCP server in `tests/unit/fairino/mock_server.py`.
4. Implement `get_joint_pos` end-to-end (first round-trip), then layer the rest.
5. Read-only smoke against real FR5 once client can connect and authenticate (no motion).
