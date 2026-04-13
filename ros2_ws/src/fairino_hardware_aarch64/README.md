# fairino_hardware_aarch64

Native aarch64 `ros2_control` hardware_interface for the Fairino FR5, using our
Python XML-RPC client (`services.fairino_client`) instead of the vendor's
x86_64-only `libfairino.so`.

Two implementation options:

1. **Python plugin** (`fairino_hardware_python.py`) — uses `rclpy` + our
   `FR5Client` directly. Suitable for 50 Hz state feedback. Control-loop jitter
   is acceptable because the FR5 controller runs the interpolator, not us.
2. **C++ plugin** (optional, Phase 2) — re-implements the XML-RPC client in C++
   to avoid GIL contention when we need higher rates or ServoJ streaming.

For Phase 1 we ship the Python plugin; the C++ port is scoped as a follow-up.

## Launch

```bash
ros2 launch fairino_hardware_aarch64 fr5_mock.launch.py           # simulated
ros2 launch fairino_hardware_aarch64 fr5_hardware.launch.py ip:=192.168.58.2
```

## Safety

All `write()` calls to the underlying client go through a `/motion_enabled`
guard published by `safety_supervisor`. If `motion_enabled == false`, the
interface reports the commanded joint states back unchanged (no-op).
