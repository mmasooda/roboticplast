"""FR5 native client — XML-RPC over TCP 20003 + realtime state over TCP/UDP 20004.

Design notes
------------
The vendor libfairino uses XML-RPC with the XmlRpc-C library. Each Fairino
XML-RPC method returns a list/tuple `[error_code, *payload]`. `error_code == 0`
means success; negative/positive values map to `ErrorCode_lnstruction.pdf`.

The FR5 controller appears to serve ONE RPC client at a time and may refuse
reconnections for a short window after an ungraceful close. This client uses
a single long-lived `ServerProxy`, with connection pooling disabled so every
call goes over the keep-alive HTTP 1.1 stream, and a single retry on
ConnectionRefusedError.

Thread safety
-------------
`FR5Client` is NOT thread-safe. Callers (ROS 2 nodes or the orchestrator)
should wrap access with their own lock or dedicate a client per process.

Safety disclaimer
-----------------
This client deliberately does NOT move the robot unless the caller passes
`allow_motion=True` to motion methods AND `enable_motion_commands()` has been
called for the active session. Callers must also honor `/motion_enabled` from
the safety supervisor.
"""

from __future__ import annotations

import logging
import socket
import threading
import time
import xmlrpc.client
from dataclasses import dataclass, field

logger = logging.getLogger(__name__)

DEFAULT_RPC_PORT = 20003
DEFAULT_STATE_PORT = 20004
DEFAULT_IP = "192.168.58.2"
RPC_PATH = "/RPC2"
DEFAULT_TIMEOUT_S = 60.0  # MoveJ/MoveL are blocking until motion completes
RPC_RECONNECT_BACKOFF_S = 0.5


class FR5Error(RuntimeError):
    """FR5 controller returned a non-zero error code or the wire call failed."""

    def __init__(self, method: str, code: int, message: str = "") -> None:
        self.method = method
        self.code = code
        super().__init__(f"{method}: error_code={code} ({message})")


@dataclass
class RobotState:
    """Minimal realtime state; fully populated fields come from the state stream."""

    joint_positions_deg: tuple[float, ...] = ()
    tcp_pose_mm_deg: tuple[float, ...] = ()
    error_code: int = 0
    safety_code: int = 0
    motion_done: bool = True
    emergency_stop: bool = False
    ts_monotonic: float = field(default_factory=time.monotonic)


class FR5Client:
    """Native aarch64 XML-RPC client for Fairino FR5.

    Usage
    -----
    >>> with FR5Client("192.168.58.2") as r:
    ...     ok, sdk = r.call("GetSDKVersion")
    ...     print(sdk)
    """

    def __init__(
        self,
        ip: str = DEFAULT_IP,
        port: int = DEFAULT_RPC_PORT,
        timeout_s: float = DEFAULT_TIMEOUT_S,
    ) -> None:
        self.ip = ip
        self.port = port
        self.timeout_s = timeout_s
        self._url = f"http://{ip}:{port}{RPC_PATH}"
        self._proxy: xmlrpc.client.ServerProxy | None = None
        self._lock = threading.Lock()
        self._motion_enabled = False

    # ------------------------------------------------------------------ lifecycle
    def __enter__(self) -> "FR5Client":
        self.connect()
        return self

    def __exit__(self, *_exc: object) -> None:
        self.close()

    def connect(self) -> None:
        socket.setdefaulttimeout(self.timeout_s)
        self._proxy = xmlrpc.client.ServerProxy(self._url, allow_none=True, verbose=False)

    def close(self) -> None:
        self._proxy = None

    # ------------------------------------------------------------------ low-level
    def call(self, method: str, *args: object, retries: int = 1) -> list[object]:
        """Invoke `method(*args)` on the FR5 and return its full reply list.

        The vendor API convention is `[error_code, *payload]`. This method does
        NOT raise on error_code != 0; callers decide whether that is fatal.
        Raises :class:`FR5Error` only on transport failures.
        """
        if self._proxy is None:
            self.connect()
        assert self._proxy is not None
        last_exc: Exception | None = None
        for attempt in range(retries + 1):
            try:
                with self._lock:
                    fn = getattr(self._proxy, method)
                    result = fn(*args)
                if isinstance(result, (list, tuple)):
                    return list(result)
                return [result]
            except ConnectionRefusedError as exc:
                last_exc = exc
                logger.warning("FR5 RPC refused (%s, attempt %d)", method, attempt + 1)
                time.sleep(RPC_RECONNECT_BACKOFF_S * (attempt + 1))
                self.connect()
            except (xmlrpc.client.ProtocolError, xmlrpc.client.Fault, socket.timeout) as exc:
                raise FR5Error(method, -999, str(exc)) from exc
        assert last_exc is not None
        raise FR5Error(method, -111, f"ConnectionRefused after {retries + 1} attempts") from last_exc

    # ------------------------------------------------------------------ read-only
    def get_sdk_version(self) -> str:
        reply = self.call("GetSDKVersion")
        return str(reply[1]) if len(reply) > 1 else ""

    def get_controller_ip(self) -> str:
        reply = self.call("GetControllerIP")
        return str(reply[1]) if len(reply) > 1 else ""

    def get_robot_sn(self) -> str:
        reply = self.call("GetRobotSN")
        return str(reply[1]) if len(reply) > 1 else ""

    def get_joint_positions_deg(self) -> tuple[float, ...]:
        # The FR5 XML-RPC server expects an int flag, not a Python bool.
        reply = self.call("GetActualJointPosDegree", 0)
        return tuple(float(x) for x in reply[1:])

    def get_tcp_pose(self) -> tuple[float, ...]:
        reply = self.call("GetActualTCPPose", 0)
        return tuple(float(x) for x in reply[1:])

    def get_error_code(self) -> int:
        reply = self.call("GetRobotErrorCode")
        return int(reply[0])

    def get_emergency_stop(self) -> bool:
        reply = self.call("GetRobotEmergencyStopState")
        return bool(reply[1]) if len(reply) > 1 else False

    def get_motion_done(self) -> bool:
        # Some firmware versions return just [code, flag] where flag is 0/1.
        # We call with no arguments; if the server requires an int flag, retry.
        try:
            reply = self.call("GetRobotMotionDone")
        except FR5Error:
            reply = self.call("GetRobotMotionDone", 0)
        return bool(reply[1]) if len(reply) > 1 else False

    def reset_errors(self) -> int:
        reply = self.call("ResetAllError")
        return int(reply[0])

    # ------------------------------------------------------------------ I/O
    def get_di(self, idx: int) -> bool:
        reply = self.call("GetDI", int(idx), 0)
        return bool(reply[1])

    def set_do(self, idx: int, value: bool, *, block: bool = False) -> int:
        """Set digital output `idx` to `value`. `block` waits for controller ack."""
        if not self._motion_enabled:
            raise RuntimeError("I/O blocked: call enable_motion_commands() first (set_do toggles physical relays)")
        # Controller expects all integer flags, not booleans.
        reply = self.call("SetDO", int(idx), 1 if value else 0, 0, 0, 1 if block else 0)
        return int(reply[0])

    # ------------------------------------------------------------------ motion
    def enable_motion_commands(self) -> None:
        """Explicit opt-in gate. Supervisor must separately publish /motion_enabled=True."""
        self._motion_enabled = True

    def disable_motion_commands(self) -> None:
        self._motion_enabled = False

    def move_j(
        self,
        joints_deg: tuple[float, float, float, float, float, float],
        *,
        speed_pct: float = 5.0,
        acc_pct: float = 5.0,
        tool: int = 0,
        user: int = 0,
        allow_motion: bool = False,
    ) -> int:
        """Joint-space move. Guarded — will refuse unless caller opts in via BOTH
        `allow_motion=True` AND `enable_motion_commands()` has been called."""
        if not (self._motion_enabled and allow_motion):
            raise RuntimeError("move_j blocked: need enable_motion_commands() and allow_motion=True")
        if len(joints_deg) != 6:
            raise ValueError("joints_deg must have 6 elements")
        # API: MoveJ(joint_pos, desc_pos, tool, user, vel, acc, ovl, exaxis_pos, blendT, offset_flag, offset_pos)
        # We supply sane defaults for the remainder.
        zero_desc = [0.0] * 6
        zero_ex = [0.0] * 4
        reply = self.call(
            "MoveJ",
            list(joints_deg), zero_desc,
            int(tool), int(user),
            float(speed_pct), float(acc_pct),
            float(speed_pct),  # ovl
            zero_ex,
            -1.0,  # blendT = -1 means no blending
            0,     # offset_flag
            zero_desc,  # offset_pos
        )
        return int(reply[0])

    def inverse_kinematics(
        self,
        desc_pos_mm_deg: tuple[float, float, float, float, float, float],
        *,
        config: int = -1,
        coord_type: int = 0,
    ) -> tuple[float, ...] | None:
        """Call GetInverseKin(type, desc_pos, config) → 6 joint angles in deg, or None on failure.

        The vendor MoveL wrapper performs this step implicitly when joint_pos is all zeros;
        we do it explicitly so the wire-level MoveL gets a valid joint configuration.
        """
        reply = self.call("GetInverseKin", int(coord_type), list(desc_pos_mm_deg), int(config))
        if len(reply) < 7 or int(reply[0]) != 0:
            return None
        return tuple(float(x) for x in reply[1:7])

    def move_l(
        self,
        target_tcp_mm_deg: tuple[float, float, float, float, float, float],
        *,
        joint_pos_deg: tuple[float, float, float, float, float, float] | None = None,
        speed_pct: float = 10.0,
        acc_pct: float = 0.0,
        ovl_pct: float = 100.0,
        blend_r: float = -1.0,
        tool: int = 0,
        user: int = 0,
        allow_motion: bool = False,
    ) -> int:
        """Cartesian-space linear move to target TCP pose (mm + deg).

        The Fairino XML-RPC wire format for MoveL expects ONE flat array of 33
        values (derived from vendor Python SDK Robot.py line 1627):

            [j1..j6, x,y,z,rx,ry,rz, tool, user,
             vel, acc, ovl, blendR, blendMode,
             ex1..ex4, search, offset_flag,
             ox, oy, oz, orx, ory, orz, oacc, velAccParamMode]

        `joint_pos_deg` is optional — if omitted we pass the current joint
        positions as an IK hint, which improves convergence.
        """
        if not (self._motion_enabled and allow_motion):
            raise RuntimeError("move_l blocked: need enable_motion_commands() and allow_motion=True")
        if len(target_tcp_mm_deg) != 6:
            raise ValueError("target_tcp_mm_deg must have 6 elements (x,y,z,rx,ry,rz)")

        if joint_pos_deg is None:
            # Resolve joint configuration for the target TCP via inverse kinematics,
            # mirroring what the vendor MoveL wrapper does when joint_pos=[0,0,0,0,0,0].
            ik = self.inverse_kinematics(target_tcp_mm_deg, config=-1)
            if ik is None:
                raise FR5Error("GetInverseKin", -74, "IK failed for target TCP pose")
            joint_pos_deg = ik
        if len(joint_pos_deg) != 6:
            raise ValueError("joint_pos_deg must have 6 elements")

        # Correct signature per vendor C++ header line 165: 13 required params,
        # arrays at positions 1, 2, 10, 13. Server decodes with a format string
        # that requires EXACTLY 13 items.
        reply = self.call(
            "MoveL",
            [float(v) for v in joint_pos_deg],       # 1: JointPos (array of 6)
            [float(v) for v in target_tcp_mm_deg],   # 2: DescPose (array of 6)
            int(tool),                               # 3: tool
            int(user),                               # 4: user
            float(speed_pct),                        # 5: vel
            float(acc_pct),                          # 6: acc
            float(ovl_pct),                          # 7: ovl
            float(blend_r),                          # 8: blendR
            0,                                       # 9: blendMode
            [0.0, 0.0, 0.0, 0.0],                    # 10: ExaxisPos (array of 4)
            0,                                       # 11: search
            0,                                       # 12: offset_flag
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],          # 13: offset_pos (array of 6)
        )
        return int(reply[0])

    def move_j_to_tcp(
        self,
        target_tcp_mm_deg: tuple[float, float, float, float, float, float],
        *,
        speed_pct: float = 5.0,
        ovl_pct: float = 100.0,
        tool: int = 0,
        user: int = 0,
        allow_motion: bool = False,
    ) -> int:
        """IK-resolve target TCP → joint-space MoveJ. Preferred over MoveL for Track A.

        Signature per vendor Robot.py MoveJ: 11 XML-RPC params
        (joint_pos, desc_pos, tool, user, vel, acc, ovl, exaxis_pos, blendT, offset_flag, offset_pos)
        """
        if not (self._motion_enabled and allow_motion):
            raise RuntimeError("move_j_to_tcp blocked: need enable_motion_commands() and allow_motion=True")
        ik = self.inverse_kinematics(target_tcp_mm_deg, config=-1)
        if ik is None:
            raise FR5Error("GetInverseKin", -74, "IK failed for target TCP pose")
        reply = self.call(
            "MoveJ",
            list(ik),                                 # 1: joint_pos (array 6)
            [float(v) for v in target_tcp_mm_deg],    # 2: desc_pos (array 6)
            int(tool), int(user),                     # 3,4
            float(speed_pct), 0.0, float(ovl_pct),    # 5,6,7: vel, acc, ovl
            [0.0, 0.0, 0.0, 0.0],                     # 8: exaxis_pos
            -1.0,                                     # 9: blendT (-1 = blocking)
            0,                                        # 10: offset_flag
            [0.0] * 6,                                # 11: offset_pos
        )
        return int(reply[0])

    def ensure_ready(self) -> dict[str, int]:
        """Clear errors, set remote mode, enable motors, exit drag-teach. Returns status codes."""
        out = {}
        for name, args in [
            ("ResetAllError", ()), ("Mode", (1,)), ("RobotEnable", (1,)), ("DragTeachSwitch", (0,))
        ]:
            try:
                rep = self.call(name, *args)
                out[name] = int(rep[0]) if rep else 0
            except FR5Error as exc:
                out[name] = exc.code
        return out

    def stop_motion(self) -> int:
        """Stop any in-progress motion. Always allowed regardless of gates."""
        reply = self.call("StopMotion")
        return int(reply[0])

    def pause_motion(self) -> int:
        reply = self.call("PauseMotion")
        return int(reply[0])

    def resume_motion(self) -> int:
        reply = self.call("ResumeMotion")
        return int(reply[0])

    # ------------------------------------------------------------------ snapshot
    def snapshot(self) -> RobotState:
        """Single read of frequently-needed state. Does not move the robot."""
        return RobotState(
            joint_positions_deg=self.get_joint_positions_deg(),
            tcp_pose_mm_deg=self.get_tcp_pose(),
            error_code=self.get_error_code(),
            emergency_stop=self.get_emergency_stop(),
            motion_done=self.get_motion_done(),
        )
