"""Minimal mock FR5 XML-RPC server for integration tests.

Implements just enough of the 543-method Fairino API to let us test motion
dispatch, error handling, and the supervisor's veto path without a real robot.
All responses follow Fairino convention: `[error_code, *payload]`.
"""

from __future__ import annotations

import threading
from xmlrpc.server import SimpleXMLRPCRequestHandler, SimpleXMLRPCServer


class _QuietHandler(SimpleXMLRPCRequestHandler):
    rpc_paths = ("/RPC2",)

    def log_message(self, fmt: str, *args: object) -> None:  # noqa: A003, N802
        # Silence; integration tests attach their own logging.
        del fmt, args


class MockFR5:
    """Trivial state machine mirroring read-only and motion entry points."""

    def __init__(self) -> None:
        self.joints_deg: tuple[float, ...] = (0.0, -90.0, 90.0, 0.0, 0.0, 0.0)
        self.tcp_pose: tuple[float, ...] = (400.0, 0.0, 300.0, 0.0, 0.0, 0.0)
        self.error_code = 0
        self.motion_done = True
        self.emergency_stop = False
        self.do_state: dict[int, bool] = {i: False for i in range(32)}
        self.move_log: list[tuple[str, tuple[object, ...]]] = []

    # -------- read-only
    def GetSDKVersion(self) -> list[object]:
        return [0, "SDK 1.0.0.0 (mock)"]

    def GetControllerIP(self) -> list[object]:
        return [0, "127.0.0.1"]

    def GetRobotSN(self) -> list[object]:
        return [0, "MOCK-FR5-0001"]

    def GetActualJointPosDegree(self, _flag: bool = False) -> list[object]:
        return [0, *self.joints_deg]

    def GetActualTCPPose(self, _flag: bool = False) -> list[object]:
        return [0, *self.tcp_pose]

    def GetRobotErrorCode(self) -> list[object]:
        return [self.error_code]

    def GetRobotEmergencyStopState(self) -> list[object]:
        return [0, 1 if self.emergency_stop else 0]

    def GetRobotMotionDone(self) -> list[object]:
        return [0, 1 if self.motion_done else 0]

    def ResetAllError(self) -> list[object]:
        self.error_code = 0
        return [0]

    def GetDI(self, _idx: int, _flag: bool = False) -> list[object]:
        return [0, 0]

    # -------- motion
    def MoveJ(
        self,
        joint_pos: list[float],
        _desc_pos: list[float],
        _tool: int,
        _user: int,
        _vel: float,
        _acc: float,
        _ovl: float,
        _exaxis_pos: list[float],
        _blend_t: float,
        _offset_flag: int,
        _offset_pos: list[float],
    ) -> list[object]:
        self.move_log.append(("MoveJ", tuple(joint_pos)))
        self.joints_deg = tuple(joint_pos)
        return [0]

    def MoveL(self, desc_pos: list[float], *args: object) -> list[object]:
        self.move_log.append(("MoveL", tuple(desc_pos)))
        self.tcp_pose = tuple(desc_pos)
        return [0]

    def StopMotion(self) -> list[object]:
        self.motion_done = True
        return [0]

    def PauseMotion(self) -> list[object]:
        return [0]

    def ResumeMotion(self) -> list[object]:
        return [0]

    # -------- I/O
    def SetDO(
        self, idx: int, value: int, _smooth: int, _blind: int, _block: bool
    ) -> list[object]:
        self.do_state[int(idx)] = bool(value)
        return [0]


def run(host: str = "127.0.0.1", port: int = 20003) -> tuple[SimpleXMLRPCServer, threading.Thread, MockFR5]:
    state = MockFR5()
    server = SimpleXMLRPCServer(
        (host, port), requestHandler=_QuietHandler, allow_none=True, logRequests=False
    )
    # Register every public method on the state machine.
    for name in dir(state):
        if name.startswith("_"):
            continue
        attr = getattr(state, name)
        if callable(attr):
            server.register_function(attr, name)
    t = threading.Thread(target=server.serve_forever, daemon=True, name="mock-fr5")
    t.start()
    return server, t, state


if __name__ == "__main__":
    import time

    srv, _, _ = run()
    print("mock FR5 listening on http://127.0.0.1:20003/RPC2")
    try:
        while True:
            time.sleep(60)
    except KeyboardInterrupt:
        srv.shutdown()
