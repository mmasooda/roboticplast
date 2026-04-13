"""Known FRRobot method names extracted from libfairino.so.2.3.4 (vendor reference).

This module provides a static catalogue so callers can validate method names at
import time rather than at runtime. It is derived from the vendor shared library's
exported symbol table — no vendor source code is copied, only method names.
"""

from __future__ import annotations

# Fairino FR5 public method catalogue — trimmed to those relevant for our stack.
# Full list (543 methods) lives in docs/runbooks/fr5_full_method_catalogue.txt.

READ_ONLY_METHODS: frozenset[str] = frozenset(
    [
        "GetSDKVersion",
        "GetControllerIP",
        "GetRobotSN",
        "GetRobotVersion",
        "GetRobotInstallAngle",
        "GetActualJointPosDegree",
        "GetActualJointSpeedsDegree",
        "GetActualJointAccDegree",
        "GetActualTCPPose",
        "GetActualTCPNum",
        "GetActualTCPSpeed",
        "GetActualTCPCompositeSpeed",
        "GetActualToolFlangePose",
        "GetActualWObjNum",
        "GetTargetPayload",
        "GetTCPOffset",
        "GetRobotMotionDone",
        "GetRobotCurJobLineId",
        "GetRobotCurJointsConfig",
        "GetRobotErrorCode",
        "GetRobotEmergencyStopState",
        "GetRobotRealTimeState",
        "GetRobotRealtimeStateSamplePeriod",
        "GetRobotStopOnComDisc",
        "GetSafetyCode",
        "GetSDKComState",
        "GetDI",
        "GetAI",
        "GetAO",
        "GetToolDI",
        "GetToolAI",
    ]
)

MOTION_METHODS: frozenset[str] = frozenset(
    [
        "MoveJ",
        "MoveL",
        "MoveC",
        "MoveCart",
        "ServoJ",
        "ServoCart",
        "ServoJT",
        "ServoJTStart",
        "ServoJTEnd",
        "ServoMoveEnd",
        "MoveTPD",
        "MoveToTPDStart",
        "MoveTrajectoryJ",
        "MoveTrajectoryLA",
        "Circle",
    ]
)

CONTROL_METHODS: frozenset[str] = frozenset(
    [
        "PauseMotion",
        "ResumeMotion",
        "StopMotion",
        "ResetAllError",
        "Mode",
        "DragTeachSwitch",
    ]
)

IO_METHODS: frozenset[str] = frozenset(
    [
        "SetDO",
        "SetAO",
        "SetToolDO",
        "SetToolAO",
    ]
)

ALL_ALLOWED: frozenset[str] = (
    READ_ONLY_METHODS | MOTION_METHODS | CONTROL_METHODS | IO_METHODS
)


def is_motion_method(name: str) -> bool:
    return name in MOTION_METHODS


def is_read_only(name: str) -> bool:
    return name in READ_ONLY_METHODS
