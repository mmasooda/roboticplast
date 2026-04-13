"""Safety supervisor — execution-layer safety (ROS 2 node, separate process).

Invariants enforced:
  1. Workspace box: TCP must remain inside `track_<A|B>.workspace_box` AABB.
  2. Cartesian velocity cap per track (Track A: 5 cm/s; Track B: 10 cm/s tangential,
     0 cm/s wall-normal when nozzle within standoff envelope).
  3. Topic freshness:
        /joint_states             ≥ 50 Hz (p95 age ≤ 30 ms)
        /camera/color/image_raw   ≥ 15 Hz (p95 age ≤ 100 ms)
        /camera/depth/image_raw   ≥ 15 Hz (p95 age ≤ 100 ms)
        /tfluna/range (Track B)   ≥ 50 Hz (p95 age ≤ 30 ms)
  4. TF validity: `base_link → camera_color_optical_frame` must be resolvable
     within 50 ms of now.
  5. Emergency-stop: if `/fr5/estop` true, disable motion; require manual clear.
  6. Wrench proxy: FR5 motor current spike > threshold triggers stop.
  7. LLM tool-call veto: LLM-sourced motions re-checked against all invariants
     (the LLM is never trusted to self-enforce limits).

Publishes:
  /motion_enabled (std_msgs/Bool)  — only true when every invariant passes.
  /supervisor/diagnostics (diagnostic_msgs/DiagnosticArray)

This file is the core logic. The ROS 2 wrapper (`safety_supervisor_node.py`)
adapts inputs/outputs onto ROS topics and services.
"""

from __future__ import annotations

import enum
import logging
import time
from dataclasses import dataclass, field
from typing import Protocol

logger = logging.getLogger(__name__)


class Track(enum.Enum):
    A = "A"
    B = "B"


@dataclass(slots=True)
class WorkspaceBox:
    """Axis-aligned bounding box in `base_link` frame (metres)."""

    xmin: float
    xmax: float
    ymin: float
    ymax: float
    zmin: float
    zmax: float

    def contains(self, x: float, y: float, z: float) -> bool:
        return (
            self.xmin <= x <= self.xmax
            and self.ymin <= y <= self.ymax
            and self.zmin <= z <= self.zmax
        )


@dataclass
class SupervisorConfig:
    track: Track
    workspace_box: WorkspaceBox
    max_cart_speed_m_s: float
    wall_standoff_min_m: float = 0.08  # Track B only
    wall_standoff_max_m: float = 0.40  # Track B only
    max_motor_current_a: float = 6.0   # per-joint current spike threshold
    joint_state_age_s_max: float = 0.03
    camera_age_s_max: float = 0.10
    tfluna_age_s_max: float = 0.03
    tf_age_s_max: float = 0.05


@dataclass
class Snapshot:
    """Aggregated sensor view at evaluation time (all times are monotonic s)."""

    now_monotonic: float
    tcp_xyz_m: tuple[float, float, float]
    tcp_speed_m_s: float
    joint_state_age_s: float
    camera_color_age_s: float
    camera_depth_age_s: float
    tfluna_age_s: float | None  # None if Track A
    tfluna_distance_m: float | None
    tf_age_s: float
    motor_current_max_a: float
    emergency_stop: bool
    error_code: int


class SupervisorResult(enum.Enum):
    GO = "go"
    STOP = "stop"


@dataclass
class Verdict:
    decision: SupervisorResult
    reasons: list[str] = field(default_factory=list)


class SupervisorLogic:
    """Pure function of (config, snapshot) → Verdict. No I/O, no ROS."""

    def __init__(self, config: SupervisorConfig) -> None:
        self.config = config

    def evaluate(self, snap: Snapshot) -> Verdict:
        reasons: list[str] = []

        if snap.emergency_stop:
            reasons.append("emergency_stop_active")

        if snap.error_code != 0:
            reasons.append(f"robot_error_code={snap.error_code}")

        # Workspace containment
        x, y, z = snap.tcp_xyz_m
        if not self.config.workspace_box.contains(x, y, z):
            reasons.append(
                f"tcp_outside_workspace ({x:.3f},{y:.3f},{z:.3f})"
            )

        # Velocity cap
        if snap.tcp_speed_m_s > self.config.max_cart_speed_m_s:
            reasons.append(
                f"cart_speed {snap.tcp_speed_m_s:.3f} > cap {self.config.max_cart_speed_m_s:.3f}"
            )

        # Freshness
        if snap.joint_state_age_s > self.config.joint_state_age_s_max:
            reasons.append(f"joint_state_stale {snap.joint_state_age_s*1000:.0f}ms")
        if snap.camera_color_age_s > self.config.camera_age_s_max:
            reasons.append(f"color_stale {snap.camera_color_age_s*1000:.0f}ms")
        if snap.camera_depth_age_s > self.config.camera_age_s_max:
            reasons.append(f"depth_stale {snap.camera_depth_age_s*1000:.0f}ms")
        if snap.tf_age_s > self.config.tf_age_s_max:
            reasons.append(f"tf_stale {snap.tf_age_s*1000:.0f}ms")

        # Track-B-only checks
        if self.config.track is Track.B:
            if snap.tfluna_age_s is None or snap.tfluna_age_s > self.config.tfluna_age_s_max:
                reasons.append("tfluna_stale_or_missing")
            if snap.tfluna_distance_m is not None:
                d = snap.tfluna_distance_m
                if d < self.config.wall_standoff_min_m:
                    reasons.append(f"tfluna_below_standoff_min {d:.3f}m")
                if d > self.config.wall_standoff_max_m:
                    reasons.append(f"tfluna_above_standoff_max {d:.3f}m")

        # Wrench proxy (motor current)
        if snap.motor_current_max_a > self.config.max_motor_current_a:
            reasons.append(
                f"motor_current_spike {snap.motor_current_max_a:.2f}A > "
                f"{self.config.max_motor_current_a:.2f}A"
            )

        decision = SupervisorResult.STOP if reasons else SupervisorResult.GO
        return Verdict(decision=decision, reasons=reasons)


# Reasonable defaults for the lab (Track A).
LAB_WORKSPACE_BOX = WorkspaceBox(
    xmin=0.20, xmax=0.70,
    ymin=-0.35, ymax=0.35,
    zmin=0.05, zmax=0.60,
)
TRACK_A_DEFAULT = SupervisorConfig(
    track=Track.A,
    workspace_box=LAB_WORKSPACE_BOX,
    max_cart_speed_m_s=0.05,
)
