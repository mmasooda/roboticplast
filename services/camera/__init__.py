"""Minimal RealSense D435i camera service — JPEG snapshots + FastAPI endpoint.

Runs as its own process; orchestrator and UI pull frames over HTTP.
No ROS 2 dependency — OpenCV over V4L2 direct from the device.
"""

from .camera_service import app as camera_app

__all__ = ["camera_app"]
