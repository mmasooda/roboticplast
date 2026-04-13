"""Fairino FR5 native aarch64 client.

This package implements XML-RPC commands (TCP/20003) and realtime UDP state
(TCP/20004) against the Fairino FR controller, re-expressed from the documented
public API so it runs on aarch64 without vendor binary dependencies.
"""

from .fr5_client import FR5Client, FR5Error, RobotState

__all__ = ["FR5Client", "FR5Error", "RobotState"]
