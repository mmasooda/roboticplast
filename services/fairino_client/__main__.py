"""CLI: python -m services.fairino_client --probe [--ip 192.168.58.2]

Read-only status probe against a live FR5. Never moves the robot.
"""

from __future__ import annotations

import argparse
import json
import sys

from .fr5_client import FR5Client, FR5Error


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="FR5 read-only probe (never moves the robot)")
    parser.add_argument("--ip", default="192.168.58.2")
    parser.add_argument("--port", default=20003, type=int)
    parser.add_argument("--probe", action="store_true", help="print snapshot as JSON")
    args = parser.parse_args(argv)

    try:
        with FR5Client(args.ip, args.port) as r:
            info = {
                "sdk_version": r.get_sdk_version(),
                "controller_ip": r.get_controller_ip(),
                "serial": r.get_robot_sn(),
                "joint_positions_deg": r.get_joint_positions_deg(),
                "tcp_pose": r.get_tcp_pose(),
                "error_code": r.get_error_code(),
                "emergency_stop": r.get_emergency_stop(),
                "motion_done": r.get_motion_done(),
            }
            print(json.dumps(info, indent=2))
            return 0
    except FR5Error as exc:
        print(f"FR5 error: {exc}", file=sys.stderr)
        return 2
    except Exception as exc:  # noqa: BLE001
        print(f"probe failed: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
