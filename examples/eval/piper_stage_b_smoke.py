"""Stage B free-space PiPER smoke test.

The script is intentionally explicit. It sends no command unless the caller
sets ALLOW_MOTION=1 and passes the arm to test.
"""

import argparse
import os
from pathlib import Path

from rua_harness.real.piper.calibration import ARCHIVE, selected_profile
from rua_harness.real.piper.client import ObserverClient
from rua_harness.real.piper.evaluation import operator_stop


def main():
    parser = argparse.ArgumentParser(description="PiPER Stage B free-space smoke test")
    parser.add_argument("--arm", choices=("left", "right"), required=True)
    data_default = Path(os.environ.get(
        "FAST_RUA_PIPER_DATA", Path(__file__).resolve().parents[5] / "fast_rua_piper_data"
    ))
    parser.add_argument("--data", type=Path, default=data_default)
    parser.add_argument("--config", type=Path)
    parser.add_argument("--with-gripper", action="store_true",
                        help="also issue open then close after the ±3 cm move")
    args = parser.parse_args()

    if os.environ.get("ALLOW_MOTION") != "1":
        parser.error("set ALLOW_MOTION=1 before running the Stage B hardware smoke test")

    config = args.config
    if config is None:
        selected_profile(args.data)
        config = args.data / ARCHIVE

    try:
        with ObserverClient(config=config, robot=True, arms_only=True, allow_motion=True) as source:
            initial = source.call("state")
            print(f"initial {args.arm}: {initial['arms'][args.arm]['tcp']}")
            up = source.call("goto", (args.arm,), {"by": (0.0, 0.0, 0.03)})
            print(f"up: {up}")
            down = source.call("goto", (args.arm,), {"by": (0.0, 0.0, -0.03)})
            print(f"down: {down}")
            homed = source.call("home", (args.arm,), {})
            print(f"home: {homed}")
            if args.with_gripper:
                opened = source.call("gripper", (args.arm, "open"), {})
                print(f"open: {opened}")
                closed = source.call("gripper", (args.arm, "close"), {})
                print(f"close: {closed}")
                opened = source.call("gripper", (args.arm, "open"), {})
                print(f"open: {opened}")
    except KeyboardInterrupt:
        operator_stop()
        raise


if __name__ == "__main__":
    main()
