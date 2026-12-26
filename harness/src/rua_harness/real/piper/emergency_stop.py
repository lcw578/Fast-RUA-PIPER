"""Call the native PiPER emergency-stop ROS services."""

import argparse
import json
import time

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger

SERVICES = {
    "left": "/piper_left_ctrl_node/emergency_stop",
    "right": "/piper_right_ctrl_node/emergency_stop",
}


def stop(sides):
    rclpy.init(args=[])
    node = Node("piper_emergency_stop")
    try:
        results = {}
        failures = {}
        for side in sides:
            try:
                client = node.create_client(Trigger, SERVICES[side])
                if not client.wait_for_service(timeout_sec=2.0):
                    raise RuntimeError(f"emergency stop service unavailable for {side}")
                future = client.call_async(Trigger.Request())
                rclpy.spin_until_future_complete(node, future, timeout_sec=2.0)
                if not future.done() or future.exception() is not None:
                    raise RuntimeError(f"emergency stop service failed for {side}")
                response = future.result()
                if not response.success:
                    raise RuntimeError(response.message or f"emergency stop rejected for {side}")
                results[side] = response.message
            except Exception as exc:
                failures[side] = str(exc)
        if failures:
            details = [f"{side}: {failures[side]}" if side in failures else
                       f"{side}: {results[side] or 'stop accepted'}" for side in sides]
            raise RuntimeError("; ".join(details))
        return results
    finally:
        node.destroy_node()
        rclpy.shutdown()


def request_both(node, spin):
    """Send to either available arm immediately, even if its peer is down."""
    waiting = dict(SERVICES)
    clients, pending, results = {}, {}, {}
    deadline = time.monotonic() + 3.
    while len(results) < 2 and time.monotonic() < deadline:
        for side in list(waiting):
            try:
                if side not in clients:
                    clients[side] = node.create_client(Trigger, SERVICES[side])
                if not clients[side].service_is_ready():
                    continue
                pending[side] = clients[side].call_async(Trigger.Request())
            except Exception as exc:
                results[side] = dict(ok=False, message=str(exc))
            del waiting[side]
        for side, future in list(pending.items()):
            if not future.done():
                continue
            try:
                reply = future.result()
                results[side] = dict(ok=reply.success, message=reply.message)
            except Exception as exc:
                results[side] = dict(ok=False, message=str(exc))
            del pending[side]
        if len(results) < 2:
            spin(node, timeout_sec=.01)
    for side in SERVICES:
        results.setdefault(side, dict(ok=False, message="service unavailable" if side in waiting else "timeout"))
    return results


def main():
    parser = argparse.ArgumentParser(description="Send PiPER MotionCtrl_1(0x01, 0, 0) through the running ROS drivers.")
    parser.add_argument("side", choices=("left", "right", "both"))
    parser.add_argument("--json", action="store_true", help="parallel, per-arm receipt for both")
    args = parser.parse_args()
    if args.json:
        if args.side != "both":
            parser.error("--json requires both")
        rclpy.init(args=[])
        node = Node("piper_console_stop")
        try:
            print(json.dumps(request_both(node, rclpy.spin_once)))
        finally:
            node.destroy_node()
            rclpy.shutdown()
        return
    sides = ("left", "right") if args.side == "both" else (args.side,)
    for side, message in stop(sides).items():
        print(f"{side}: {message}")


if __name__ == "__main__":
    main()
