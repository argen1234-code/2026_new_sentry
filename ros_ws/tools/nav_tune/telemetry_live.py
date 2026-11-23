#!/usr/bin/env python3
"""Live MCU telemetry freshness watcher (read-only).

    python3 tools/nav_tune/telemetry_live.py --duration 120

Prints one line per second per topic showing mcu_ts_ms and whether it advanced
since the previous second. Used to reproduce the 2026-11-22 freeze without
moving the robot.
"""

import time

import rclpy
from rclpy.node import Node
from sentry_interfaces.msg import ChassisState, GimbalState, UsbBridgeState


class Watch(Node):
    def __init__(self, duration):
        super().__init__("telemetry_live")
        self.duration = duration
        self.last = {"/usb_bridge/state": None, "/chassis/state": None,
                     "/gimbal/state": None}
        self.prev_tick = dict(self.last)
        self.first_stale = dict(self.last)
        self.t0 = time.monotonic()
        self.done = False
        self.create_subscription(UsbBridgeState, "/usb_bridge/state",
                                 lambda m: self.on("/usb_bridge/state", m), 20)
        self.create_subscription(ChassisState, "/chassis/state",
                                 lambda m: self.on("/chassis/state", m), 20)
        self.create_subscription(GimbalState, "/gimbal/state",
                                 lambda m: self.on("/gimbal/state", m), 20)
        self.create_timer(1.0, self.tick)

    def on(self, topic, msg):
        self.last[topic] = (msg.mcu_ts_ms, time.monotonic())

    def tick(self):
        el = time.monotonic() - self.t0
        parts = [f"t={el:5.1f}s"]
        for topic, cur in self.last.items():
            prev = self.prev_tick[topic]
            if cur is None:
                parts.append(f"{topic}=NO_DATA")
            else:
                changed = prev is None or cur[0] != prev[0]
                age = time.monotonic() - cur[1]
                parts.append(f"{topic.split('/')[-2]}:{cur[0]}{'OK' if changed else 'STALE'}"
                             f"({age:.1f}s)")
                if not changed and self.first_stale[topic] is None:
                    self.first_stale[topic] = el
            self.prev_tick[topic] = cur
        print("  ".join(parts), flush=True)
        if el >= self.duration:
            print("summary: first stale", {k: (round(v, 1) if v else None)
                                           for k, v in self.first_stale.items()},
                  flush=True)
            self.done = True


def main():
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--duration", type=float, default=120.0)
    args = ap.parse_args()
    rclpy.init()
    node = Watch(args.duration)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
