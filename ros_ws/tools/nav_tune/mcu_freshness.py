#!/usr/bin/env python3
"""Check MCU telemetry freshness in a recording (read-only).

    python3 tools/nav_tune/mcu_freshness.py ~/bags/lab1121_nav_1542

For /usb_bridge/state (mcu_ts_ms, rx_frames), /chassis/state (mcu_ts_ms, seq)
and /gimbal/state (mcu_ts_ms) reports: message count and rate, the first time
the payload stops changing, how long it stays frozen, and mcu_ts gaps.
2026-11-22: both lab_1121 recordings froze ~1-2 s in while the robot still
drove; rc_takeover_guard reads the frozen status, so this must be visible.
"""

import argparse

import rosbag2_py
from rclpy.serialization import deserialize_message
from sentry_interfaces.msg import ChassisState, GimbalState, UsbBridgeState

TOPICS = ["/usb_bridge/state", "/chassis/state", "/gimbal/state"]


def load(bag):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="sqlite3"),
           rosbag2_py.ConverterOptions("cdr", "cdr"))
    r.set_filter(rosbag2_py.StorageFilter(topics=TOPICS))
    rows = {t: [] for t in TOPICS}
    while r.has_next():
        topic, data, ts = r.read_next()
        t = ts * 1e-9
        if topic == "/usb_bridge/state":
            m = deserialize_message(data, UsbBridgeState)
            rows[topic].append((t, m.mcu_ts_ms, m.rx_frames, m.link_online))
        elif topic == "/chassis/state":
            m = deserialize_message(data, ChassisState)
            rows[topic].append((t, m.mcu_ts_ms, m.seq, True))
        else:
            m = deserialize_message(data, GimbalState)
            rows[topic].append((t, m.mcu_ts_ms, m.enc_yaw_udeg, bool(m.host_active)))
    for v in rows.values():
        v.sort(key=lambda x: x[0])
    return rows


def analyze(name, rows):
    if not rows:
        print(f"{name:20s} no messages")
        return
    t0 = rows[0][0]
    # Last index where the payload (mcu_ts + counter) changed.
    last_change = 0
    for i in range(1, len(rows)):
        if rows[i][1] != rows[i - 1][1] or rows[i][2] != rows[i - 1][2]:
            last_change = i
    frozen = last_change < len(rows) - 1
    freeze_t = rows[last_change][0] - t0
    dur = rows[-1][0] - rows[last_change][0]
    rate = (last_change + 1) / max(rows[last_change][0] - t0, 1e-9)
    # mcu_ts gaps before the freeze
    gaps = []
    for a, b in zip(rows[:last_change + 1], rows[1:last_change + 1]):
        dt = b[0] - a[0]
        if dt > 0.5:
            gaps.append((round(a[0] - t0, 1), round(dt, 1)))
    status = (f"FROZEN at t={freeze_t:.1f}s for {dur:.1f}s "
              f"(mcu_ts={rows[last_change][1]}, counter={rows[last_change][2]})"
              if frozen else "fresh to end")
    print(f"{name:20s} n={len(rows):5d} {rate:5.1f} Hz  {status}"
          + (f"  gaps>0.5s {gaps[:4]}" if gaps else ""))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    args = ap.parse_args()
    rows = load(args.bag)
    print(f"bag {args.bag}")
    for t in TOPICS:
        analyze(t, rows[t])


if __name__ == "__main__":
    main()
