#!/usr/bin/env python3
"""cam_watch.py - watch the six Lucid camera topics and log state changes.

Once per second, prints one line per camera:
  WAITING  - no frame received since cam_watch started (or since --reset)
  <N> Hz   - frames arriving
  DROP     - frames were arriving, then stopped for --drop-after seconds

Every state change is appended to cam_events.csv (next to this script by
default) with a timestamp, so launch cycles can be reviewed afterwards.

Usage (in a sourced ROS2 terminal):
  python3 cam_watch.py
  python3 cam_watch.py --topic-fmt /arenacam{n}/image_raw   # different topic name
  python3 cam_watch.py --cams 1 2 3 --drop-after 3

Press Enter at any time to mark a new cycle: all cameras reset to WAITING and
a CYCLE event is logged. Ctrl+C to quit.
"""
import argparse
import csv
import os
import select
import sys
import time
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image

HERE = os.path.dirname(os.path.abspath(__file__))


def now_iso():
    return datetime.now().isoformat(timespec="milliseconds")


class CamWatch(Node):
    def __init__(self, args):
        super().__init__("cam_watch")
        self.args = args
        self.cams = args.cams
        self.count = {c: 0 for c in self.cams}       # frames in current 1 s window
        self.last_rx = {c: None for c in self.cams}  # monotonic time of last frame
        self.state = {c: "WAITING" for c in self.cams}
        self.cycle = 0
        self.cycle_start = time.monotonic()

        # Best-effort subscriber is compatible with the driver's reliable
        # publisher and never back-pressures it. raw=True skips deserializing
        # the image, so watching six cameras stays cheap.
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST, depth=5)
        for c in self.cams:
            topic = args.topic_fmt.format(n=c)
            self.create_subscription(Image, topic, self._make_cb(c), qos, raw=True)

        new_file = not os.path.exists(args.csv)
        self.csv_f = open(args.csv, "a", newline="")
        self.csv_w = csv.writer(self.csv_f)
        if new_file:
            self.csv_w.writerow(["timestamp", "cycle", "secs_since_cycle", "camera", "event", "detail"])
        self.log_event("-", "WATCH_START", "topics=" + args.topic_fmt)

        self.create_timer(1.0, self.tick)

    def _make_cb(self, c):
        def cb(_msg):
            self.count[c] += 1
            self.last_rx[c] = time.monotonic()
        return cb

    def log_event(self, cam, event, detail=""):
        t = time.monotonic() - self.cycle_start
        self.csv_w.writerow([now_iso(), self.cycle, f"{t:.1f}", cam, event, detail])
        self.csv_f.flush()

    def new_cycle(self):
        self.cycle += 1
        self.cycle_start = time.monotonic()
        for c in self.cams:
            self.state[c] = "WAITING"
            self.last_rx[c] = None
            self.count[c] = 0
        self.log_event("-", "CYCLE", f"cycle {self.cycle} started")

    def tick(self):
        # Enter key marks a new cycle.
        if select.select([sys.stdin], [], [], 0)[0]:
            sys.stdin.readline()
            self.new_cycle()

        now = time.monotonic()
        parts = []
        for c in self.cams:
            hz = self.count[c]
            self.count[c] = 0
            prev = self.state[c]
            if self.last_rx[c] is None:
                new = "WAITING"
            elif now - self.last_rx[c] > self.args.drop_after:
                new = "DROP"
            else:
                new = "OK"

            if new != prev:
                if prev == "WAITING" and new == "OK":
                    self.log_event(f"cam{c}", "FIRST_FRAME")
                elif new == "DROP":
                    self.log_event(f"cam{c}", "DROP", f"no frames for >{self.args.drop_after}s")
                elif prev == "DROP" and new == "OK":
                    self.log_event(f"cam{c}", "RECOVER")
                self.state[c] = new

            shown = f"{hz:>3d} Hz" if new == "OK" else new
            parts.append(f"cam{c}: {shown:<7}")

        t = now - self.cycle_start
        print(f"[{datetime.now():%H:%M:%S}] cyc {self.cycle} +{t:5.0f}s  " + "  ".join(parts),
              flush=True)

    def close(self):
        self.log_event("-", "WATCH_STOP")
        self.csv_f.close()


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--cams", type=int, nargs="+", default=[1, 2, 3, 4, 5, 6])
    p.add_argument("--topic-fmt", default="/arenacam{n}/images",
                   help="topic pattern, {n} = camera number (default: %(default)s)")
    p.add_argument("--drop-after", type=float, default=2.0,
                   help="seconds without frames before a running camera counts as DROP")
    p.add_argument("--csv", default=os.path.join(HERE, "cam_events.csv"))
    args = p.parse_args()

    rclpy.init()
    node = CamWatch(args)
    print(f"Watching {[args.topic_fmt.format(n=c) for c in args.cams]}")
    print(f"Events -> {args.csv}   (Enter = new cycle, Ctrl+C = quit)")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
