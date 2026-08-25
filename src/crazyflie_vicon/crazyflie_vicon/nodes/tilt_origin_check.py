"""`ros2 run crazyflie_vicon tilt_origin_check` -- why is the drone tilted?

Vicon can report the drone tilted while its own accelerometer says it is level.
There are TWO causes with the same symptom and DIFFERENT fixes, and this tool
tells them apart:

  A) RIGID-BODY TEMPLATE MISALIGNED  -> re-create the rigid body
  B) VICON WORLD FRAME NOT LEVEL     -> re-run the ground-plane calibration

The maths, and the reason the discriminator is decisive, are in
crazyflie_vicon/tilt_analysis.py. This module is only the capture half.

    ros2 run crazyflie_vicon tilt_origin_check
    ros2 run crazyflie_vicon tilt_origin_check --ros-args -p duration:=90.0

Leave the drone FLAT ON THE FLOOR on ONE spot and spin it in place through
several headings, holding each still for a few seconds. It stops on its own
once it has enough. No radio, no motors, passive Vicon only.
"""

import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node

from crazyflie_vicon import tilt_analysis as TA
from crazyflie_vicon.params import MOCAP_PARAMS, declare_args

TILT_PARAMS = MOCAP_PARAMS + [
    ('duration', 60.0,
     'Maximum seconds to record. Recording stops early once enough distinct '
     'headings have been captured.'),
    ('output', '',
     'Where to write the raw capture. Empty means auto-name it '
     'tilt_capture_<unix-time>.csv in the working directory.'),
]


class TiltProbe(Node):
    def __init__(self):
        super().__init__('tilt_origin_check')
        self.args = declare_args(self, TILT_PARAMS)
        self.rows = []
        self.create_subscription(PoseStamped, self.args.topic, self.cb, 10)

    def cb(self, msg):
        p, o = msg.pose.position, msg.pose.orientation
        self.rows.append((time.time(), p.x, p.y, p.z,
                          o.x, o.y, o.z, o.w,
                          TA.yaw_deg(o.x, o.y, o.z, o.w)))

    def capture(self):
        """Record until we have enough distinct headings, or time runs out."""
        dur = self.args.duration
        t0 = time.time()
        next_status = 0.0
        done = False

        while time.time() - t0 < dur and not done and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.02)
            now = time.time() - t0
            if now < next_status or len(self.rows) < 20:
                continue
            next_status = now + 0.5

            # segment() is O(n), so re-running it every half second on the
            # whole capture is cheap -- and it guarantees the live readout is
            # the same computation as the final verdict, not a lookalike.
            snapshot = list(self.rows)
            segs = TA.segment(snapshot)
            # Count DISTINCT headings, not raw segments: setting the drone back
            # down at a heading it already visited adds nothing, and stopping
            # on such a repeat is how the first real run ended up inconclusive.
            heads = [{"yaw": TA.mean_ang([r[8] for r in s]),
                      "dur": s[-1][0] - s[0][0]} for s in segs]
            uniq = TA.distinct_headings(heads) if heads else []
            ys = [h["yaw"] for h in uniq]
            sep = max((abs((a - b + 180.0) % 360.0 - 180.0)
                       for a in ys for b in ys), default=0.0)

            cur_still = 0.0
            if segs and snapshot[-1][0] - segs[-1][-1][0] < 0.15:
                cur_still = segs[-1][-1][0] - segs[-1][0][0]
            state = f"STILL {cur_still:4.1f}s" if cur_still > 0 else "MOVING    "
            print(f"  [{now:5.1f}s] yaw {snapshot[-1][8]:+7.1f}  {state}  "
                  f"captured {len(uniq)}/{TA.NEED_PLACEMENTS} distinct headings  "
                  f"spread {sep:5.1f} deg", flush=True)

            if len(uniq) >= TA.NEED_PLACEMENTS and sep >= TA.MIN_YAW_SEP:
                print(f"\n  Enough data -- {len(uniq)} distinct headings, "
                      f"{sep:.0f} deg apart. Stopping early.")
                done = True

        return self.rows, t0


def banner(topic, dur):
    print("=" * 72)
    print("TILT ORIGIN CHECK -- passive Vicon, no radio, no motors")
    print("=" * 72)
    print(f"Recording up to {dur:.0f} s from {topic}")
    print()
    print("  Leave the drone FLAT ON THE FLOOR, on ONE spot. Spin it in place")
    print("  about the vertical axis -- like turning a compass needle. Do not")
    print("  lift or tip it.")
    print()
    print(f"  {TA.NEED_PLACEMENTS} headings, roughly 90 deg apart (N/E/S/W). "
          f"Hold each")
    print(f"  still, hands OFF, for ~{TA.MIN_STILL_S + 2:.0f} s. Then turn to "
          f"the next.")
    print()
    print("  The live line below tells you what the tool currently sees, and")
    print("  it stops on its own as soon as it has enough. START TURNING NOW.")
    print()


def main(argv=None):
    rclpy.init(args=argv if argv is not None else sys.argv)
    node = TiltProbe()
    banner(node.args.topic, node.args.duration)
    try:
        rows, t0 = node.capture()
        out = node.args.output or f"tilt_capture_{int(t0)}.csv"
    except KeyboardInterrupt:
        rows, out = list(node.rows), node.args.output or "tilt_capture.csv"
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    # Always keep the raw capture. Re-analysis must never cost another run of
    # the operator's time.
    try:
        with open(out, "w") as f:
            f.write("t,x,y,z,qx,qy,qz,qw,yaw\n")
            for r in rows:
                f.write(",".join(repr(v) for v in r) + "\n")
        print(f"\n  raw capture saved to {out} ({len(rows)} samples)")
    except OSError as exc:
        print(f"\n  WARNING: could not save raw capture ({exc})")

    if len(rows) < 100:
        print(f"\nFAIL: only {len(rows)} samples. Is the rigid body tracked?")
        return 1

    return TA.analyse(rows)[0]


if __name__ == '__main__':
    sys.exit(main())
