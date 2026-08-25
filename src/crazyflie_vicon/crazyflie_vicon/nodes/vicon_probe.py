"""`ros2 run crazyflie_vicon vicon_probe` -- passive Vicon probe.

Records raw pose + quaternion for a fixed window and reports whether the rigid
body is usable: is it stationary, is its Z axis the right way up, and does the
solver flip between solutions?

No radio, no motors, nothing injected. Uses the SAME yaw convention as the
teleop, deliberately -- a diagnostic that measures a different quantity from
the thing that flies is worse than no diagnostic.

    ros2 run crazyflie_vicon vicon_probe
    ros2 run crazyflie_vicon vicon_probe --ros-args -p duration:=60.0 \\
        -p output:=/tmp/probe.csv
"""

import csv
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node

from crazyflie_vicon.params import MOCAP_PARAMS, declare_args

PROBE_PARAMS = MOCAP_PARAMS + [
    ('duration', 30.0, 'Seconds of pose data to record before reporting.'),
    ('output', 'vicon_probe.csv',
     'Where to write the raw capture. Written relative to the working '
     'directory unless an absolute path is given.'),
]


def yaw_deg(qx, qy, qz, qw):
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.degrees(math.atan2(siny_cosp, cosy_cosp))


def rpy_deg(qx, qy, qz, qw):
    # standard ZYX
    sinr = 2.0 * (qw * qx + qy * qz)
    cosr = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr, cosr)
    sinp = 2.0 * (qw * qy - qz * qx)
    sinp = max(-1.0, min(1.0, sinp))
    pitch = math.asin(sinp)
    return math.degrees(roll), math.degrees(pitch), yaw_deg(qx, qy, qz, qw)


def tilt_deg(qx, qy, qz, qw):
    """Angle between the body's Z axis and Vicon +Z.

    Convention-free: it uses only R[2][2], so no Euler order or roll/pitch sign
    is involved -- and near 180 deg the Euler roll wraps at +/-180, where a
    naive reading looks like plausible noise instead of an inverted rigid body.
    """
    return math.degrees(math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (qx * qx + qy * qy)))))


def stats(v):
    m = sum(v) / len(v)
    sd = math.sqrt(sum((a - m) ** 2 for a in v) / len(v))
    return m, sd, min(v), max(v)


def trimmed_span(v):
    """Span with the outer 1% discarded.

    A solver flip moves the reported ORIGIN as well as the axes, so raw min/max
    reports "MOVING" for a drone that never budged: three flipped frames out of
    7000 once produced a 22 mm z "span" on a stationary drone.
    """
    s = sorted(v)
    k = max(1, len(s) // 100)
    return s[-k] - s[k - 1]


class Probe(Node):
    """Collects PoseStamped samples; all judgement happens after the window."""

    def __init__(self):
        super().__init__('vicon_probe')
        self.args = declare_args(self, PROBE_PARAMS)
        self.rows = []
        self.create_subscription(
            PoseStamped, self.args.topic, self.cb, 10)
        self.get_logger().info(
            f'Recording {self.args.duration:.0f}s from {self.args.topic}')

    def cb(self, msg):
        p, o = msg.pose.position, msg.pose.orientation
        self.rows.append((time.time(),
                          msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
                          p.x, p.y, p.z, o.x, o.y, o.z, o.w))

    def capture(self):
        t0 = time.time()
        while time.time() - t0 < self.args.duration and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
        return self.rows


def write_csv(rows, path):
    with open(path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['recv_t', 'stamp', 'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw',
                    'roll', 'pitch', 'yaw'])
        for r in rows:
            w.writerow(list(r) + list(rpy_deg(*r[5:9])))


def report(rows):
    """Print the verdict. Returns a process exit code."""
    xs = [r[2] for r in rows]
    ys = [r[3] for r in rows]
    zs = [r[4] for r in rows]
    ts = [r[0] for r in rows]
    yaws = [yaw_deg(*r[5:9]) for r in rows]
    rolls = [rpy_deg(*r[5:9])[0] for r in rows]
    pitches = [rpy_deg(*r[5:9])[1] for r in rows]

    dur = ts[-1] - ts[0]
    print("=== VICON PASSIVE PROBE ===")
    print(f"samples {len(rows)} over {dur:.1f}s = {len(rows)/dur:.1f} Hz")
    print()
    print("--- POSITION (is the object stationary?) ---")
    for name, v in (("x", xs), ("y", ys), ("z", zs)):
        m, sd, lo, hi = stats(v)
        print(f"  {name}: mean {m:+.4f} m   sd {sd*1000:6.2f} mm   "
              f"range {(hi-lo)*1000:7.2f} mm")

    span = max(max(xs) - min(xs), max(ys) - min(ys), max(zs) - min(zs))
    rspan = max(trimmed_span(xs), trimmed_span(ys), trimmed_span(zs))
    stationary = rspan < 0.01
    print(f"  -> {'STATIONARY' if stationary else 'MOVING'} "
          f"(robust span {rspan*1000:.1f} mm, raw {span*1000:.1f} mm)")
    if stationary and span > 0.01:
        print("     (raw span inflated by brief outliers -- almost certainly the")
        print("      origin jumping between solver solutions, not real motion)")
    print()

    tilts = [tilt_deg(*r[5:9]) for r in rows]
    mt, sdt, lot, hit = stats(tilts)
    print("--- TEMPLATE Z AXIS vs VICON +Z (convention-free) ---")
    print(f"  tilt: mean {mt:7.2f} deg  sd {sdt:5.2f}  min {lot:7.2f}  max {hit:7.2f}")
    inverted = mt > 90.0
    if inverted:
        print("  *** THE RIGID BODY IS UPSIDE DOWN -- ITS Z AXIS POINTS DOWN ***")
        print(f"  {180.0-mt:.2f} deg off an exact half-turn.")
        print("  Injecting this tells the EKF the drone is inverted, and the")
        print("  attitude controller drives toward that as soon as motors spool.")
        print("  DO NOT FLY. Re-create the rigid body with the drone upright.")
    elif mt > 10.0:
        print(f"  Tilted {mt:.2f} deg. Cross-check against gravity:")
        print("      ros2 run crazyflie_vicon imu_tilt")
    print()
    print("--- ORIENTATION (Euler, for reference only) ---")
    for name, v in (("roll", rolls), ("pitch", pitches), ("yaw", yaws)):
        m, sd, lo, hi = stats(v)
        note = ""
        if name == "roll" and sum(1 for a in v if abs(abs(a)-180) < 5) > len(v)*0.9:
            note = "   <- wraparound at +/-180, not instability"
        print(f"  {name}: mean {m:+8.2f} deg  sd {sd:6.2f}  "
              f"min {lo:+8.2f}  max {hi:+8.2f}{note}")
    print()

    print("--- YAW STEP ANALYSIS (wrapped) ---")
    steps = []
    for i in range(1, len(rows)):
        d = (yaws[i] - yaws[i-1] + 180.0) % 360.0 - 180.0
        gap = ts[i] - ts[i-1]
        steps.append((abs(d), gap, i))
    steps.sort(reverse=True)
    big = [s for s in steps if s[0] > 45.0]
    print(f"  max single-frame yaw step: {steps[0][0]:.2f} deg in "
          f"{steps[0][1]*1000:.2f} ms "
          f"({steps[0][0]/max(steps[0][1],1e-9):.0f} deg/s)")
    print(f"  steps > 45 deg (solver flips): {len(big)}")
    for s in big[:10]:
        i = s[2]
        print(f"     idx {i}: {yaws[i-1]:+8.2f} -> {yaws[i]:+8.2f}  "
              f"({s[0]:.1f} deg in {s[1]*1000:.2f} ms)")
    unw = [yaws[0]]
    for i in range(1, len(yaws)):
        d = (yaws[i] - yaws[i-1] + 180.0) % 360.0 - 180.0
        unw.append(unw[-1] + d)
    print(f"  unwrapped yaw total drift over run: {unw[-1]-unw[0]:+.2f} deg")
    print(f"  unwrapped yaw range: {max(unw)-min(unw):.2f} deg")
    print()

    # Count flip EVENTS, not steps: an out-and-back excursion produces two steps
    # over 45 deg, so raw step counts read double. What matters operationally is
    # how often the solver leaves the dominant solution, and for how long.
    modal = sorted(yaws)[len(yaws)//2]
    off = [i for i, v in enumerate(yaws)
           if abs((v - modal + 180.0) % 360.0 - 180.0) > 20.0]
    events, cur = [], []
    for i in off:
        if cur and i == cur[-1] + 1:
            cur.append(i)
        else:
            if cur:
                events.append(cur)
            cur = [i]
    if cur:
        events.append(cur)

    print("--- VERDICT ---")
    if inverted:
        print("  *** RIGID BODY IS UPSIDE DOWN -- DO NOT FLY ***")
        print(f"  Template Z is {mt:.2f} deg from Vicon +Z, steady (sd {sdt:.2f}).")
        if events:
            alt_t = sum(tilts[i] for e in events for i in e) / sum(len(e) for e in events)
            print(f"  The solver also visits a second solution ({len(events)} times in")
            print(f"  {dur:.0f}s) whose tilt is {alt_t:.2f} deg -- i.e. the UPRIGHT one.")
            print("  So the marker set admits both an upright and an inverted")
            print("  solution: it has a 2-fold symmetry about a horizontal axis.")
            print("  Coplanar markers do this. RAISE ONE MARKER on a stalk so the")
            print("  set is not flat, then delete and re-create the rigid body.")
        else:
            print("  Re-create the rigid body with the drone upright, flat and")
            print("  level, nose along Vicon +X. Delete it first -- editing keeps")
            print("  the old template.")
    elif not stationary:
        print("  Object MOVED during the probe -- rerun with the drone untouched.")
    elif events:
        print("  *** ROTATIONAL AMBIGUITY STILL PRESENT ***")
        print(f"  {len(events)} flip event(s) ({len(big)} steps) on a provably")
        print(f"  stationary object, longest {max(len(e) for e in events)} frame(s).")
        print("  The marker layout still maps onto itself under some rotation.")
    else:
        my, sdy, _, _ = stats(yaws)
        print(f"  No solver flips in {dur:.0f}s. Yaw is stable at {my:+.2f} deg "
              f"(sd {sdy:.2f}).")
        print("  Ambiguity appears FIXED. Remaining question is the CONSTANT offset:")
        print(f"  if the nose is physically on Vicon +X right now, the offset is "
              f"{my:+.2f} deg.")
    return 0


def main(argv=None):
    rclpy.init(args=argv if argv is not None else sys.argv)
    node = Probe()
    try:
        rows = node.capture()
        duration = node.args.duration
        out = node.args.output
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    if len(rows) < 10:
        print(f"FAIL: only {len(rows)} samples in {duration}s")
        return 1

    try:
        write_csv(rows, out)
        print(f"raw capture saved to {out} ({len(rows)} samples)\n")
    except OSError as exc:
        print(f"WARNING: could not save raw capture ({exc})\n")

    return report(rows)


if __name__ == '__main__':
    sys.exit(main())
