"""`ros2 run crazyflie_vicon imu_tilt` -- cross-check Vicon's tilt against gravity.

READ-ONLY. Connects, logs the raw accelerometer, disconnects. Sends NO
setpoints. Spins NO motors. Injects nothing.

Gravity is an absolute vertical reference. If Vicon reports the rigid body
tilted while it sits on the floor and the IMU agrees, the drone really is
tilted. If the IMU says level, that tilt is baked into the Vicon rigid-body
template -- which is exactly the failure mode that also bakes in a YAW offset.

    ros2 run crazyflie_vicon imu_tilt
    ros2 run crazyflie_vicon imu_tilt --ros-args -p samples:=600
"""

import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node

from crazyflie_vicon.params import DEFAULT_URI, MOCAP_PARAMS, declare_args

IMU_PARAMS = MOCAP_PARAMS + [
    ('uri', DEFAULT_URI, 'Crazyradio URI of the drone.'),
    ('samples', 300, 'Number of accelerometer samples to average.'),
    ('vicon_secs', 3.0,
     'Seconds of Vicon frames to average for the comparison.'),
    ('cache', './cache', 'cflib rw_cache directory.'),
]


def yaw_of(qx, qy, qz, qw):
    return math.degrees(math.atan2(2.0 * (qw * qz + qx * qy),
                                   1.0 - 2.0 * (qy * qy + qz * qz)))


def tilt_of(qx, qy, qz, qw):
    """Angle between the body's reported Z axis and Vicon +Z. Convention-free:
    it uses only R[2][2], so no roll/pitch sign convention is involved."""
    r22 = 1.0 - 2.0 * (qx * qx + qy * qy)
    return math.degrees(math.acos(max(-1.0, min(1.0, r22))))


def sd(vals, m):
    return math.sqrt(sum((v - m) ** 2 for v in vals) / len(vals))


class ImuTilt(Node):
    """Holds the Vicon half. The IMU half needs no ROS at all."""

    def __init__(self):
        super().__init__('imu_tilt')
        self.args = declare_args(self, IMU_PARAMS)
        self.quats = []
        self.create_subscription(PoseStamped, self.args.topic, self.cb, 10)

    def cb(self, msg):
        o = msg.pose.orientation
        self.quats.append((o.x, o.y, o.z, o.w))

    def collect_vicon(self, secs):
        t0 = time.time()
        while time.time() - t0 < secs and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
        return self.quats


def read_imu(uri, n, cache):
    """Average the accelerometer over n samples. Returns the sample list."""
    import cflib.crtp
    from cflib.crazyflie import Crazyflie
    from cflib.crazyflie.log import LogConfig
    from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
    from cflib.crazyflie.syncLogger import SyncLogger

    cflib.crtp.init_drivers(enable_debug_driver=False)
    print(f"[imu] scanning for {uri} ...")
    found = cflib.crtp.scan_interfaces()
    print(f"[imu] scan saw: {[f[0] for f in found] if found else 'nothing'}")

    samples = []
    with SyncCrazyflie(uri, cf=Crazyflie(rw_cache=cache)) as scf:
        print("[imu] connected. NO motors, NO setpoints -- read only.")
        lg = LogConfig(name="acc", period_in_ms=20)
        for v in ("acc.x", "acc.y", "acc.z"):
            lg.add_variable(v, "float")
        with SyncLogger(scf, lg) as logger:
            for _, data, _ in logger:
                samples.append((data["acc.x"], data["acc.y"], data["acc.z"]))
                if len(samples) >= n:
                    break
    print(f"[imu] disconnected. {len(samples)} samples.")
    return samples


def report(samples, quats):
    n = len(samples)
    ax = sum(s[0] for s in samples) / n
    ay = sum(s[1] for s in samples) / n
    az = sum(s[2] for s in samples) / n
    mag = math.sqrt(ax * ax + ay * ay + az * az)

    print()
    print("=== RAW ACCELEROMETER (body frame, g) ===")
    print(f"  acc.x {ax:+.4f}  (sd {sd([s[0] for s in samples], ax):.4f})")
    print(f"  acc.y {ay:+.4f}  (sd {sd([s[1] for s in samples], ay):.4f})")
    print(f"  acc.z {az:+.4f}  (sd {sd([s[2] for s in samples], az):.4f})")
    print(f"  |a|   {mag:.4f} g   (should be ~1.00 at rest)")
    if abs(mag - 1.0) > 0.15:
        print("  WARNING: |a| far from 1 g -- drone was moving, or accel is "
              "uncalibrated.")

    # Convention-free: total tilt from vertical. No roll/pitch sign used.
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, abs(az) / mag))))
    azim = math.degrees(math.atan2(ay, ax))
    print()
    print("=== TILT FROM VERTICAL (convention-free) ===")
    print(f"  IMU says total tilt   : {tilt:.2f} deg   "
          f"(azimuth in body frame {azim:+.1f} deg)")

    # Read Vicon live rather than against a baked-in number. A hard-coded
    # baseline goes stale the moment the rigid body is edited, and then this
    # tool reports a confident comparison against a figure that no longer
    # exists.
    vicon_tilt = None
    if quats:
        # Median-ish: drop frames far from the modal yaw so a one-frame solver
        # flip cannot drag the average.
        yaws = [yaw_of(*q) for q in quats]
        ref = sorted(yaws)[len(yaws) // 2]
        keep = [q for q, y in zip(quats, yaws)
                if abs((y - ref + 180.0) % 360.0 - 180.0) < 20.0]
        tilts = [tilt_of(*q) for q in keep]
        vicon_tilt = sum(tilts) / len(tilts)
        dropped = len(quats) - len(keep)
        print(f"  VICON says total tilt : {vicon_tilt:.2f} deg   "
              f"(yaw {ref:+.2f}, {len(keep)} frames"
              f"{f', {dropped} flipped frames dropped' if dropped else ''})")
        print(f"  disagreement          : {abs(tilt - vicon_tilt):.2f} deg")
    else:
        print("  VICON: no frames received -- is the rigid body tracked?")

    print()
    print("=== VERDICT ===")
    if vicon_tilt is None:
        print("  No live Vicon comparison available; only the IMU figure above "
              "is valid.")
    elif abs(tilt - vicon_tilt) < 1.5:
        print(f"  IMU and Vicon AGREE to {abs(tilt - vicon_tilt):.2f} deg at "
              f"this heading.")
        print("  -> No orientation-template tilt is visible from THIS heading.")
        print("  -> Not proof on its own: a template and a world tilt can partly")
        print("     cancel at one heading. Confirm with the tool that turns the")
        print("     drone and separates the two:")
        print("       ros2 run crazyflie_vicon tilt_origin_check")
    elif tilt < 2.0:
        print(f"  IMU says the drone is essentially LEVEL ({tilt:.2f} deg); Vicon")
        print(f"  says it is tilted {vicon_tilt:.2f} deg.")
        print("  -> That tilt is BAKED INTO the Vicon rigid body, not physical.")
        print("  -> The act that bakes in a tilt also bakes in the YAW zero, so")
        print("     expect a constant yaw offset from the same cause.")
        print("  -> Quantify both with:")
        print("       ros2 run crazyflie_vicon tilt_origin_check")
    else:
        print(f"  IMU ({tilt:.2f} deg) and Vicon ({vicon_tilt:.2f} deg) disagree "
              f"and")
        print("  neither is level. The drone is not sitting flat, so this "
              "comparison")
        print("  cannot be cleanly attributed. Re-run on a known-flat surface.")
    return 0


def main(argv=None):
    rclpy.init(args=argv if argv is not None else sys.argv)
    node = ImuTilt()
    args = node.args
    try:
        try:
            samples = read_imu(args.uri, args.samples, args.cache)
        except Exception as exc:
            print(f"[imu] could not read the accelerometer ({exc}).")
            print("      Radio busy? Try: ros2 run crazyflie_vicon radio_doctor")
            return 1
        if not samples:
            print("[imu] no accelerometer samples.")
            return 1
        quats = node.collect_vicon(args.vicon_secs)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return report(samples, quats)


if __name__ == '__main__':
    sys.exit(main())
