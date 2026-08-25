#!/usr/bin/env python3
"""READ-ONLY IMU probe. Connects, logs the raw accelerometer, disconnects.
Sends NO setpoints. Spins NO motors. Injects nothing.

Purpose: gravity is an absolute vertical reference. Vicon reports the rigid
body tilted ~5.4 deg while it sits on the floor. If the IMU agrees, the drone
really is tilted. If the IMU says level, that tilt is baked into the Vicon
rigid-body template -- meaning the template was created in an arbitrary pose,
which is exactly the failure mode that also bakes in a YAW offset.
"""
import math, sys, time
import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.crazyflie.syncLogger import SyncLogger

VICON_TOPIC = "/vicon/crazyflie1/crazyflie1"


def yaw_of(qx, qy, qz, qw):
    return math.degrees(math.atan2(2.0 * (qw * qz + qx * qy),
                                   1.0 - 2.0 * (qy * qy + qz * qz)))


def tilt_of(qx, qy, qz, qw):
    """Angle between the body's reported Z axis and Vicon +Z. Convention-free:
    it uses only R[2][2], so no roll/pitch sign convention is involved."""
    r22 = 1.0 - 2.0 * (qx * qx + qy * qy)
    return math.degrees(math.acos(max(-1.0, min(1.0, r22))))


URI = sys.argv[1] if len(sys.argv) > 1 else "radio://0/80/2M/E7E7E7E701"
N = int(sys.argv[2]) if len(sys.argv) > 2 else 300

cflib.crtp.init_drivers(enable_debug_driver=False)
print(f"[imu] scanning for {URI} ...")
found = cflib.crtp.scan_interfaces()
print(f"[imu] scan saw: {[f[0] for f in found] if found else 'nothing'}")

samples = []
with SyncCrazyflie(URI, cf=Crazyflie(rw_cache="./cache")) as scf:
    print("[imu] connected. NO motors, NO setpoints -- read only.")
    lg = LogConfig(name="acc", period_in_ms=20)
    for v in ("acc.x", "acc.y", "acc.z"):
        lg.add_variable(v, "float")
    with SyncLogger(scf, lg) as logger:
        for _, data, _ in logger:
            samples.append((data["acc.x"], data["acc.y"], data["acc.z"]))
            if len(samples) >= N:
                break
print(f"[imu] disconnected. {len(samples)} samples.")

n = len(samples)
ax = sum(s[0] for s in samples)/n
ay = sum(s[1] for s in samples)/n
az = sum(s[2] for s in samples)/n
mag = math.sqrt(ax*ax + ay*ay + az*az)

def sd(vals, m):
    return math.sqrt(sum((v-m)**2 for v in vals)/len(vals))

print()
print("=== RAW ACCELEROMETER (body frame, g) ===")
print(f"  acc.x {ax:+.4f}  (sd {sd([s[0] for s in samples], ax):.4f})")
print(f"  acc.y {ay:+.4f}  (sd {sd([s[1] for s in samples], ay):.4f})")
print(f"  acc.z {az:+.4f}  (sd {sd([s[2] for s in samples], az):.4f})")
print(f"  |a|   {mag:.4f} g   (should be ~1.00 at rest)")

if abs(mag - 1.0) > 0.15:
    print("  WARNING: |a| far from 1 g -- drone was moving, or accel is uncalibrated.")

# Convention-free: total tilt from vertical. No roll/pitch sign convention used.
tilt = math.degrees(math.acos(max(-1.0, min(1.0, abs(az)/mag))))
# Direction of tilt within the body's horizontal plane (for reference only).
azim = math.degrees(math.atan2(ay, ax))
print()
print("=== TILT FROM VERTICAL (convention-free) ===")
print(f"  IMU says total tilt   : {tilt:.2f} deg   (azimuth in body frame {azim:+.1f} deg)")

# Read Vicon live rather than against a baked-in number. A hard-coded baseline
# goes stale the moment the rigid body is edited, and then this tool reports a
# confident comparison against a figure that no longer exists.
vicon_tilt = vicon_yaw = None
try:
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import PoseStamped

    samples = []

    class _V(Node):
        def __init__(self):
            super().__init__("imu_tilt_vicon")
            self.create_subscription(PoseStamped, VICON_TOPIC, self.cb, 10)

        def cb(self, msg):
            o = msg.pose.orientation
            samples.append((o.x, o.y, o.z, o.w))

    rclpy.init()
    _n = _V()
    _t0 = time.time()
    while time.time() - _t0 < 3.0:
        rclpy.spin_once(_n, timeout_sec=0.05)
    _n.destroy_node()
    rclpy.shutdown()

    if samples:
        # Median-ish: drop frames far from the modal yaw so a one-frame solver
        # flip cannot drag the average.
        yaws = [yaw_of(*q) for q in samples]
        ref = sorted(yaws)[len(yaws) // 2]
        keep = [q for q, y in zip(samples, yaws)
                if abs((y - ref + 180.0) % 360.0 - 180.0) < 20.0]
        tilts = [tilt_of(*q) for q in keep]
        vicon_tilt = sum(tilts) / len(tilts)
        vicon_yaw = ref
        dropped = len(samples) - len(keep)
        print(f"  VICON says total tilt : {vicon_tilt:.2f} deg   "
              f"(yaw {vicon_yaw:+.2f}, {len(keep)} frames"
              f"{f', {dropped} flipped frames dropped' if dropped else ''})")
        print(f"  disagreement          : {abs(tilt - vicon_tilt):.2f} deg")
    else:
        print("  VICON: no frames received -- is the rigid body tracked?")
except Exception as exc:
    print(f"  VICON: could not read live tilt ({exc})")

print()
print("=== VERDICT ===")
if vicon_tilt is None:
    print("  No live Vicon comparison available; only the IMU figure above is valid.")
elif abs(tilt - vicon_tilt) < 1.5:
    print(f"  IMU and Vicon AGREE to {abs(tilt - vicon_tilt):.2f} deg at this heading.")
    print("  -> No orientation-template tilt is visible from THIS heading.")
    print("  -> Not proof on its own: a template and a world tilt can partly")
    print("     cancel at one heading. Confirm with tilt_origin_check.py, which")
    print("     turns the drone and separates the two.")
elif tilt < 2.0:
    print(f"  IMU says the drone is essentially LEVEL ({tilt:.2f} deg); Vicon")
    print(f"  says it is tilted {vicon_tilt:.2f} deg.")
    print("  -> That tilt is BAKED INTO the Vicon rigid body, not physical.")
    print("  -> The act that bakes in a tilt also bakes in the YAW zero, so")
    print("     expect a constant yaw offset from the same cause.")
    print("  -> Quantify both with tilt_origin_check.py.")
else:
    print(f"  IMU ({tilt:.2f} deg) and Vicon ({vicon_tilt:.2f} deg) disagree and")
    print("  neither is level. The drone is not sitting flat, so this comparison")
    print("  cannot be cleanly attributed. Re-run on a known-flat surface.")
