#!/usr/bin/env python3
"""
crazyflie_vicon_teleop.py
=========================

Keyboard teleoperation of a Crazyflie 2.x whose state estimate is fed by a
Vicon motion-capture system instead of a Flow Deck.

    Radio URI : radio://0/80/2M/E7E7E7E701
    Mocap     : ROS 2 geometry_msgs/PoseStamped on /vicon/crazyflie1/crazyflie1

------------------------------------------------------------------------------
READ THIS BEFORE YOU ARM MOTORS
------------------------------------------------------------------------------

1.  A QUADROTOR HAS 4 CONTROLLABLE DEGREES OF FREEDOM, NOT 6.
    Four rotors give you one thrust magnitude and three body torques. Roll and
    pitch are *slaved* to horizontal acceleration -- you cannot hold a position
    and independently choose a pitch angle. So this script gives you:

      POSITION mode  : x, y, z, yaw          <- the 4 you actually want
      ATTITUDE mode  : roll, pitch, yawrate, thrust  <- manual, no position hold

    You "reach" 6DOF only in the sense that roll/pitch are transiently
    commanded by the position controller to produce x/y motion. If someone told
    you a Crazyflie is a 6DOF-controllable platform, they were wrong.

2.  MOCAP IS NOT A DROP-IN FLOW DECK REPLACEMENT -- IT IS BETTER AND MORE
    FRAGILE. A Flow Deck fails soft (drift). Mocap fails hard: one occluded
    marker for 300 ms and the EKF's position innovation explodes. Every safety
    feature in this file exists because of that asymmetry. Do not delete them.

3.  FRAME CONTRACT (you confirmed this; verify it anyway with --check):
      * Units: METERS
      * World: ENU-style, Z UP, right-handed
      * Rigid-body X axis points out the FRONT of the Crazyflie (between the
        two front arms, direction of the "forward" marker)
      * Quaternion is (x, y, z, w) in the same world frame
    If the rigid body's X axis is not the drone's forward, the EKF's yaw is
    wrong, and the drone will fly a lateral command as a diagonal, then spin
    up and hit a wall. This is the #1 cause of mocap Crazyflie crashes.

4.  FIRST FLIGHT PROTOCOL. Do not skip these:
      a. python3 crazyflie_vicon_teleop.py --check         (no radio, no motors)
         Pick the drone up by hand. Confirm +X forward, +Y left, +Z up, and
         that yaw increases when you rotate counter-clockwise viewed from above.
      b. python3 crazyflie_vicon_teleop.py --no-fly
         Connects the radio, feeds the EKF, but never spins a motor. Watch the
         "EKF vs Vicon" divergence number. It should settle < 5 cm.
      c. Remove the propellers. Run for real. Confirm keys change the setpoint
         and the motors respond in the direction you expect.
      d. Props on, tether or net, low ceiling (--max-z 0.8), fly.

------------------------------------------------------------------------------
CONTROLS
------------------------------------------------------------------------------
  T           Take off to --hover-z
  H           HOLD AT 2 FT -- the panic button. Latching.
              * In flight: freezes x/y/yaw where the drone is RIGHT NOW and
                drives altitude to the hold altitude (default 2 ft / 0.610 m).
                All movement keys are IGNORED until you press H again.
              * On the ground: takes off and hovers at the hold altitude.
              * Press H again to release and get manual control back.
              * L (land) and SPACE (e-stop) always override hold.
              Altitude is set with --hold-ft 2.0 (or --hold-z in metres).
  B           Fly a SQUARE, 3 ft sides (--square-ft), centred on where the
              drone is when you press it. Autonomous: movement keys are ignored
              for the duration, yaw is frozen, altitude is held.
              Press B (or C) again to abort; H, L and SPACE also override it.
              Refused if the shape does not fit inside the geofence -- fly to
              the middle of the volume first.
  C           Fly a CIRCLE, 1.5 ft radius (--circle-ft), same rules as B.
              Also centred on the drone: it flies out along a radius, round,
              and back to the middle. The nose does NOT follow the circle.
  L           Land (controlled descent)
  SPACE       EMERGENCY STOP -- cuts motors instantly. The drone WILL fall.
  M           Toggle POSITION <-> ATTITUDE mode (only while landed/idle)
  ESC / Ctrl-C  Quit (lands first if flying)

  POSITION mode (setpoint moves in the drone's body frame):
    W / S       forward / back
    A / D       left / right
    R / F       up / down
    Q / E       yaw left (CCW) / yaw right (CW)
    LSHIFT      hold for 2x speed
    Z           re-center setpoint onto the drone's current Vicon position

  ATTITUDE mode (RAW -- you are the only controller, no position hold):
    W / S       pitch forward / back
    A / D       roll left / right
    Q / E       yaw rate left / right
    R / F       thrust up / down    (thrust decays toward hover when idle)

------------------------------------------------------------------------------
WHAT THIS DOES *NOT* DO -- know the edges of your tool
------------------------------------------------------------------------------
  * No trajectory generation. Setpoints step at 50 Hz with a rate limit; this
    is fine for slow teleop and wrong for aggressive flight. Use the high-level
    commander or a Mellinger/trajectory setup for anything fast.
  * The B/C shapes are that same rate-limited setpoint walk, not a planned
    trajectory: no velocity or acceleration feed-forward. A square's corners
    are velocity STEPS, so the drone rounds and overshoots each one -- which is
    exactly why the shape must fit the geofence with clearance to spare. If you
    need the corners crisp, you need the high-level commander, not a faster
    --pattern-speed.
  * No multi-drone support. One URI, one rigid body. Adding a second drone means
    a second radio address AND checking your radio's packet budget.
  * The yaw sign convention on the CRTP position setpoint has changed across
    firmware versions. If the drone yaws the wrong way, use --yaw-sign -1.
    Verify it with props OFF before you trust it.
  * Latency stats are only meaningful if the Vicon PC and this laptop are
    clock-synced (NTP/PTP). A constant ~50 ms "latency" that never varies is
    clock skew, not network delay.
  * The 100 Hz Vicon stream is downsampled to 50 Hz for injection. Pushing all
    100 Hz plus 50 Hz setpoints plus logging will start dropping CRTP packets
    on a shared radio. Raise EXTPOSE_HZ only after measuring.

------------------------------------------------------------------------------
DEPENDENCIES
------------------------------------------------------------------------------
  pip install cflib
  pygame is optional (auto-falls back to a raw-terminal backend)
  ROS 2 (rclpy, geometry_msgs) must be sourced in the shell you run this from.

------------------------------------------------------------------------------
USAGE
------------------------------------------------------------------------------
  python3 crazyflie_vicon_teleop.py --check
  python3 crazyflie_vicon_teleop.py --no-fly
  python3 crazyflie_vicon_teleop.py
  python3 crazyflie_vicon_teleop.py --uri radio://0/80/2M/E7E7E7E701 \
      --topic /vicon/crazyflie1/crazyflie1 --hover-z 0.6 \
      --bounds -1.2 1.2 -1.2 1.2 0.05 1.5

  # autonomous shapes: take off, fly it, land, quit
  python3 crazyflie_vicon_teleop.py --pattern square
  python3 crazyflie_vicon_teleop.py --pattern circle --laps 2
  python3 crazyflie_vicon_teleop.py --pattern square --square-ft 4 \
      --pattern-speed 0.15
"""

from __future__ import annotations

import argparse
import math
import os
import statistics
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass

# ==============================================================================
# CONFIGURATION DEFAULTS
# ==============================================================================

# Bump this on every edit. Printed at startup so "which version am I actually
# running?" is never a guess -- a question that has already cost us one debug
# cycle chasing a bug that was fixed in a file sitting on another machine.
REVISION = "r14 2026-08-25  (square/circle patterns with progress gating; r13 + selfcheck instance attrs, flip-latch, orientation watchdog, upright gate)"

DEFAULT_URI = "radio://0/80/2M/E7E7E7E701"
DEFAULT_TOPIC = "/vicon/crazyflie1/crazyflie1"

# The control path is metric end to end, because the firmware, the EKF, and
# Vicon all are. Feet appear only at the CLI and in the status readout, converted
# exactly once. Mixing units inside a control loop is how you lose vehicles.
M_PER_FT = 0.3048
DEFAULT_HOLD_FT = 2.0      # the "hold at 2 feet" button

CONTROL_HZ = 50.0          # setpoint transmit rate
EXTPOSE_HZ = 50.0          # mocap -> EKF injection rate (keep <= 100 on 2M radio)
MOCAP_EXPECTED_HZ = 100.0  # what Vicon should be publishing at

# --- Safety thresholds --------------------------------------------------------
MIN_FLIP_DEG = 45.0        # smallest yaw step treated as a mocap solver flip
FLIP_GAP_CAP_S = 0.05      # rate test never divides by a longer gap than this.
                           # Without the cap the filter LATCHES: once a frame is
                           # rejected the reference stops advancing, the gap
                           # grows, and ~130 ms later the same 90 deg flip
                           # implies only ~700 deg/s and gets ACCEPTED. The EKF
                           # then receives a permanently 90 deg-wrong yaw, which
                           # rotates the position loop -- the exact spiral this
                           # filter exists to prevent.
PREARM_TILT_DEG = 30.0     # reported tilt from vertical, on the ground, above
                           # which we refuse to arm. A steady-but-inverted
                           # rigid body passes every flip test ever written.
QUAT_DEAD_S = 0.50         # orientation rejected continuously this long while
                           # flying -> auto-land. Sustained rejection means the
                           # solver has settled into a wrong solution and we are
                           # silently on position-only injection, i.e. gyro-only
                           # EKF yaw. Survivable briefly, not indefinitely.
MOCAP_STALE_S = 0.15       # no fresh pose for this long while flying -> land
MOCAP_DEAD_S = 0.40        # no fresh pose for this long while flying -> cut motors
EKF_DIVERGE_M = 0.35       # onboard estimate vs Vicon truth mismatch -> land
EKF_DIVERGE_HOLD_S = 0.30  # ...sustained for this long (rejects single bad frames)
BATT_WARN_V = 3.40
BATT_LAND_V = 3.20
LEASH_M = 0.45             # setpoint may never be further than this from the drone

# Two-stage geofence, same philosophy as the mocap watchdog: escalate, don't
# jump straight to cutting motors. A drone 30 cm outside the box at 0.6 m is
# better served by landing than by being dropped.
GEOFENCE_MARGIN_M = 0.30   # soft bounds + this -> auto-LAND
GEOFENCE_KILL_M = 0.80     # soft bounds + this -> cut motors

# Default flight volume, AUTO-CENTRED on the drone's position at startup.
# A fixed box around the Vicon origin is wrong whenever the origin sits at a
# corner of the capture space -- the drone is then "out of bounds" while still
# on the floor. Centring on the measured position makes the default correct
# regardless of where whoever calibrated Vicon decided to put (0,0,0).
DEFAULT_VOLUME = (2.0, 2.0, 1.20)   # width(x) m, depth(y) m, ceiling(z) m

# --- Motion rates -------------------------------------------------------------
POS_SPEED_MS = 0.45        # setpoint translation speed, m/s
POS_CLIMB_MS = 0.35        # setpoint climb speed, m/s
YAW_RATE_DPS = 70.0        # setpoint yaw rate, deg/s
TURBO = 2.0

ATT_MAX_ANGLE_DEG = 12.0
ATT_YAWRATE_DPS = 120.0
ATT_THRUST_HOVER = 38000
ATT_THRUST_MIN = 10001
ATT_THRUST_MAX = 55000
ATT_THRUST_STEP = 12000    # per second

# ---- autonomous shapes (the B and C keys) ------------------------------------
# Sizes are in FEET because that is how the flight volume is measured with a
# tape; they are converted once, in main(), like the hold altitude.
PATTERN_SIDE_FT = 3.0        # square side length, feet
PATTERN_RADIUS_FT = 1.5      # circle radius, feet
PATTERN_SPEED_MS = 0.25      # speed along the shape, m/s. Deliberately below
                             # POS_SPEED_MS so the setpoint slew limit never
                             # binds and the shape is the only thing shaping
                             # the motion.
PATTERN_TRACK_TOL_M = 0.20   # path stops advancing past this tracking error
PATTERN_STALL_S = 3.0        # ...stopped this long -> abandon the shape, hover
PATTERN_FENCE_PAD_M = 0.15   # shape must fit the geofence with this to spare
PATTERN_SETTLE_S = 2.0       # --pattern hovers this long after takeoff first
# (key, shape). One table, read by both the key handler and the message that
# tells the operator which key stops it -- deriving the letter from the shape
# name instead printed "press S to abort" for a square bound to B.
PATTERN_KEYS = (("b", "square"), ("c", "circle"))

TAKEOFF_CLIMB_MS = 0.35
LAND_DESCENT_MS = 0.30
LAND_CUTOFF_Z = 0.09       # below this during landing, cut motors

# EKF convergence gate before takeoff is permitted
KALMAN_VAR_THRESHOLD = 0.001
KALMAN_CONVERGE_WINDOW = 10

# ==============================================================================
# ROS 2 / VICON SOURCE
# ==============================================================================
# The monitoring logic below (rate, latency, dropout accounting) is carried over
# from vicon_pose_subscriber.py. It is not decoration: `healthy()` is what the
# control loop uses to decide whether it is safe to keep flying.

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from geometry_msgs.msg import PoseStamped
    ROS_AVAILABLE = True
    _ROS_IMPORT_ERROR = None
except Exception as exc:  # pragma: no cover - environment dependent
    ROS_AVAILABLE = False
    _ROS_IMPORT_ERROR = exc
    Node = object  # type: ignore


def diagnose_ros_import_failure() -> str:
    """
    Turn an rclpy ImportError into the actual root cause.

    "Source your setup.bash" is the wrong advice most of the time. The common
    failures are distinguishable, and telling someone to re-source when their
    interpreter is the problem sends them down a dead end.
    """
    import glob as _glob
    err = str(_ROS_IMPORT_ERROR)
    mine = f"{sys.version_info.major}.{sys.version_info.minor}"
    distro = os.environ.get("ROS_DISTRO")
    lines = [f"rclpy/geometry_msgs unavailable: {err}", ""]

    if "_rclpy_pybind11" in err or "C extension" in err:
        required = None
        if distro:
            for c in sorted(_glob.glob(f"/opt/ros/{distro}/lib/python3.*")):
                tag = os.path.basename(c)
                if tag.startswith("python3."):
                    required = tag[len("python"):]
                    break
        lines += [
            "ROOT CAUSE: Python version mismatch, NOT a missing source.",
            f"  ROS 2 {distro or '?'} compiled its C extensions for Python "
            f"{required or '?'}.",
            f"  You are running Python {mine} ({sys.executable}).",
            "",
        ]
        if os.environ.get("CONDA_PREFIX") or "conda" in sys.executable:
            lines += [
                "Anaconda is active and is shadowing the system Python. Fix:",
                "  conda deactivate",
                "  conda config --set auto_activate_base false",
                "  exec bash -l",
                "  source /opt/ros/%s/setup.bash" % (distro or "humble"),
            ]
        else:
            lines += [
                "Use the system interpreter explicitly:",
                "  /usr/bin/python3 crazyflie_vicon_teleop.py",
            ]
    elif not distro:
        lines += [
            "ROOT CAUSE: ROS 2 is not sourced in this shell.",
            "  source /opt/ros/humble/setup.bash",
            "  source ~/your_ws/install/setup.bash",
        ]
    elif sys.prefix != sys.base_prefix:
        lines += [
            "ROOT CAUSE: you are in a virtualenv that cannot see system packages.",
            "  /usr/bin/python3 -m venv --system-site-packages ~/cfenv",
            "  source ~/cfenv/bin/activate && pip install cflib pygame",
        ]
    else:
        lines += ["Run 'python3 check_setup.py' for a full diagnosis."]

    lines += ["", "Full diagnosis: python3 check_setup.py"]
    return "\n".join(lines)


@dataclass
class Pose:
    """One mocap sample, already in the Crazyflie's expected convention."""
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    qx: float = 0.0
    qy: float = 0.0
    qz: float = 0.0
    qw: float = 1.0
    stamp: float = 0.0        # header stamp, seconds
    recv_time: float = 0.0    # local wall clock at receive
    quat_ok: bool = True      # False if the orientation failed a sanity check

    @property
    def yaw_rad(self) -> float:
        """Yaw about +Z from the quaternion (ENU, right-handed)."""
        siny_cosp = 2.0 * (self.qw * self.qz + self.qx * self.qy)
        cosy_cosp = 1.0 - 2.0 * (self.qy * self.qy + self.qz * self.qz)
        return math.atan2(siny_cosp, cosy_cosp)

    @property
    def yaw_deg(self) -> float:
        return math.degrees(self.yaw_rad)


class ViconSource(Node):
    """
    Thread-safe latest-pose holder + link health monitor.

    QoS note: a BEST_EFFORT subscription matches both BEST_EFFORT and RELIABLE
    publishers, so this is the permissive choice. If you see zero messages, the
    problem is the topic name or the ROS_DOMAIN_ID, not the QoS.
    """

    def __init__(self, topic: str, expected_hz: float,
                 max_yaw_rate_dps: float = 720.0):
        super().__init__("crazyflie_vicon_teleop")

        self.topic = topic
        self._init_state(expected_hz, max_yaw_rate_dps)

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,  # depth 1: we only ever want the newest pose
        )
        self.sub = self.create_subscription(
            PoseStamped, topic, self.position_callback, qos
        )
        self.start_wall = time.time()
        self.get_logger().info(
            f"Subscribed to {topic} (expecting ~{expected_hz:.0f} Hz)"
        )

    def _init_state(self, expected_hz: float, max_yaw_rate_dps: float = 720.0):
        """
        All non-ROS state, in one place.

        Separated from __init__ so tests can build a ViconSource without a ROS
        graph and still get EXACTLY the fields the real object has. The tests
        used to initialise these by hand, which meant every new field silently
        desynchronised the test double from the real class -- the same trap that
        hid the self.vicon.age() bug.
        """
        self.expected_period = 1.0 / expected_hz
        self.dropout_threshold = 2.0 * self.expected_period
        self._rate_calibrated = False

        window = max(int(expected_hz), 50)
        self.recv_times = deque(maxlen=window)
        self.latencies = deque(maxlen=window)

        self.total_messages = 0
        self.total_dropouts = 0
        self.max_dropout_s = 0.0
        self.last_recv_time = None

        self._lock = threading.Lock()
        self._latest: Pose | None = None
        self._unit_warned = False

        # Orientation sanity. A rotationally symmetric marker layout gives the
        # mocap solver two valid answers for the rigid body, and it will swap
        # between them -- a 180 deg yaw step in a single 4 ms frame, i.e.
        # ~43,000 deg/s, which no Crazyflie does. Feeding such a quaternion to
        # the EKF inverts the frame the position controller corrects in, so the
        # loop pushes the wrong way and the drone spirals outward.
        self.max_yaw_rate_dps = max_yaw_rate_dps
        self._last_yaw = None
        self._last_yaw_t = None
        # When the orientation was last USABLE. Distinct from pose age: the
        # position can be perfectly healthy while the quaternion is garbage,
        # and that combination injects position-only, leaving EKF yaw on the
        # gyro alone. supervise() lands on this.
        self._last_quat_ok_t = None
        self.total_yaw_rejects = 0
        self.max_yaw_rate_seen = 0.0
        self._yaw_warned = False

    # -- callback -------------------------------------------------------------
    def position_callback(self, msg):
        now = time.time()

        p = Pose(
            x=msg.pose.position.x,
            y=msg.pose.position.y,
            z=msg.pose.position.z,
            qx=msg.pose.orientation.x,
            qy=msg.pose.orientation.y,
            qz=msg.pose.orientation.z,
            qw=msg.pose.orientation.w,
            stamp=msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
            recv_time=now,
        )

        # Unit sanity: a Crazyflie flying in a room is never 100 m from origin.
        # If it is, someone is publishing millimetres and the drone will be
        # commanded to fly through a wall at full tilt.
        if not self._unit_warned and max(abs(p.x), abs(p.y), abs(p.z)) > 100.0:
            self._unit_warned = True
            self.get_logger().error(
                "Pose magnitude > 100 -- this stream looks like MILLIMETRES, "
                "not metres. DO NOT FLY. Fix the publisher or add a /1000 scale."
            )

        # Quaternion sanity: an unnormalised or zero quat silently corrupts the
        # EKF's attitude update.
        n = math.sqrt(p.qx**2 + p.qy**2 + p.qz**2 + p.qw**2)
        if n < 1e-6:
            self.get_logger().warn("Zero-norm quaternion received; frame dropped.")
            return
        if abs(n - 1.0) > 1e-3:
            p.qx, p.qy, p.qz, p.qw = p.qx / n, p.qy / n, p.qz / n, p.qw / n

        # ---- orientation sanity check ---------------------------------------
        yaw = p.yaw_deg
        if self._last_yaw is not None and self._last_yaw_t is not None:
            gap = now - self._last_yaw_t
            if gap > 1e-6:
                d = abs((yaw - self._last_yaw + 180.0) % 360.0 - 180.0)
                # Cap the divisor. While frames are being rejected the
                # reference deliberately does not advance, so `gap` grows
                # without bound and the implied rate falls below threshold --
                # which would let a persistent flip in through the back door.
                rate = d / min(gap, FLIP_GAP_CAP_S)
                self.max_yaw_rate_seen = max(self.max_yaw_rate_seen, rate)
                # BOTH conditions, deliberately:
                #   * absolute jump > MIN_FLIP_DEG -- a solver flip is ~180 deg;
                #     ordinary tracking jitter is a degree or two and no drone
                #     rotates 45 deg inside one frame.
                #   * rate > threshold -- so a genuine fast rotation observed
                #     across a long dropout gap is not mistaken for a flip.
                # Rate alone is far too twitchy at 240 Hz, where a benign 4 deg
                # of jitter over 4 ms already implies ~1000 deg/s.
                if d > MIN_FLIP_DEG and rate > self.max_yaw_rate_dps:
                    # Physically impossible -- treat the orientation as invalid
                    # but KEEP the position, which stays continuous through
                    # these solver flips.
                    p.quat_ok = False
                    self.total_yaw_rejects += 1
                    if not self._yaw_warned:
                        self._yaw_warned = True
                        self.get_logger().error(
                            f"Yaw jumped {d:.0f} deg in {gap*1000:.1f} ms "
                            f"({rate:.0f} deg/s). The mocap rigid body is "
                            f"rotationally AMBIGUOUS -- Tracker is switching "
                            f"between two solutions. Quaternion rejected; "
                            f"position still used. Fix the marker layout.")
        if p.quat_ok:
            self._last_yaw = yaw
            self._last_yaw_t = now
            self._last_quat_ok_t = now

        # Latency. Accept a small negative value: when the publisher runs on
        # this same machine the stamp can land a hair ahead of our read, and
        # discarding those made the latency readout show a flat 0 ms.
        latency = now - p.stamp
        if -0.05 < latency < 1.0:
            self.latencies.append(max(0.0, latency))

        if self.last_recv_time is not None:
            gap = now - self.last_recv_time
            if gap > self.dropout_threshold:
                self.total_dropouts += 1
                self.max_dropout_s = max(self.max_dropout_s, gap)

        self.recv_times.append(now)
        self.last_recv_time = now
        self.total_messages += 1

        with self._lock:
            self._latest = p

    # -- accessors ------------------------------------------------------------
    def latest(self) -> Pose | None:
        with self._lock:
            return self._latest

    def age(self) -> float:
        """Seconds since the last pose. Large number if we never got one."""
        with self._lock:
            p = self._latest
        return 1e9 if p is None else (time.time() - p.recv_time)

    def quat_age(self) -> float:
        """Seconds since the orientation was last usable.

        Deliberately NOT the same as age(): a solver that has latched onto a
        mirrored solution keeps delivering fresh, low-latency, perfectly
        continuous POSITION while every quaternion fails the flip test. To the
        position watchdog that looks completely healthy.
        """
        # Read without the lock, matching how the callback writes it: a single
        # float rebind is atomic under the GIL, and being one frame stale is
        # meaningless against a 500 ms threshold. Taking the lock here would
        # imply a synchronisation that the write side does not honour.
        t = self._last_quat_ok_t
        return 1e9 if t is None else (time.time() - t)

    def rate_hz(self) -> float:
        if len(self.recv_times) < 2:
            return 0.0
        span = self.recv_times[-1] - self.recv_times[0]
        return (len(self.recv_times) - 1) / span if span > 0 else 0.0

    def calibrate_rate(self, measured_hz: float):
        """
        Set the dropout threshold from the rate we ACTUALLY observe.

        Otherwise --expected-hz is a footgun: leave it at 100 while Vicon runs
        at 240 and the threshold sits at 20 ms against a real 4.2 ms period, so
        a gap has to be nearly 5 frames long before it registers. Occlusions
        show up first as short gaps, which is exactly what you'd stop seeing.
        """
        if measured_hz < 1.0:
            return
        self.expected_period = 1.0 / measured_hz
        self.dropout_threshold = 2.0 * self.expected_period
        self._rate_calibrated = True
        self.get_logger().info(
            f"Dropout threshold auto-calibrated to "
            f"{self.dropout_threshold*1000:.1f} ms (measured {measured_hz:.1f} Hz)")

    def latency_ms(self) -> float | None:
        if not self.latencies:
            return None
        return statistics.median(self.latencies) * 1000.0

    def health_line(self) -> str:
        lat = self.latency_ms()
        lat_s = f"{lat:.0f}ms" if lat is not None else "n/a"
        yj = (f" YAWFLIP={self.total_yaw_rejects}"
              if self.total_yaw_rejects else "")
        return (
            f"mocap {self.rate_hz():5.1f}Hz age={self.age()*1000:5.1f}ms "
            f"lat={lat_s} drops={self.total_dropouts}{yj}"
        )


class ViconThread:
    """Runs rclpy's executor on a background thread so the control loop owns main."""

    def __init__(self, topic: str, expected_hz: float,
                 max_yaw_rate_dps: float = 720.0):
        if not ROS_AVAILABLE:
            raise RuntimeError(diagnose_ros_import_failure())
        rclpy.init(args=None)
        self.node = ViconSource(topic, expected_hz, max_yaw_rate_dps)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._spin, daemon=True, name="vicon")
        self._thread.start()

    def _spin(self):
        while not self._stop.is_set() and rclpy.ok():
            rclpy.spin_once(self.node, timeout_sec=0.05)

    # Delegation to the node. Without these, every `self.vicon.age()` in the
    # control loop is an AttributeError that only fires once you are already
    # connected and armed -- the worst possible time to discover it.
    def latest(self) -> "Pose | None":
        return self.node.latest()

    def age(self) -> float:
        return self.node.age()

    def quat_age(self) -> float:
        return self.node.quat_age()

    def rate_hz(self) -> float:
        return self.node.rate_hz()

    def latency_ms(self):
        return self.node.latency_ms()

    def health_line(self) -> str:
        return self.node.health_line()

    def wait_for_first_pose(self, timeout=10.0) -> bool:
        deadline = time.time() + timeout
        while time.time() < deadline:
            if self.node.latest() is not None:
                return True
            time.sleep(0.05)
        return False

    def shutdown(self):
        self._stop.set()
        self._thread.join(timeout=2.0)
        try:
            self.node.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass


# ==============================================================================
# KEYBOARD BACKENDS
# ==============================================================================

KEYS = ["w", "s", "a", "d", "q", "e", "r", "f",
        "t", "l", "m", "z", "h", "b", "c", "space", "shift", "esc"]


class KeyboardBase:
    def poll(self) -> None: ...
    def held(self, key: str) -> bool: ...
    def pressed(self, key: str) -> bool:
        """Edge-triggered: True once per press."""
        ...
    def close(self) -> None: ...
    name = "base"


class PygameKeyboard(KeyboardBase):
    """
    True key-down/key-up. Release a key and motion stops immediately.
    Requires a display; the small window must have focus to receive keys.
    """
    name = "pygame"

    def __init__(self):
        import pygame  # noqa
        self.pygame = pygame
        os.environ.setdefault("SDL_VIDEO_WINDOW_POS", "40,40")
        pygame.init()
        pygame.display.set_mode((520, 200))
        pygame.display.set_caption("Crazyflie teleop -- keep this window focused")
        pygame.key.set_repeat(0)
        self._map = {
            "w": pygame.K_w, "s": pygame.K_s, "a": pygame.K_a, "d": pygame.K_d,
            "q": pygame.K_q, "e": pygame.K_e, "r": pygame.K_r, "f": pygame.K_f,
            "t": pygame.K_t, "l": pygame.K_l, "m": pygame.K_m, "z": pygame.K_z,
            "h": pygame.K_h, "b": pygame.K_b, "c": pygame.K_c,
            "space": pygame.K_SPACE, "shift": pygame.K_LSHIFT, "esc": pygame.K_ESCAPE,
        }
        self._edges: set[str] = set()
        self._quit = False

    def poll(self):
        self._edges.clear()
        rev = {v: k for k, v in self._map.items()}
        for ev in self.pygame.event.get():
            if ev.type == self.pygame.QUIT:
                self._quit = True
            elif ev.type == self.pygame.KEYDOWN and ev.key in rev:
                self._edges.add(rev[ev.key])
        self._state = self.pygame.key.get_pressed()

    def held(self, key):
        st = getattr(self, "_state", None)
        return bool(st[self._map[key]]) if st is not None else False

    def pressed(self, key):
        return key in self._edges

    @property
    def window_closed(self):
        return self._quit

    def close(self):
        try:
            self.pygame.quit()
        except Exception:
            pass


class TermiosKeyboard(KeyboardBase):
    """
    Headless/SSH fallback. A terminal gives no key-release events, so a held key
    arrives as an autorepeat stream. We treat a key as "held" for HOLD_DECAY
    seconds after the last repeat. Consequence: motion coasts ~0.25 s after you
    let go. That is a real handling difference -- fly slower on this backend.
    """
    name = "termios"
    HOLD_DECAY = 0.25

    def __init__(self):
        import termios, tty, select  # noqa
        self.termios, self.tty, self.select = termios, tty, select
        self.fd = sys.stdin.fileno()
        if not os.isatty(self.fd):
            raise RuntimeError("stdin is not a TTY; no keyboard backend available.")
        self._old = termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)
        self._last: dict[str, float] = {}
        self._edges: set[str] = set()

    def poll(self):
        self._edges.clear()
        now = time.time()
        while self.select.select([sys.stdin], [], [], 0)[0]:
            ch = sys.stdin.read(1)
            key = None
            if ch == " ":
                key = "space"
            elif ch == "\x1b":
                # Arrow/function keys are ESC-prefixed sequences. Drain them so
                # pressing an arrow key does not read as "quit".
                seq = ""
                while self.select.select([sys.stdin], [], [], 0.002)[0]:
                    seq += sys.stdin.read(1)
                key = "esc" if seq == "" else None
            elif ch == "\x03":
                raise KeyboardInterrupt
            elif ch.isalpha():
                key = ch.lower()
                if ch.isupper():
                    self._last["shift"] = now
            if key:
                if now - self._last.get(key, 0.0) > self.HOLD_DECAY * 2:
                    self._edges.add(key)
                self._last[key] = now

    def held(self, key):
        return (time.time() - self._last.get(key, 0.0)) < self.HOLD_DECAY

    def pressed(self, key):
        return key in self._edges

    window_closed = False

    def close(self):
        try:
            self.termios.tcsetattr(self.fd, self.termios.TCSADRAIN, self._old)
        except Exception:
            pass


def make_keyboard(force: str | None = None) -> KeyboardBase:
    if force == "termios":
        return TermiosKeyboard()
    if force == "pygame":
        return PygameKeyboard()
    has_display = bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))
    if has_display:
        try:
            kb = PygameKeyboard()
            print("[kb] pygame backend -- keep the teleop window focused.")
            return kb
        except Exception as exc:
            print(f"[kb] pygame unavailable ({exc}); falling back to terminal.")
    kb = TermiosKeyboard()
    print("[kb] terminal raw backend -- motion coasts ~0.25s after key release.")
    return kb


# ==============================================================================
# CRAZYFLIE TELEOP
# ==============================================================================

# Imported lazily so that --check (frame verification) works on a machine with
# ROS but no cflib, and so an import error surfaces as a clear message rather
# than a traceback before argparse has even run.
try:
    import cflib.crtp
    from cflib.crazyflie import Crazyflie
    from cflib.crazyflie.log import LogConfig
    from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
    CFLIB_AVAILABLE = True
    _CFLIB_IMPORT_ERROR = None
except Exception as exc:  # pragma: no cover
    CFLIB_AVAILABLE = False
    _CFLIB_IMPORT_ERROR = exc
    SyncCrazyflie = object  # type: ignore


def _arm(cf, do_arm: bool) -> bool:
    """
    Send an arming request across cflib/firmware generations.

    Newer cflib exposes cf.supervisor.send_arming_request and deprecates
    cf.platform.send_arming_request. Firmware below CRTP v12 has no supervisor
    subsystem and requires no arming step at all. Returns True if a request was
    actually delivered.
    """
    import warnings
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        for holder in ("supervisor", "platform"):
            svc = getattr(cf, holder, None)
            fn = getattr(svc, "send_arming_request", None) if svc else None
            if fn is None:
                continue
            try:
                fn(do_arm)
                return True
            except Exception:
                continue
    return False


def prepare_radio() -> None:
    """
    Best-effort: release any kernel driver holding the Crazyradio.

    cflib calls set_configuration(1), which libusb rejects with EBUSY if any
    interface of the device is claimed. On Ubuntu the claimant is normally
    ModemManager, which probes every new USB device. Detaching first turns a
    hard failure into a successful connect.

    Deliberately scoped to Bitcraze vendor IDs only. Detaching kernel drivers
    from arbitrary USB hardware is not something a flight script should be
    doing, and a bug here would be worse than the problem it solves.
    """
    try:
        import usb.core
    except Exception:
        return
    for vid, pid in ((0x1915, 0x7777), (0x1915, 0x7778), (0x1915, 0x0101)):
        try:
            for dev in usb.core.find(find_all=True, idVendor=vid, idProduct=pid):
                try:
                    cfg = dev.get_active_configuration()
                except Exception:
                    continue
                for intf in cfg:
                    i = intf.bInterfaceNumber
                    try:
                        if dev.is_kernel_driver_active(i):
                            dev.detach_kernel_driver(i)
                            print(f"[cf] detached kernel driver from "
                                  f"{vid:04x}:{pid:04x} interface {i}")
                    except Exception:
                        pass  # no permission or not supported; cflib will report
        except Exception:
            continue


def diagnose_radio_failure(exc: Exception, uri: str) -> str:
    """Turn a cflib link error into the specific remedy, by errno."""
    msg = str(exc)
    L = ["", "=" * 70, f"RADIO CONNECT FAILED: {msg.splitlines()[0]}", "=" * 70]

    if "Errno 16" in msg or "Resource busy" in msg:
        L += [
            "errno 16 = EBUSY. libusb OPENED the device, then found its",
            "interfaces already claimed. This is NOT a permissions problem --",
            "permissions would be errno 13. Something else holds the radio.",
            "",
            "Remedies, in order:",
            "  1. Close cfclient and any other terminal running this script.",
            "     ps aux | grep -Ei 'cfclient|teleop' | grep -v grep",
            "  2. sudo systemctl stop ModemManager      # then retry",
            "  3. Physically unplug and replug the dongle.",
            "  4. python3 radio_doctor.py --fix",
        ]
    elif "Errno 13" in msg or "denied" in msg.lower():
        L += [
            "errno 13 = EACCES. This IS a udev/permissions problem.",
            "  sudo bash setup_crazyradio_ubuntu.sh",
            "  # then UNPLUG/REPLUG the dongle and start a NEW login session",
        ]
    elif "Errno 19" in msg or "No such device" in msg:
        L += ["errno 19 = ENODEV. The dongle vanished. Reseat it."]
    elif "Cannot find" in msg or "no driver" in msg.lower():
        L += [
            "No radio interface matched the URI.",
            f"  Is the dongle plugged into THIS machine?  lsusb | grep 1915",
            f"  URI in use: {uri}",
        ]
    else:
        L += ["Run: python3 radio_doctor.py"]

    L += ["=" * 70]
    return "\n".join(L)


class State:
    IDLE = "IDLE"
    TAKEOFF = "TAKEOFF"
    FLYING = "FLYING"
    LANDING = "LANDING"
    STOPPED = "STOPPED"


class Mode:
    POSITION = "POSITION"
    ATTITUDE = "ATTITUDE"


@dataclass
class Bounds:
    xmin: float = -1.2
    xmax: float = 1.2
    ymin: float = -1.2
    ymax: float = 1.2
    zmin: float = 0.05
    zmax: float = 1.50

    def clamp(self, x, y, z):
        return (min(max(x, self.xmin), self.xmax),
                min(max(y, self.ymin), self.ymax),
                min(max(z, self.zmin), self.zmax))

    def outside(self, x, y, z, margin=0.0):
        # NOTE: no lower margin on z. The floor is at z~0 and zmin is a setpoint
        # floor, not a violation -- a drone sitting on the ground is inside the
        # volume, it is just below the minimum commanded altitude.
        return not (self.xmin - margin <= x <= self.xmax + margin and
                    self.ymin - margin <= y <= self.ymax + margin and
                    z <= self.zmax + margin)

    def outside_hard(self, x, y, z):
        return self.outside(x, y, z, GEOFENCE_MARGIN_M)

    def outside_kill(self, x, y, z):
        return self.outside(x, y, z, GEOFENCE_KILL_M)

    @classmethod
    def centered_on(cls, x, y, w, d, h, zmin=0.05):
        return cls(x - w / 2.0, x + w / 2.0,
                   y - d / 2.0, y + d / 2.0, zmin, h)

    def describe(self) -> str:
        return (f"x[{self.xmin:+.2f},{self.xmax:+.2f}] "
                f"y[{self.ymin:+.2f},{self.ymax:+.2f}] "
                f"z[{self.zmin:.2f},{self.zmax:.2f}]")

    def as_cli(self) -> str:
        return (f"--bounds {self.xmin:.2f} {self.xmax:.2f} "
                f"{self.ymin:.2f} {self.ymax:.2f} "
                f"{self.zmin:.2f} {self.zmax:.2f}")


# ==============================================================================
# FLIGHT PATH GEOMETRY (square / circle)
# ==============================================================================
# Pure geometry: no ROS, no radio, no clock. Paths are parametrised by ARC
# LENGTH, not by time or by waypoint index, which is what lets the follower
# advance them at a speed and pause them mid-edge when the drone falls behind.
# Waypoint-index following cannot pause: it either holds a corner or jumps.


class PathLine:
    """Straight segment from p0 to p1, parametrised by arc length."""

    def __init__(self, p0, p1):
        self.x0, self.y0 = p0
        self.x1, self.y1 = p1
        self.length = math.dist(p0, p1)

    def point(self, s):
        if self.length <= 0.0:
            return (self.x1, self.y1)
        f = min(max(s / self.length, 0.0), 1.0)
        return (self.x0 + (self.x1 - self.x0) * f,
                self.y0 + (self.y1 - self.y0) * f)


class PathArc:
    """Circular arc about (cx, cy), parametrised by arc length."""

    def __init__(self, cx, cy, radius, a0_rad, sweep_rad):
        self.cx, self.cy = cx, cy
        self.radius = radius
        self.a0 = a0_rad
        self.sweep = sweep_rad
        self.length = abs(radius * sweep_rad)

    def point(self, s):
        if self.length <= 0.0:
            a = self.a0 + self.sweep
        else:
            f = min(max(s / self.length, 0.0), 1.0)
            a = self.a0 + self.sweep * f
        return (self.cx + self.radius * math.cos(a),
                self.cy + self.radius * math.sin(a))


class FlightPath:
    """
    An ordered list of segments walked by arc length.

    point() CLAMPS at both ends rather than wrapping. A path that wrapped would
    turn "the follower fell behind and the shape finished" into "the shape
    silently starts again", and the operator would have no way to tell one lap
    from three.
    """

    def __init__(self, segments, name, home):
        self.segments = [s for s in segments if s.length > 1e-9]
        self.name = name
        self.home = home
        self.length = sum(s.length for s in self.segments)

    def point(self, s):
        if not self.segments:
            return self.home
        s = max(s, 0.0)
        for seg in self.segments:
            if s <= seg.length:
                return seg.point(s)
            s -= seg.length
        last = self.segments[-1]
        return last.point(last.length)

    def samples(self, step=0.02):
        """Every point along the path at `step` spacing, ends included."""
        n = max(int(self.length / step), 1)
        return [self.point(self.length * i / n) for i in range(n + 1)]

    def footprint(self):
        """
        (xmin, xmax, ymin, ymax) of the commanded path.

        Measured by sampling rather than derived per-segment-type: the bounding
        box of an arc is not the bounding box of its endpoints, and sampling
        the points we will actually command cannot disagree with what we fly.

        Sampling can UNDER-report a curved extreme, by under 0.1 mm at the 2 cm
        default step. That is three orders of magnitude inside
        PATTERN_FENCE_PAD_M, so it does not matter here -- but it is a bounding
        box, not an analytic bound, and anything that needs the exact extent
        must not use this.
        """
        pts = self.samples()
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        return (min(xs), max(xs), min(ys), max(ys))


def square_path(cx, cy, side, laps=1, ccw=True):
    """
    Closed axis-aligned square of side `side`, centred on (cx, cy).

    Entered and left along a half-diagonal from the centre, so the shape is
    symmetric about the start point. That symmetry is what makes the geofence
    check predictable: the footprint is exactly side/2 in every direction, no
    matter which way the drone happens to be facing.

    Axis-aligned in the VICON WORLD frame, not the body frame -- the square
    does not rotate with the drone's yaw, and yaw is frozen while flying it.
    """
    h = side / 2.0
    corners = [(cx - h, cy - h), (cx + h, cy - h),
               (cx + h, cy + h), (cx - h, cy + h)]
    if not ccw:                      # keep the same entry corner, reverse order
        corners = [corners[0]] + corners[:0:-1]
    segs = [PathLine((cx, cy), corners[0])]
    for _ in range(max(int(laps), 1)):
        for i in range(4):
            segs.append(PathLine(corners[i], corners[(i + 1) % 4]))
    segs.append(PathLine(corners[0], (cx, cy)))
    return FlightPath(segs, "square", (cx, cy))


def circle_path(cx, cy, radius, laps=1, ccw=True, entry_deg=-90.0):
    """
    Circle of radius `radius` centred on (cx, cy), entered along a radius.

    Centred on the start point for the same reason as the square: a circle
    entered tangentially (centre offset to one side) has an asymmetric
    footprint that fits the volume from one start point and not from its
    mirror image, which is a nasty thing to discover in flight.
    """
    a0 = math.radians(entry_deg)
    start = (cx + radius * math.cos(a0), cy + radius * math.sin(a0))
    sweep = 2.0 * math.pi * max(int(laps), 1) * (1.0 if ccw else -1.0)
    segs = [PathLine((cx, cy), start),
            PathArc(cx, cy, radius, a0, sweep),
            PathLine(start, (cx, cy))]
    return FlightPath(segs, "circle", (cx, cy))


def build_pattern(kind, cx, cy, args, laps=None):
    """Single place where a pattern name becomes geometry, in metres."""
    laps = args.laps if laps is None else laps
    if kind == "square":
        return square_path(cx, cy, args.square_ft * M_PER_FT, laps)
    if kind == "circle":
        return circle_path(cx, cy, args.circle_ft * M_PER_FT, laps)
    raise ValueError(f"unknown pattern {kind!r}")


class Telemetry:
    """Onboard log data. Everything here is a cross-check on the mocap loop."""

    def __init__(self):
        self.lock = threading.Lock()
        self.est_x = self.est_y = self.est_z = 0.0
        self.vbat = 0.0
        self.var_x = self.var_y = self.var_z = 1.0
        self.got_state = False
        self.got_var = False

    def on_state(self, ts, data, cfg):
        with self.lock:
            self.est_x = data.get("stateEstimate.x", self.est_x)
            self.est_y = data.get("stateEstimate.y", self.est_y)
            self.est_z = data.get("stateEstimate.z", self.est_z)
            self.vbat = data.get("pm.vbat", self.vbat)
            self.got_state = True

    def on_var(self, ts, data, cfg):
        with self.lock:
            self.var_x = data.get("kalman.varPX", self.var_x)
            self.var_y = data.get("kalman.varPY", self.var_y)
            self.var_z = data.get("kalman.varPZ", self.var_z)
            self.got_var = True

    def snapshot(self):
        with self.lock:
            return (self.est_x, self.est_y, self.est_z, self.vbat,
                    self.var_x, self.var_y, self.var_z)


class Teleop:
    def __init__(self, scf: SyncCrazyflie, vicon: ViconThread,
                 kb: KeyboardBase, args):
        self.scf = scf
        self.cf = scf.cf
        self.vicon = vicon
        self.kb = kb
        self.args = args
        self.bounds = Bounds(*args.bounds) if args.bounds else Bounds()
        self.yaw_sign = float(args.yaw_sign)
        self.tlm = Telemetry()

        self.state = State.IDLE
        self.mode = Mode.POSITION
        self.running = True
        self.abort_reason: str | None = None

        # Virtual setpoint
        self.sp_x = self.sp_y = 0.0
        self.sp_z = self.bounds.zmin
        self.sp_yaw_deg = 0.0

        # Attitude-mode state
        self.att_thrust = float(ATT_THRUST_HOVER)

        # HOLD state -- latching freeze at a fixed altitude
        self.hold_active = False
        self.hold_x = self.hold_y = 0.0
        self.hold_yaw_deg = 0.0
        self.hold_z = args.hold_z

        # Altitude that TAKEOFF climbs to. Normally --hover-z, but H from the
        # ground takes off to the hold altitude instead.
        self.target_z = args.hover_z

        self._diverge_since: float | None = None
        self._stale_since: float | None = None
        self.mocap_stale = False
        self._extpose_stop = threading.Event()
        self._extpose_thread: threading.Thread | None = None
        self._last_print = 0.0
        self._sent_extpose = 0

        # --diagnose recording
        self.samples: list[dict] = []
        self._diag_started = False
        self._diag_t0: float | None = None

        # Autonomous shape (B = square, C = circle). None when not flying one.
        self.pat: FlightPath | None = None
        self.pat_s = 0.0                # arc length flown along self.pat
        self.pat_z = 0.0                # altitude the shape holds
        self.pat_yaw_deg = 0.0          # yaw the shape holds
        self.pat_stalled_since: float | None = None
        self._pat_auto_phase = "takeoff"
        self._pat_auto_t = 0.0

    # -- setup ----------------------------------------------------------------
    def configure(self):
        cf = self.cf
        print("[cf] configuring estimator for external pose...")

        # Kalman estimator. On mocap the complementary estimator is not an
        # option -- it has no way to consume an absolute position.
        cf.param.set_value("stabilizer.estimator", "2")
        # PID controller. Mellinger (2) tracks aggressive trajectories better
        # but is far less forgiving of a noisy/dropping pose stream.
        cf.param.set_value("stabilizer.controller", "1")

        # Measurement noise the EKF assumes for our injected pose. Too small and
        # a single bad frame yanks the estimate; too large and the EKF ignores
        # mocap and drifts on IMU alone.
        for name, val in (("locSrv.extPosStdDev", "0.01"),
                          ("locSrv.extQuatStdDev", "0.06")):
            try:
                cf.param.set_value(name, val)
            except Exception as exc:
                print(f"[cf] warn: could not set {name}: {exc}")

        cf.param.set_value("commander.enHighLevel", "0")
        time.sleep(0.3)

        # Telemetry blocks. Each block is capped at 26 bytes of payload.
        lg_state = LogConfig(name="state", period_in_ms=50)
        for v in ("stateEstimate.x", "stateEstimate.y", "stateEstimate.z"):
            lg_state.add_variable(v, "float")
        lg_state.add_variable("pm.vbat", "float")

        lg_var = LogConfig(name="kvar", period_in_ms=100)
        for v in ("kalman.varPX", "kalman.varPY", "kalman.varPZ"):
            lg_var.add_variable(v, "float")

        cf.log.add_config(lg_state)
        cf.log.add_config(lg_var)
        lg_state.data_received_cb.add_callback(self.tlm.on_state)
        lg_var.data_received_cb.add_callback(self.tlm.on_var)
        lg_state.start()
        lg_var.start()
        self._logs = (lg_state, lg_var)

    def start_extpose_feed(self):
        """Push mocap into the EKF on its own thread, independent of control."""
        hz = float(getattr(self.args, "extpose_hz", EXTPOSE_HZ))
        pos_only = bool(getattr(self.args, "pos_only", False))
        yaw_off = float(getattr(self.args, "yaw_offset", 0.0))
        if yaw_off:
            print(f"[cf] rotating injected quaternion by {yaw_off:+.1f} deg "
                  f"about Z (empirical yaw correction)")
        print(f"[cf] injecting {'extpos (position only)' if pos_only else 'extpose'}"
              f" at {hz:.0f} Hz")

        def loop():
            period = 1.0 / hz
            nxt = time.time()
            while not self._extpose_stop.is_set():
                p = self.vicon.node.latest()
                if p is not None and (time.time() - p.recv_time) < 0.25:
                    try:
                        if pos_only or not p.quat_ok:
                            # Diagnostic path: withhold the quaternion so the
                            # EKF uses gyro-integrated attitude instead. If the
                            # drone suddenly holds position well, the injected
                            # quaternion (i.e. the rigid-body axes) is the bug.
                            self.cf.extpos.send_extpos(p.x, p.y, p.z)
                        else:
                            qx, qy, qz, qw = p.qx, p.qy, p.qz, p.qw
                            if yaw_off:
                                # Compose a rotation about world Z:
                                # q_out = q_z(offset) * q_in
                                h = math.radians(yaw_off) / 2.0
                                cz, sz = math.cos(h), math.sin(h)
                                qx, qy, qz, qw = (cz * qx - sz * qy,
                                                  cz * qy + sz * qx,
                                                  cz * qz + sz * qw,
                                                  cz * qw - sz * qz)
                            self.cf.extpos.send_extpose(p.x, p.y, p.z,
                                                        qx, qy, qz, qw)
                        self._sent_extpose += 1
                    except Exception as exc:
                        print(f"[cf] extpose send failed: {exc}")
                nxt += period
                sleep = nxt - time.time()
                if sleep > 0:
                    time.sleep(sleep)
                else:
                    nxt = time.time()  # we fell behind; resync rather than spin
        self._extpose_thread = threading.Thread(target=loop, daemon=True,
                                                name="extpose")
        self._extpose_thread.start()

    def reset_estimator_and_wait(self, timeout=12.0) -> bool:
        print("[cf] resetting Kalman estimator...")
        self.cf.param.set_value("kalman.resetEstimation", "1")
        time.sleep(0.15)
        self.cf.param.set_value("kalman.resetEstimation", "0")

        hist_x, hist_y, hist_z = (deque(maxlen=KALMAN_CONVERGE_WINDOW),
                                  deque(maxlen=KALMAN_CONVERGE_WINDOW),
                                  deque(maxlen=KALMAN_CONVERGE_WINDOW))
        deadline = time.time() + timeout
        while time.time() < deadline:
            time.sleep(0.1)
            ex, ey, ez, _, vx, vy, vz = self.tlm.snapshot()
            hist_x.append(vx); hist_y.append(vy); hist_z.append(vz)
            if len(hist_x) < KALMAN_CONVERGE_WINDOW:
                continue
            spread = max(max(hist_x) - min(hist_x),
                         max(hist_y) - min(hist_y),
                         max(hist_z) - min(hist_z))
            if spread >= KALMAN_VAR_THRESHOLD:
                continue

            # Variance settling is necessary but not sufficient: the EKF can
            # converge confidently onto the WRONG position if extpose is not
            # actually arriving. Cross-check against Vicon truth.
            p = self.vicon.node.latest()
            if p is None:
                continue
            err = math.dist((ex, ey, ez), (p.x, p.y, p.z))
            if err < 0.10:
                print(f"[cf] estimator converged (EKF-Vicon error {err*100:.1f} cm)")
                return True
            print(f"[cf] variance settled but EKF is {err*100:.0f} cm from Vicon "
                  f"-- still waiting (check extpose is arriving)")
        print("[cf] ESTIMATOR DID NOT CONVERGE. Not arming.")
        return False

    def arm(self):
        """CF firmware >= 2023.11 requires an explicit arming request."""
        if self.args.no_fly:
            print("[cf] --no-fly: NOT arming. Motors stay disabled.")
            return
        # cflib moved arming from platform -> supervisor. Firmware older than
        # CRTP v12 has no supervisor at all and needs no arming step, so a
        # failure here is expected and harmless on those builds.
        if _arm(self.cf, True):
            print("[cf] arming request sent")
        else:
            print("[cf] no arming stage on this firmware (pre-CRTP-12) -- ok")
        # Unlock the thrust safety latch before any position setpoint.
        self.cf.commander.send_setpoint(0, 0, 0, 0)

    # -- safety ---------------------------------------------------------------
    def supervise(self):
        """
        Returns None, or ("kill" | "land", reason). Runs every control tick.

        Explicit severity instead of the caller string-matching the reason --
        substring matching on a human-readable message is how a reworded log
        line silently downgrades a motor-cut to a landing.
        """
        now = time.time()
        flying = self.state in (State.TAKEOFF, State.FLYING, State.LANDING)

        age = self.vicon.age()
        # Two-stage mocap failure response:
        #   STALE (>150 ms): the EKF is dead-reckoning on IMU. That is survivable
        #     for a fraction of a second, but accepting new operator input on a
        #     stale position estimate is not. Freeze the setpoint and coast.
        #   DEAD (>400 ms): IMU-only drift is now metres/second. There is no
        #     safe recovery -- cut motors. A 1 m fall is cheaper than a wall.
        self.mocap_stale = age > MOCAP_STALE_S
        if self.mocap_stale:
            if self._stale_since is None:
                self._stale_since = now
                if flying:
                    print(f"\n[safety] mocap stale ({age*1000:.0f} ms) "
                          f"-- setpoint frozen")
            if age > MOCAP_DEAD_S and flying:
                return ("kill", f"MOCAP LOST ({age*1000:.0f} ms)")
        else:
            self._stale_since = None

        # Orientation watchdog. The position watchdog above cannot see this:
        # during a latched solver flip the position stream stays fresh and
        # smooth while every quaternion is rejected, so extpose silently
        # degrades to extpos and EKF yaw runs on the gyro alone. Yaw error
        # rotates the position loop -- past ~90 deg the error grows instead of
        # decaying -- so this is a spiral-into-the-wall failure, not a drift.
        # Land rather than kill: position is still trustworthy, so a controlled
        # descent is both possible and strictly safer than dropping.
        # --pos-only withholds the quaternion deliberately, so a rejected
        # orientation there is the stated configuration, not a silent
        # degradation. That mode has its own pre-arm gate (reported yaw must be
        # within 25 deg of zero); do not double-penalise it here.
        qage = self.vicon.quat_age()
        if flying and not self.args.pos_only and qage > QUAT_DEAD_S:
            return ("land", f"MOCAP ORIENTATION UNUSABLE for {qage*1000:.0f} ms "
                            f"({self.vicon.node.total_yaw_rejects} rejects) -- "
                            f"rigid body is rotationally ambiguous")

        ex, ey, ez, vbat, _, _, _ = self.tlm.snapshot()
        p = self.vicon.node.latest()

        if p is not None and self.tlm.got_state:
            err = math.dist((ex, ey, ez), (p.x, p.y, p.z))
            if err > EKF_DIVERGE_M:
                if self._diverge_since is None:
                    self._diverge_since = now
                elif now - self._diverge_since > EKF_DIVERGE_HOLD_S and flying:
                    return ("land", f"EKF DIVERGED from Vicon by {err*100:.0f} cm")
            else:
                self._diverge_since = None

            if flying:
                where = f"({p.x:+.2f},{p.y:+.2f},{p.z:+.2f})"
                if self.bounds.outside_kill(p.x, p.y, p.z):
                    return ("kill", f"GEOFENCE: {where} is >{GEOFENCE_KILL_M:.2f} m "
                                    f"outside {self.bounds.describe()}")
                if self.bounds.outside_hard(p.x, p.y, p.z):
                    return ("land", f"GEOFENCE: {where} outside "
                                    f"{self.bounds.describe()}")

        if vbat and vbat < BATT_LAND_V and flying:
            return ("land", f"BATTERY CRITICAL ({vbat:.2f} V)")
        return None

    # -- setpoint integration -------------------------------------------------
    def update_position_setpoint(self, dt: float):
        # Refuse operator input while the pose is stale -- see supervise().
        if self.mocap_stale:
            return
        if self.hold_active:
            self._drive_to_hold(dt)
            return
        if self.pat is not None:
            self._drive_pattern(dt)
            return
        kb = self.kb
        scale = TURBO if kb.held("shift") else 1.0
        v = POS_SPEED_MS * scale * dt
        vz = POS_CLIMB_MS * scale * dt
        vyaw = YAW_RATE_DPS * scale * dt

        fwd = (1.0 if kb.held("w") else 0.0) - (1.0 if kb.held("s") else 0.0)
        left = (1.0 if kb.held("a") else 0.0) - (1.0 if kb.held("d") else 0.0)
        up = (1.0 if kb.held("r") else 0.0) - (1.0 if kb.held("f") else 0.0)
        yaw = (1.0 if kb.held("q") else 0.0) - (1.0 if kb.held("e") else 0.0)

        # Body-frame -> world. ENU: yaw measured from +X toward +Y.
        c, s = math.cos(math.radians(self.sp_yaw_deg)), math.sin(math.radians(self.sp_yaw_deg))
        self.sp_x += v * (fwd * c - left * s)
        self.sp_y += v * (fwd * s + left * c)
        self.sp_z += vz * up
        self.sp_yaw_deg = (self.sp_yaw_deg + vyaw * yaw + 180.0) % 360.0 - 180.0

        self._apply_limits()

    def _drive_to_hold(self, dt: float):
        """
        HOLD mode: converge on the frozen pose captured when H was pressed.

        Rate-limited rather than a step change, so engaging hold from a moving
        drone does not command an instantaneous position jump the controller
        would answer with a hard pitch. Operator translation and yaw input is
        ignored entirely while held -- that is the point of the button.
        """
        step = POS_SPEED_MS * dt
        stepz = POS_CLIMB_MS * dt
        self.sp_x += max(-step, min(step, self.hold_x - self.sp_x))
        self.sp_y += max(-step, min(step, self.hold_y - self.sp_y))
        self.sp_z += max(-stepz, min(stepz, self.hold_z - self.sp_z))
        self.sp_yaw_deg = self.hold_yaw_deg
        self._apply_limits()

    # -- autonomous shapes ----------------------------------------------------
    def begin_pattern(self, kind: str) -> bool:
        """
        Fly a square or a circle centred on where the drone is RIGHT NOW.

        Every refusal below happens before anything moves, which is the whole
        point of doing the checks here instead of discovering the problem on
        the far side of the volume:

          * POSITION mode and airborne only. In ATTITUDE mode there is no
            position loop to hand a path to.
          * HOLD wins. H is the panic button; a shape must never be able to
            override it.
          * The entire footprint must fit the geofence with PATTERN_FENCE_PAD_M
            to spare -- see _pattern_fits().
          * Yaw is FROZEN for the whole shape. The circle is therefore a
            translation, not a heading-following orbit: the nose keeps pointing
            wherever it pointed when you pressed the key. Rotating yaw while
            translating couples the two loops and is a much faster way to
            discover a yaw-sign error than anyone wants.
        """
        if self.mode != Mode.POSITION:
            print("\n[pattern] refused: POSITION mode only "
                  "(ATTITUDE mode has no position loop)")
            return False
        if self.state != State.FLYING:
            print(f"\n[pattern] refused: state is {self.state}, "
                  f"not FLYING -- take off first (T, or H to hover)")
            return False
        if self.hold_active:
            print("\n[pattern] refused: HOLD is engaged "
                  "-- press H to release first")
            return False
        p = self.vicon.node.latest()
        if p is None or self.vicon.age() > MOCAP_STALE_S:
            print("\n[pattern] refused: mocap not fresh")
            return False

        try:
            path = build_pattern(kind, p.x, p.y, self.args)
        except ValueError as exc:
            print(f"\n[pattern] {exc}")
            return False
        if path.length <= 0.0:
            print(f"\n[pattern] refused: a {kind} of that size has no length")
            return False
        if not self._pattern_fits(path):
            return False

        self.pat = path
        self.pat_s = 0.0
        # Hold the altitude the drone is at, clamped into the volume. Directly,
        # not via clamp_alt(): that one reports itself as the hold button.
        self.pat_z = min(max(p.z, self.bounds.zmin), self.bounds.zmax)
        self.pat_yaw_deg = self.sp_yaw_deg
        self.pat_stalled_since = None

        key = next((k for k, v in PATTERN_KEYS if v == kind), "B/C").upper()
        size = (f"{self.args.square_ft:.2f} ft side"
                if kind == "square" else
                f"{self.args.circle_ft:.2f} ft radius")
        eta = path.length / max(self.pattern_speed(), 1e-6)
        print(f"\n[pattern] {kind.upper()}: {size}, {self.args.laps} lap(s), "
              f"centred on ({p.x:+.2f},{p.y:+.2f}) at {self.pat_z:.2f} m / "
              f"{self.pat_z / M_PER_FT:.1f} ft")
        print(f"[pattern]   {path.length:.2f} m of path at "
              f"{self.pattern_speed():.2f} m/s -> about {eta:.0f} s. "
              f"Movement keys are ignored; press {key} again to "
              f"abort, H to hold, L to land, SPACE to cut motors.")
        return True

    def pattern_speed(self) -> float:
        return float(getattr(self.args, "pattern_speed", PATTERN_SPEED_MS))

    def _pattern_fits(self, path: "FlightPath") -> bool:
        """
        Reject a shape that does not fit the flight volume, before flying it.

        The pad is not padding for its own sake. The drone LAGS its setpoint,
        and a square's corners are velocity steps, so it overshoots every
        corner outward. A path that merely touches the soft fence trips the
        auto-land on the first lap -- which looks like a safety fault and is
        really a geometry mistake made a minute earlier. Catch it here.
        """
        x0, x1, y0, y1 = path.footprint()
        pad = PATTERN_FENCE_PAD_M
        if (x0 - pad >= self.bounds.xmin and x1 + pad <= self.bounds.xmax and
                y0 - pad >= self.bounds.ymin and y1 + pad <= self.bounds.ymax):
            return True
        print(f"\n[pattern] refused: a {path.name} from here spans "
              f"x[{x0:+.2f},{x1:+.2f}] y[{y0:+.2f},{y1:+.2f}] m")
        print(f"[pattern]   plus {pad:.2f} m corner-overshoot clearance, which "
              f"does not fit {self.bounds.describe()}")
        print(f"[pattern]   fly to the middle of the volume and retry, or "
              f"relaunch with --volume "
              f"{(x1 - x0) + 2 * pad + 0.05:.1f} "
              f"{(y1 - y0) + 2 * pad + 0.05:.1f} {self.bounds.zmax:.1f}")
        return False

    def _drive_pattern(self, dt: float):
        """
        Walk the setpoint along the shape at pattern_speed().

        The path parameter advances only while the drone is keeping up. Without
        that gate this is the leash failure again in a new costume: a blocked
        or badly-tuned drone falls behind, the carrot runs on to the far corner,
        position error saturates, and the moment it frees up it launches. Here
        the shape simply waits for it. Stay behind long enough and the shape is
        abandoned altogether -- a drone that cannot track a 0.25 m/s square has
        something wrong with it, and flying the remaining laps will not fix it.
        """
        path = self.pat
        if path is None:
            return
        p = self.vicon.node.latest()
        tol = PATTERN_TRACK_TOL_M
        tx, ty = path.point(self.pat_s)

        if p is None:
            # No pose at all: no evidence the drone is tracking anything, so
            # there is no basis on which to advance the shape. Stall it. The
            # supervisor is already killing the flight over this; the follower
            # simply must not be the thing that keeps commanding motion.
            lag, gain, why = None, 0.0, "no mocap pose"
        else:
            lag = math.dist((p.x, p.y), (tx, ty))
            if lag <= tol:
                gain = 1.0
            elif lag >= 2.0 * tol:
                gain = 0.0
            else:
                gain = (2.0 * tol - lag) / tol
            why = f"{lag*100:.0f} cm off the path"

        now = time.time()
        if gain <= 0.0:
            if self.pat_stalled_since is None:
                self.pat_stalled_since = now
                print(f"\n[pattern] {why} -- pausing the shape "
                      f"until it catches up")
            elif now - self.pat_stalled_since > PATTERN_STALL_S:
                self.cancel_pattern(f"{why} for {PATTERN_STALL_S:.0f} s "
                                    f"and not catching up")
                return
        else:
            self.pat_stalled_since = None

        self.pat_s = min(self.pat_s + self.pattern_speed() * gain * dt,
                         path.length)
        tx, ty = path.point(self.pat_s)
        self._track_to(tx, ty, dt)

        # Only "complete" once the drone has actually arrived at the end of the
        # path, not merely when the parameter ran out.
        if self.pat_s >= path.length and lag is not None and lag <= tol:
            self.finish_pattern()

    def _track_to(self, tx: float, ty: float, dt: float):
        """Slew the setpoint toward a path point, rate-limited as HOLD is."""
        step = POS_SPEED_MS * dt
        stepz = POS_CLIMB_MS * dt
        self.sp_x += max(-step, min(step, tx - self.sp_x))
        self.sp_y += max(-step, min(step, ty - self.sp_y))
        self.sp_z += max(-stepz, min(stepz, self.pat_z - self.sp_z))
        self.sp_yaw_deg = self.pat_yaw_deg
        self._apply_limits()

    def pattern_progress(self) -> float:
        if self.pat is None or self.pat.length <= 0.0:
            return 0.0
        return 100.0 * self.pat_s / self.pat.length

    def finish_pattern(self):
        name = self.pat.name if self.pat is not None else "pattern"
        self.pat = None
        self.pat_stalled_since = None
        # Setpoint is left at the shape's centre -- where the drone already is
        # -- so it simply hovers there and the next keypress moves from there.
        print(f"\n[pattern] {name} complete -- hovering, manual control back")

    def cancel_pattern(self, reason: str):
        if self.pat is None:
            return
        name = self.pat.name
        self.pat = None
        self.pat_stalled_since = None
        # Hand control back from where the drone actually IS, so the first key
        # press afterwards is not answered with a lurch onto the abandoned path.
        self.recenter_setpoint()
        print(f"\n[pattern] {name} ABORTED: {reason}")

    def _apply_limits(self):
        """Geofence clamp, then leash. Applied to every position setpoint."""
        self.sp_x, self.sp_y, self.sp_z = self.bounds.clamp(
            self.sp_x, self.sp_y, self.sp_z)

        # LEASH: the single most valuable line in this file.
        # Without it, if the drone is blocked (netting, prop guard, bad tune),
        # you keep holding W, the setpoint runs metres ahead, the position
        # error saturates, and the moment it breaks free it launches. Clamping
        # the setpoint to a fixed radius around the *measured* position caps
        # the commanded error and therefore the achievable acceleration.
        p = self.vicon.node.latest()
        if p is not None:
            dx, dy, dz = self.sp_x - p.x, self.sp_y - p.y, self.sp_z - p.z
            d = math.sqrt(dx * dx + dy * dy + dz * dz)
            if d > LEASH_M:
                k = LEASH_M / d
                self.sp_x, self.sp_y, self.sp_z = (p.x + dx * k,
                                                   p.y + dy * k,
                                                   p.z + dz * k)

    def engage_hold(self, alt_m: float | None = None):
        """Freeze horizontal position and yaw; command a fixed altitude."""
        p = self.vicon.node.latest()
        if p is None:
            print("\n[hold] refused: no mocap pose")
            return False
        # H always wins. A running shape is abandoned, not queued.
        self.cancel_pattern("HOLD engaged")
        self.hold_x, self.hold_y = p.x, p.y
        self.hold_yaw_deg = p.yaw_deg
        self.hold_z = self.clamp_alt(alt_m if alt_m is not None
                                     else self.args.hold_z)
        self.hold_active = True
        print(f"\n[hold] ENGAGED at ({self.hold_x:+.2f}, {self.hold_y:+.2f}) "
              f"alt {self.hold_z:.2f} m / {self.hold_z / M_PER_FT:.1f} ft "
              f"-- movement keys ignored, press H to release")
        return True

    def release_hold(self):
        if not self.hold_active:
            return
        self.hold_active = False
        # Hand control back from where the drone actually is, not from a stale
        # pre-hold setpoint, so the first keypress does not jump it.
        self.recenter_setpoint()
        self.sp_z = self.hold_z
        print("\n[hold] released -- manual control restored")

    def clamp_alt(self, z: float) -> float:
        """Keep a requested altitude inside the flight volume."""
        lo, hi = self.bounds.zmin, self.bounds.zmax
        if not (lo <= z <= hi):
            c = min(max(z, lo), hi)
            print(f"\n[hold] {z:.2f} m is outside the flight volume "
                  f"[{lo:.2f}, {hi:.2f}] -- clamped to {c:.2f} m "
                  f"({c / M_PER_FT:.1f} ft)")
            return c
        return z

    def _send_pos(self):
        """
        Single choke point for position setpoints.

        yaw_sign exists because the sign convention on the CRTP position
        setpoint has differed across Crazyflie firmware generations. Verify it
        WITH THE PROPELLERS OFF: press Q and confirm the motor mix implies a
        counter-clockwise (viewed from above) yaw. If the drone yaws the wrong
        way in flight, relaunch with --yaw-sign -1. Do not "fix" it by swapping
        your Q/E keys -- that leaves the underlying sign error in place and it
        will resurface the moment you use this estimator for anything else.
        """
        self.cf.commander.send_position_setpoint(
            self.sp_x, self.sp_y, self.sp_z, self.yaw_sign * self.sp_yaw_deg)

    def recenter_setpoint(self):
        p = self.vicon.node.latest()
        if p is None:
            return
        self.sp_x, self.sp_y = p.x, p.y
        self.sp_z = max(p.z, self.bounds.zmin)
        self.sp_yaw_deg = p.yaw_deg

    def send_attitude(self, dt: float):
        kb = self.kb
        pitch = ATT_MAX_ANGLE_DEG * ((1.0 if kb.held("w") else 0.0) -
                                     (1.0 if kb.held("s") else 0.0))
        roll = ATT_MAX_ANGLE_DEG * ((1.0 if kb.held("d") else 0.0) -
                                    (1.0 if kb.held("a") else 0.0))
        yawrate = ATT_YAWRATE_DPS * ((1.0 if kb.held("e") else 0.0) -
                                     (1.0 if kb.held("q") else 0.0))
        up = (1.0 if kb.held("r") else 0.0) - (1.0 if kb.held("f") else 0.0)
        if up != 0.0:
            self.att_thrust += ATT_THRUST_STEP * up * dt
        else:
            # Bleed back toward hover so a missed keypress does not leave the
            # drone climbing at full thrust.
            self.att_thrust += (ATT_THRUST_HOVER - self.att_thrust) * min(1.0, dt * 1.5)
        self.att_thrust = min(max(self.att_thrust, ATT_THRUST_MIN), ATT_THRUST_MAX)
        self.cf.commander.send_setpoint(roll, pitch, yawrate, int(self.att_thrust))

    # -- state machine --------------------------------------------------------
    def handle_keys(self):
        kb = self.kb
        if kb.pressed("space"):
            self.emergency_stop("operator E-STOP")
            return
        if kb.pressed("esc"):
            self.running = False
            if self.state in (State.TAKEOFF, State.FLYING):
                self.state = State.LANDING
            return
        if kb.pressed("m") and self.state == State.IDLE:
            self.mode = Mode.ATTITUDE if self.mode == Mode.POSITION else Mode.POSITION
            print(f"\n[mode] {self.mode}")
        if (kb.pressed("z") and self.mode == Mode.POSITION
                and not self.hold_active and self.pat is None):
            self.recenter_setpoint()

        # H -- panic hold. Latching: freeze in place at the hold altitude.
        if kb.pressed("h") and self.mode == Mode.POSITION:
            if self.hold_active:
                self.release_hold()
            elif self.state in (State.TAKEOFF, State.FLYING):
                self.engage_hold()
            elif self.state == State.IDLE:
                # From the ground, H means "take off to the hold altitude and
                # stay there" -- the single-button hover.
                if self.begin_takeoff(target_z=self.args.hold_z):
                    self.engage_hold()

        # B / C -- autonomous shapes, centred on where the drone is now.
        # Latching like H: press either key again to abort whatever is running.
        # Deliberately NOT cancelled by a stray movement key: an accidental
        # brush of W silently abandoning a shape mid-lap is worse than having
        # to press one specific key to stop it.
        for key, kind in PATTERN_KEYS:
            if kb.pressed(key) and self.mode == Mode.POSITION:
                if self.pat is not None:
                    self.cancel_pattern("operator cancelled")
                else:
                    self.begin_pattern(kind)

        if kb.pressed("t") and self.state == State.IDLE:
            self.begin_takeoff()
        if kb.pressed("l") and self.state in (State.TAKEOFF, State.FLYING):
            self.hold_active = False   # landing overrides hold
            self.cancel_pattern("landing")
            print("\n[state] LANDING")
            self.state = State.LANDING

    def pre_arm_ok(self, p) -> bool:
        """
        Refuse takeoff if the drone is already outside the geofence.

        Previously the geofence was only evaluated once the state machine said
        "flying", so a misconfigured volume armed the motors and THEN killed
        them. Checking here means the failure costs you a printed message
        instead of a drop. Fail before arming, not after.

        Note: the drone resting on the floor is below bounds.zmin, and that is
        NOT a violation -- zmin is a floor on commanded altitude, not on
        measured position.
        """
        b = self.bounds
        inside_xy = (b.xmin <= p.x <= b.xmax) and (b.ymin <= p.y <= b.ymax)
        if inside_xy and p.z <= b.zmax:
            return True

        sug = Bounds.centered_on(p.x, p.y, *DEFAULT_VOLUME)
        print("\n" + "=" * 70)
        print("TAKEOFF REFUSED -- the drone is outside the flight volume.")
        print("=" * 70)
        print(f"  drone is at   ({p.x:+.2f}, {p.y:+.2f}, {p.z:+.2f}) m")
        print(f"  volume is     {b.describe()}")
        if not inside_xy:
            print("  -> horizontal position is out of bounds")
        if p.z > b.zmax:
            print(f"  -> already above the ceiling ({b.zmax:.2f} m)")
        print("")
        print("  Your Vicon origin is probably not centred on the flight area.")
        print("  Either re-run with a volume centred where the drone actually is:")
        print(f"      {sug.as_cli()}")
        print("  or size one automatically around it:")
        print("      --volume 2.0 2.0 1.2")
        print("=" * 70)
        return False

    def begin_takeoff(self, target_z: float | None = None) -> bool:
        if self.args.no_fly:
            print("\n[state] --no-fly is set; takeoff refused.")
            return False
        p = self.vicon.node.latest()
        if p is None or self.vicon.age() > MOCAP_STALE_S:
            print("\n[state] takeoff refused: mocap not fresh.")
            return False
        if not self.pre_arm_ok(p):
            return False
        if self.mode == Mode.ATTITUDE:
            self.state = State.FLYING
            self.att_thrust = float(ATT_THRUST_HOVER)
            print("\n[state] ATTITUDE mode live -- you are the controller.")
            return True
        self.target_z = self.clamp_alt(
            self.args.hover_z if target_z is None else target_z)
        self.recenter_setpoint()
        self.sp_z = max(p.z, self.bounds.zmin)
        self.state = State.TAKEOFF
        print(f"\n[state] TAKEOFF to {self.target_z:.2f} m "
              f"/ {self.target_z / M_PER_FT:.1f} ft")
        return True

    def emergency_stop(self, reason: str):
        self.abort_reason = reason
        self.hold_active = False
        self.pat = None            # bare assignment: cutting motors must not
                                   # depend on cancel_pattern() or on mocap
        self.state = State.STOPPED
        try:
            self.cf.commander.send_stop_setpoint()
            self.cf.commander.send_notify_setpoint_stop()
        except Exception:
            pass
        try:
            _arm(self.cf, False)
        except Exception:
            pass
        print(f"\n\n*** EMERGENCY STOP: {reason} ***")
        # The motor cut above is the only thing that matters here. Everything
        # below is diagnostics, so it is wrapped: an AttributeError while
        # formatting a log line must never propagate out of the one function
        # whose job is to make the vehicle safe.
        try:
            self._print_post_mortem()
        except Exception as exc:
            print(f"(post-mortem unavailable: {exc})\n")

    def _print_post_mortem(self):
        """Evidence for the next run, so diagnosis doesn't start from a guess."""
        p = self.vicon.node.latest()
        print("--- post-mortem ---")
        if p is not None:
            print(f"  position at abort : ({p.x:+.2f},{p.y:+.2f},{p.z:+.2f}) m")
        print(f"  setpoint at abort : ({self.sp_x:+.2f},{self.sp_y:+.2f},"
              f"{self.sp_z:+.2f}) m")
        print(f"  flight volume     : {self.bounds.describe()}")
        if p is not None:
            for name, lo, hi, val in (("x", self.bounds.xmin, self.bounds.xmax, p.x),
                                      ("y", self.bounds.ymin, self.bounds.ymax, p.y),
                                      ("z", self.bounds.zmin, self.bounds.zmax, p.z)):
                if val < lo or val > hi:
                    over = (lo - val) if val < lo else (val - hi)
                    print(f"    -> {name} out of bounds by {over:+.2f} m")
        print(f"  mocap             : {self.vicon.node.rate_hz():.1f} Hz, "
              f"age {self.vicon.age()*1000:.0f} ms, "
              f"{getattr(self.vicon.node, 'total_dropouts', -1)} dropouts, "
              f"max gap "
              f"{getattr(self.vicon.node, 'max_dropout_s', 0.0)*1000:.0f} ms")
        ex, ey, ez, vbat, _, _, _ = self.tlm.snapshot()
        print(f"  onboard estimate  : ({ex:+.2f},{ey:+.2f},{ez:+.2f}) m, "
              f"battery {vbat:.2f} V")
        print("-------------------\n")

    # -- main loop ------------------------------------------------------------
    def run(self):
        period = 1.0 / CONTROL_HZ
        last = time.time()
        print(f"\nReady. T=takeoff  H=hold@{self.args.hold_z / M_PER_FT:.1f}ft  "
              f"B=square({self.args.square_ft:.1f}ft)  "
              f"C=circle(r{self.args.circle_ft:.1f}ft)  "
              f"L=land  SPACE=E-STOP  ESC=quit\n")

        while self.running or self.state == State.LANDING:
            now = time.time()
            dt = min(now - last, 0.1)
            last = now

            self.kb.poll()
            if getattr(self.kb, "window_closed", False):
                self.running = False
                if self.state in (State.TAKEOFF, State.FLYING):
                    self.state = State.LANDING

            self.handle_keys()
            if self.state == State.STOPPED:
                break
            self.run_diagnose_sequence(now)
            self.run_pattern_sequence(now)

            verdict = self.supervise()
            if verdict:
                action, reason = verdict
                if action == "kill":
                    self.emergency_stop(reason)
                    break
                if self.state != State.LANDING:
                    print(f"\n[safety] {reason} -> auto-land")
                    self.hold_active = False
                    self.cancel_pattern(reason)
                    self.state = State.LANDING

            p = self.vicon.node.latest()

            if self.state == State.IDLE:
                if self.mode == Mode.POSITION:
                    self.recenter_setpoint()
                # Keep the link warm without arming: zero thrust setpoint.
                self.cf.commander.send_setpoint(0, 0, 0, 0)

            elif self.state == State.TAKEOFF:
                self.sp_z = min(self.sp_z + TAKEOFF_CLIMB_MS * dt, self.target_z)
                self._send_pos()
                if p is not None and p.z > self.target_z - 0.05:
                    self.state = State.FLYING
                    print("\n[state] FLYING")

            elif self.state == State.FLYING:
                if self.mode == Mode.POSITION:
                    self.update_position_setpoint(dt)
                    self._send_pos()
                else:
                    self.send_attitude(dt)

            elif self.state == State.LANDING:
                if self.mode == Mode.ATTITUDE:
                    self.att_thrust = max(ATT_THRUST_MIN,
                                          self.att_thrust - 9000 * dt)
                    self.cf.commander.send_setpoint(0, 0, 0, int(self.att_thrust))
                    if self.att_thrust <= ATT_THRUST_MIN + 1:
                        self.finish_landing()
                else:
                    self.sp_z = max(self.sp_z - LAND_DESCENT_MS * dt, 0.0)
                    self._send_pos()
                    landed = (p is not None and p.z < LAND_CUTOFF_Z)
                    if landed or self.sp_z <= 0.01:
                        self.finish_landing()

            self.print_status()

            sleep = period - (time.time() - now)
            if sleep > 0:
                time.sleep(sleep)

    def run_diagnose_sequence(self, now: float):
        """
        Automated hover-quality capture: take off, hold, record, land.

        Deliberately uses the ordinary hold path and the ordinary safety
        supervisor -- a diagnostic that bypasses the safety layer would measure
        a configuration you never actually fly.
        """
        secs = getattr(self.args, "diagnose", 0.0)
        if not secs:
            return
        if self.state == State.IDLE and not self._diag_started:
            self._diag_started = True
            print(f"\n[diagnose] taking off to hold and recording {secs:.0f}s "
                  f"of hover...")
            if self.begin_takeoff(target_z=self.args.hold_z):
                self.engage_hold()
            else:
                self.running = False
            return
        if self.state == State.FLYING and self.hold_active:
            if self._diag_t0 is None:
                self._diag_t0 = now
                print("[diagnose] settled -- recording")
            self.record_sample(now)
            if now - self._diag_t0 >= secs:
                print(f"\n[diagnose] captured {len(self.samples)} samples; landing")
                self.hold_active = False
                self.state = State.LANDING
                self.running = False

    def run_pattern_sequence(self, now: float):
        """
        --pattern: take off, settle, fly the shape, land, quit.

        Runs the shape through begin_pattern() and the ordinary supervisor, for
        the same reason --diagnose does: an autonomous mode that bypassed
        either would be flying a configuration nobody has ever flown by hand.
        """
        kind = getattr(self.args, "pattern", None)
        if not kind:
            return
        phase = self._pat_auto_phase

        if phase in ("settle", "flying") and self.state == State.IDLE:
            # We were airborne and are back on the ground, so the supervisor
            # landed us (or the operator did) before the shape finished. Quit
            # rather than sit on the pad waiting for a FLYING that is not
            # coming -- --pattern is used unattended.
            print("\n[pattern] auto: landed before the shape finished "
                  "-- quitting")
            self._pat_auto_phase = "done"
            self.running = False
            return

        if phase == "takeoff":
            if self.state != State.IDLE:
                return
            print(f"\n[pattern] auto: taking off to fly a {kind}")
            if self.begin_takeoff(target_z=self.args.hold_z):
                self._pat_auto_phase = "settle"
            else:
                self.running = False

        elif phase == "settle":
            # Starting a shape the instant TAKEOFF flips to FLYING means
            # starting it while the altitude loop is still overshooting.
            if self.state != State.FLYING:
                return
            if self._pat_auto_t == 0.0:
                self._pat_auto_t = now
                print(f"[pattern] auto: settling {PATTERN_SETTLE_S:.0f} s")
            elif now - self._pat_auto_t >= PATTERN_SETTLE_S:
                self._pat_auto_phase = ("flying" if self.begin_pattern(kind)
                                        else "done")

        elif phase == "flying":
            if self.pat is None:          # completed, or aborted by a guard
                self._pat_auto_phase = "done"

        elif phase == "done" and self.state in (State.TAKEOFF, State.FLYING):
            print("\n[pattern] auto: landing")
            self.hold_active = False
            self.state = State.LANDING
            self.running = False

    def record_sample(self, now: float):
        p = self.vicon.node.latest()
        if p is None:
            return
        ex, ey, ez, _, _, _, _ = self.tlm.snapshot()
        lat = self.vicon.node.latency_ms()
        self.samples.append({
            "t": now, "sp_x": self.sp_x, "sp_y": self.sp_y, "sp_z": self.sp_z,
            "x": p.x, "y": p.y, "z": p.z,
            "ex": ex, "ey": ey, "ez": ez,
            "yaw_deg": p.yaw_deg, "latency_ms": lat if lat else 0.0,
        })

    def write_samples(self, path="hover_log.csv") -> bool:
        if len(self.samples) < 20:
            return False
        import csv
        cols = ["t", "sp_x", "sp_y", "sp_z", "x", "y", "z",
                "ex", "ey", "ez", "yaw_deg", "latency_ms"]
        t0 = self.samples[0]["t"]
        with open(path, "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=cols)
            w.writeheader()
            for s in self.samples:
                row = dict(s)
                row["t"] = s["t"] - t0     # relative time; absolute is useless here
                w.writerow({k: row[k] for k in cols})
        print(f"[diagnose] wrote {len(self.samples)} samples to {path}")
        return True

    def finish_landing(self):
        try:
            self.cf.commander.send_stop_setpoint()
            self.cf.commander.send_notify_setpoint_stop()
        except Exception:
            pass
        self.pat = None
        self.state = State.IDLE if self.running else State.STOPPED
        print("\n[state] landed")

    def print_status(self):
        now = time.time()
        if now - self._last_print < 0.2:
            return
        self._last_print = now
        p = self.vicon.node.latest()
        ex, ey, ez, vbat, _, _, _ = self.tlm.snapshot()
        if p is None:
            pos = "vicon --.-- --.-- --.--"
            err = float("nan")
        else:
            pos = f"vicon {p.x:+.2f} {p.y:+.2f} {p.z:+.2f} yaw {p.yaw_deg:+6.1f}"
            err = math.dist((ex, ey, ez), (p.x, p.y, p.z))
        batt = f"{vbat:.2f}V" + ("!" if vbat and vbat < BATT_WARN_V else " ")
        sp = (f"sp {self.sp_x:+.2f} {self.sp_y:+.2f} "
              f"{self.sp_z:.2f}m/{self.sp_z / M_PER_FT:.1f}ft")
        if self.pat is not None:
            tag = self.pat.name[:3].upper()
            shape = f" | {self.pat.name} {self.pattern_progress():3.0f}%"
        else:
            tag = "HOLD" if self.hold_active else self.mode[:4]
            shape = ""
        line = (f"\r[{self.state:8s}|{tag:4s}] {pos} | {sp}{shape} | "
                f"ekf_err {err*100:4.1f}cm | {batt} | {self.vicon.node.health_line()}   ")
        sys.stdout.write(line)
        sys.stdout.flush()

    def cleanup(self):
        self._extpose_stop.set()
        if self._extpose_thread:
            self._extpose_thread.join(timeout=1.0)
        try:
            self.cf.commander.send_stop_setpoint()
            self.cf.commander.send_notify_setpoint_stop()
        except Exception:
            pass
        for lg in getattr(self, "_logs", ()):
            try:
                lg.stop()
            except Exception:
                pass


# ==============================================================================
# FRAME VERIFICATION MODE (no radio, no motors)
# ==============================================================================

def run_check(args):
    print(__doc__.split("CONTROLS")[0])
    print("=" * 78)
    print("FRAME CHECK -- no radio connection, no motors. Ctrl-C to exit.")
    print("Pick the drone up and move it. Confirm ALL of the following:")
    print("  * Move it AWAY from you along its own nose  -> X increases")
    print("  * Move it to ITS left                       -> Y increases")
    print("  * Lift it                                   -> Z increases")
    print("  * Rotate CCW seen from above                -> yaw increases")
    print("  * On the floor at your chosen origin        -> ~0, 0, ~0")
    print("If any of these is wrong, fix the Vicon rigid-body definition or add")
    print("a transform. DO NOT compensate for it in the flight code.")
    print("=" * 78)
    vic = ViconThread(args.topic, args.expected_hz,
                      getattr(args, "max_yaw_rate", 720.0))
    if not vic.wait_for_first_pose(10.0):
        print("\nNO POSE RECEIVED in 10 s. Check: topic name, ROS_DOMAIN_ID, "
              "and whether the Vicon object is labelled/tracked.")
        vic.shutdown()
        return 1
    try:
        while True:
            p = vic.node.latest()
            sys.stdout.write(
                f"\rX {p.x:+8.3f}  Y {p.y:+8.3f}  Z {p.z:+8.3f} m   "
                f"yaw {p.yaw_deg:+7.2f} deg   |  {vic.node.health_line()}   ")
            sys.stdout.flush()
            time.sleep(0.05)
    except KeyboardInterrupt:
        print("\n")
    finally:
        vic.shutdown()
    return 0



# ==============================================================================
# BENCH FRAME TEST (no radio, no motors, props can stay off)
# ==============================================================================

def run_frame_test(args):
    """
    Guided rigid-body validation. Measures, without flying:
      * yaw solver flips and stationary yaw jitter
      * the CONSTANT yaw offset between the object's X axis and the drone's nose
      * frame handedness (mirrored / swapped axes)
      * Z sign
      * whether the object's origin sits at the drone's centre of rotation

    The yaw-offset measurement is convention-free: it compares the direction the
    drone ACTUALLY travelled against the yaw it reported. No assumption about
    quaternion order, handedness or firmware sign is involved -- which matters,
    because those assumptions are exactly what you are trying to test.
    """
    try:
        import frame_check as FC
    except Exception as exc:
        print(f"frame_check.py not importable ({exc}). "
              f"Put it next to this script.")
        return 1

    vic = ViconThread(args.topic, args.expected_hz,
                      getattr(args, "max_yaw_rate", 720.0))
    if not vic.wait_for_first_pose(10.0):
        print("NO POSE RECEIVED in 10 s. Check the topic and that the rigid "
              "body is labelled and tracked in Tracker.")
        vic.shutdown()
        return 1

    def avg_pose(secs=1.0):
        """Mean position and yaw over a window, for a drone held still."""
        end = time.time() + secs
        xs, ys, zs, yaws = [], [], [], []
        while time.time() < end:
            p = vic.latest()
            if p is not None:
                xs.append(p.x); ys.append(p.y); zs.append(p.z)
                yaws.append(p.yaw_deg)
            time.sleep(0.02)
        if not xs:
            return None, []
        return (sum(xs)/len(xs), sum(ys)/len(ys), sum(zs)/len(zs)), yaws

    def collect(secs):
        end = time.time() + secs
        out = []
        while time.time() < end:
            p = vic.latest()
            if p is not None:
                out.append((p.x, p.y, p.yaw_deg))
            time.sleep(0.01)
        return out

    print("\n" + "=" * 72)
    print("BENCH FRAME TEST -- no radio, no motors. Take the props OFF anyway.")
    print("=" * 72)
    print("Five steps, all by hand. Follow the prompts; ENTER advances.\n")

    try:
        # -- 1. stationary --------------------------------------------------
        input("STEP 1/5  Put the drone on the floor, hands off. ENTER when still: ")
        base_flips = vic.node.total_yaw_rejects
        _, yaws0 = avg_pose(3.0)
        jitter = FC.circular_span_deg(yaws0) if yaws0 else 0.0
        flips = vic.node.total_yaw_rejects - base_flips
        print(f"          yaw moved {jitter:.1f} deg while stationary, "
              f"{flips} flips\n")

        # -- 2. slide along the nose ----------------------------------------
        print("STEP 2/5  Slide the drone at least 40 cm in the direction its")
        print("          NOSE points. Keep it level and DO NOT rotate it.")
        input("          ENTER when it is sitting at the start point: ")
        start, _ = avg_pose(1.0)
        input("          Now slide it forward, then ENTER: ")
        end_p, yaws_n = avg_pose(1.0)
        nose = FC.analyze_slide(start, end_p, yaws_n) if start and end_p else None
        if nose and "error" in nose:
            print(f"          UNUSABLE: {nose['error']}")
        elif nose:
            print(f"          travelled {nose['travel_heading_deg']:+.1f} deg, "
                  f"reported yaw {nose['mean_yaw_deg']:+.1f} deg  ->  "
                  f"offset {nose['yaw_error_deg']:+.1f} deg\n")

        # -- 3. slide to its left -------------------------------------------
        print("STEP 3/5  Back to the start, then slide it 40 cm to ITS OWN LEFT")
        print("          (the drone's left, not yours). Again, no rotating.")
        input("          ENTER when at the start point: ")
        start2, _ = avg_pose(1.0)
        input("          Now slide it left, then ENTER: ")
        end2, yaws_l = avg_pose(1.0)
        left = (FC.analyze_slide(start2, end2, yaws_l, expected_offset_deg=90.0)
                if start2 and end2 else None)
        if left and "error" in left:
            print(f"          UNUSABLE: {left['error']}")
        elif left:
            print(f"          offset {left['yaw_error_deg']:+.1f} deg\n")

        # -- 4. lift --------------------------------------------------------
        input("STEP 4/5  Put it down, ENTER, then lift it ~40 cm and hold: ")
        low, _ = avg_pose(1.0)
        input("          Lift it now, hold steady, then ENTER: ")
        high, _ = avg_pose(1.0)
        lift_dz = (high[2] - low[2]) if (low and high) else None
        print(f"          dz = {lift_dz:+.3f} m\n" if lift_dz is not None else "")

        # -- 5. rotate in place ---------------------------------------------
        print("STEP 5/5  Hold the drone at one spot and rotate it SLOWLY through")
        print("          a full turn, keeping its centre as fixed as you can.")
        input("          ENTER, then start turning (10 s): ")
        pts = collect(10.0)
        origin = FC.fit_origin_offset(pts)
        if "error" in origin:
            print(f"          UNUSABLE: {origin['error']}\n")
        else:
            print(f"          origin offset {origin['offset_mag']*100:.1f} cm\n")

        print(FC.report(nose, left, lift_dz, origin,
                        vic.node.total_yaw_rejects, jitter))
    except (KeyboardInterrupt, EOFError):
        print("\naborted")
    finally:
        vic.shutdown()
    return 0



def run_motor_test(args):
    """
    Closed-loop sign test with the PROPS OFF and the drone in your hand.

    Measures the whole chain -- Vicon -> EKF -> position -> velocity -> attitude
    -> motor mix -- and answers one question: when displaced from its setpoint,
    does the drone try to tilt TOWARD the setpoint?

    Made convention-free by one piece of setup: the nose is held along world +X
    throughout, so physical yaw is 0 and the body frame equals the world frame.
    No quaternion order, handedness or firmware sign assumption is used.
    """
    try:
        import frame_check as FC
    except Exception as exc:
        print(f"frame_check.py not importable ({exc}).")
        return 1
    if not CFLIB_AVAILABLE:
        print(f"cflib not importable ({_CFLIB_IMPORT_ERROR}).")
        return 3

    print("\n" + "!" * 72)
    print("MOTOR TEST -- THE MOTORS WILL SPIN.")
    print("!" * 72)
    print("  * REMOVE ALL FOUR PROPELLERS. Check each one is off, by hand.")
    print("  * Hold the drone firmly, NOSE POINTING ALONG VICON +X, and keep")
    print("    that heading for the whole test. Do not rotate it.")
    print("  * You will move it around by hand while the motors run.")
    print("!" * 72)
    if input('Type exactly "PROPS OFF" to continue: ').strip() != "PROPS OFF":
        print("aborted")
        return 1

    vic = ViconThread(args.topic, args.expected_hz,
                      getattr(args, "max_yaw_rate", 720.0))
    if not vic.wait_for_first_pose(10.0):
        print("NO POSE RECEIVED.")
        vic.shutdown()
        return 1

    prepare_radio()
    cflib.crtp.init_drivers(enable_debug_driver=False)
    samples = []
    motors = {"m1": 0.0, "m2": 0.0, "m3": 0.0, "m4": 0.0}
    lock = threading.Lock()

    def on_motor(ts, data, cfg):
        with lock:
            for k in motors:
                motors[k] = data.get(f"motor.{k}", motors[k])

    try:
        with SyncCrazyflie(args.uri, cf=Crazyflie(rw_cache="./cache")) as scf:
            cf = scf.cf
            cf.param.set_value("stabilizer.estimator", "2")
            cf.param.set_value("stabilizer.controller", "1")
            cf.param.set_value("commander.enHighLevel", "0")
            time.sleep(0.3)

            lg = LogConfig(name="motors", period_in_ms=20)
            for v in ("motor.m1", "motor.m2", "motor.m3", "motor.m4"):
                lg.add_variable(v, "uint16_t")
            cf.log.add_config(lg)
            lg.data_received_cb.add_callback(on_motor)
            lg.start()

            stop = threading.Event()

            def feed():
                period = 1.0 / 100.0
                while not stop.is_set():
                    p = vic.latest()
                    if p is not None and (time.time() - p.recv_time) < 0.25:
                        try:
                            if args.pos_only or not p.quat_ok:
                                cf.extpos.send_extpos(p.x, p.y, p.z)
                            else:
                                cf.extpos.send_extpose(p.x, p.y, p.z,
                                                       p.qx, p.qy, p.qz, p.qw)
                        except Exception:
                            pass
                    time.sleep(period)
            t = threading.Thread(target=feed, daemon=True)
            t.start()

            print("[cf] resetting estimator...")
            cf.param.set_value("kalman.resetEstimation", "1")
            time.sleep(0.15)
            cf.param.set_value("kalman.resetEstimation", "0")
            time.sleep(2.5)

            p0 = vic.latest()
            yaw0 = p0.yaw_deg
            print(f"[cf] reported yaw with the nose on +X: {yaw0:+.1f} deg")
            if abs(FC.wrap180(yaw0)) > 25.0:
                print(f"      ^^ THIS IS ALREADY THE ANSWER: with the nose")
                print(f"         physically along +X, a correct rigid body")
                print(f"         reports ~0 deg, not {yaw0:+.1f}. The object's")
                print(f"         X axis is {FC.wrap180(yaw0):+.0f} deg off the nose.")
            _arm(cf, True)
            cf.commander.send_setpoint(0, 0, 0, 0)

            sp = (p0.x, p0.y, p0.z + 0.02)
            print("\nMove the drone around by hand, 15-40 cm from where it")
            print("started, in several directions. Keep the nose on +X.")
            print("Recording for 25 s...\n")
            end = time.time() + 25.0
            while time.time() < end:
                p = vic.latest()
                if p is None:
                    continue
                cf.commander.send_position_setpoint(sp[0], sp[1], sp[2], 0.0)
                ex, ey = sp[0] - p.x, sp[1] - p.y
                with lock:
                    m = (motors["m1"], motors["m2"], motors["m3"], motors["m4"])
                if sum(m) > 100:
                    samples.append((ex, ey) + m)
                sys.stdout.write(f"\r  err {math.hypot(ex, ey)*100:5.1f} cm  "
                                 f"motors {int(m[0]):5d} {int(m[1]):5d} "
                                 f"{int(m[2]):5d} {int(m[3]):5d}  "
                                 f"samples {len(samples):4d}   ")
                sys.stdout.flush()
                time.sleep(0.02)

            stop.set()
            cf.commander.send_stop_setpoint()
            try:
                cf.commander.send_notify_setpoint_stop()
            except Exception:
                pass
            _arm(cf, False)
            lg.stop()
    except Exception as exc:
        print(diagnose_radio_failure(exc, args.uri))
        vic.shutdown()
        return 4

    print("\n")
    print(FC.report_motor_test(FC.analyze_motor_response(samples)))
    vic.shutdown()
    return 0


# ==============================================================================
# MAIN
# ==============================================================================

def selfcheck() -> None:
    """
    Fail before the radio opens if this file is internally inconsistent.

    Catches a stale or half-applied copy: every attribute the control loop
    reads off the mocap wrapper must actually exist on it. Cheap, static, and
    it fires at startup instead of at the first supervise() tick -- which is
    after the drone is armed.

    Uses AST rather than a regex: a regex over the source also matches example
    code inside docstrings, which produced phantom failures the first time this
    was written.
    """
    import ast
    import inspect
    try:
        src = inspect.getsource(sys.modules[__name__])
        tree = ast.parse(src)
    except Exception:
        return  # can't read or parse our own source; not worth failing over

    want_thread, want_node = set(), set()
    for n in ast.walk(tree):
        if not isinstance(n, ast.Attribute):
            continue
        v = n.value
        if not isinstance(v, ast.Attribute):
            continue
        # self.vicon.node.<attr>
        if (v.attr == "node" and isinstance(v.value, ast.Attribute)
                and v.value.attr == "vicon"
                and isinstance(v.value.value, ast.Name)
                and v.value.value.id == "self"):
            want_node.add(n.attr)
        # self.vicon.<attr>
        elif (v.attr == "vicon" and isinstance(v.value, ast.Name)
                and v.value.id == "self" and n.attr != "node"):
            want_thread.add(n.attr)

    def provides(cls, cls_name):
        """
        Every attribute name the class actually provides.

        hasattr() on the CLASS sees methods, properties and class vars -- but
        NOT the instance attributes assigned in __init__ (or in a helper it
        calls, like _init_state). Checking with hasattr alone therefore reported
        counters such as total_yaw_rejects as "missing" on a perfectly complete
        file and refused to run: a false alarm from the very guard that exists
        to prevent one. So also collect every `self.X = ...` in the class body.
        """
        names = set(dir(cls))
        for node in ast.walk(tree):
            if not (isinstance(node, ast.ClassDef) and node.name == cls_name):
                continue
            for sub in ast.walk(node):
                if isinstance(sub, ast.Assign):
                    targets = sub.targets
                elif isinstance(sub, (ast.AnnAssign, ast.AugAssign)):
                    targets = [sub.target]
                else:
                    continue
                for t in targets:
                    if (isinstance(t, ast.Attribute)
                            and isinstance(t.value, ast.Name)
                            and t.value.id == "self"):
                        names.add(t.attr)
        return names

    thread_has = provides(ViconThread, "ViconThread")
    node_has = provides(ViconSource, "ViconSource")

    missing = [f"ViconThread.{a}" for a in want_thread if a not in thread_has]
    missing += [f"ViconSource.{a}" for a in want_node if a not in node_has]

    if missing:
        raise SystemExit(
            "\n".join([
                "",
                "=" * 70,
                "SELF-CHECK FAILED -- refusing to connect to the drone.",
                "=" * 70,
                "The control loop references attributes that do not exist:",
                *(f"    {m}" for m in sorted(missing)),
                "",
                "This file is stale or was only partially updated. Replace it",
                "with the current version and verify:",
                "    python3 crazyflie_vicon_teleop.py --version",
                "=" * 70,
            ]))


def main():
    ap = argparse.ArgumentParser(
        description="Vicon-guided keyboard teleop for Crazyflie 2.x",
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--uri", default=DEFAULT_URI)
    ap.add_argument("--topic", default=DEFAULT_TOPIC)
    ap.add_argument("--expected-hz", type=float, default=MOCAP_EXPECTED_HZ)
    ap.add_argument("--hover-z", type=float, default=0.60,
                    help="takeoff altitude for T, metres")
    ap.add_argument("--hold-ft", type=float, default=DEFAULT_HOLD_FT,
                    help="altitude for the H (hold) button, in FEET "
                         f"(default {DEFAULT_HOLD_FT})")
    ap.add_argument("--hold-z", type=float, default=None,
                    help="hold altitude in METRES; overrides --hold-ft")
    ap.add_argument("--bounds", type=float, nargs=6, metavar=(
        "XMIN", "XMAX", "YMIN", "YMAX", "ZMIN", "ZMAX"),
        help="absolute soft flight volume in Vicon world coordinates")
    ap.add_argument("--volume", type=float, nargs=3, metavar=("W", "D", "H"),
                    default=list(DEFAULT_VOLUME),
                    help="flight volume size, AUTO-CENTRED on the drone's "
                         "position at startup (default %(default)s). Ignored "
                         "if --bounds is given.")
    ap.add_argument("--keyboard", choices=["auto", "pygame", "termios"],
                    default="auto")
    ap.add_argument("--yaw-sign", type=int, choices=[1, -1], default=1,
                    help="flip if the drone yaws the wrong way (firmware "
                         "convention differs across versions)")
    ap.add_argument("--motor-test", action="store_true",
                    help="PROPS OFF bench test: measures whether the closed "
                         "loop actually pushes the drone toward its setpoint. "
                         "The definitive control-frame check.")
    ap.add_argument("--yaw-offset", type=float, default=0.0,
                    help="rotate the INJECTED quaternion by this many degrees "
                         "about Z. Empirical correction for a rigid body whose "
                         "X axis is not the nose. Prefer fixing Tracker.")
    ap.add_argument("--frame-test", action="store_true",
                    help="GUIDED BENCH TEST, no radio and no motors: measures "
                         "the constant yaw offset, frame handedness, Z sign and "
                         "rigid-body origin offset. Run this before blaming the "
                         "controller.")
    ap.add_argument("--check", action="store_true",
                    help="frame/units verification only -- no radio, no motors")
    ap.add_argument("--no-fly", action="store_true",
                    help="connect and feed the EKF but refuse to take off")
    ap.add_argument("--version", action="store_true",
                    help="print the file revision and exit")
    ap.add_argument("--extpose-hz", type=float, default=EXTPOSE_HZ,
                    help="rate at which mocap is injected into the EKF "
                         "(default %(default)s). The EKF DERIVES velocity from "
                         "these updates, so this rate limits velocity-estimate "
                         "quality -- and velocity is the 2nd cascade level.")
    ap.add_argument("--max-yaw-rate", type=float, default=720.0,
                    help="reject the quaternion when reported yaw changes "
                         "faster than this (deg/s). Catches mocap solver flips "
                         "from an ambiguous marker layout. Default %(default)s.")
    ap.add_argument("--pos-only", action="store_true",
                    help="inject position only, no quaternion. Diagnostic: if "
                         "hover improves, the rigid-body axes are misaligned.")
    ap.add_argument("--square-ft", type=float, default=PATTERN_SIDE_FT,
                    help="side length of the B (square) pattern, in FEET "
                         "(default %(default)s)")
    ap.add_argument("--circle-ft", type=float, default=PATTERN_RADIUS_FT,
                    help="RADIUS of the C (circle) pattern, in FEET "
                         "(default %(default)s)")
    ap.add_argument("--laps", type=int, default=1,
                    help="laps flown per B/C press (default %(default)s)")
    ap.add_argument("--pattern-speed", type=float, default=PATTERN_SPEED_MS,
                    help="speed along the shape, m/s (default %(default)s). "
                         "Keep it below POS_SPEED_MS or the setpoint slew "
                         "limit, not the shape, sets the pace.")
    ap.add_argument("--pattern", choices=["square", "circle"],
                    help="auto: take off, fly the shape --laps times, land, "
                         "quit. Identical path, tracking gate and geofence "
                         "check as the B/C keys -- no separate code path.")
    ap.add_argument("--diagnose", type=float, metavar="SECONDS", default=0.0,
                    help="auto: take off, hold, record SECONDS of hover to "
                         "hover_log.csv, land, then analyse and report why it "
                         "drifts")
    args, ros_args = ap.parse_known_args()

    print(f"[teleop] revision {REVISION}")
    if args.version:
        return 0
    selfcheck()

    # Feet -> metres exactly once, here at the boundary. Everything downstream
    # is metres.
    if args.hold_z is None:
        args.hold_z = args.hold_ft * M_PER_FT
    print(f"[teleop] hold altitude (H key): {args.hold_z:.3f} m "
          f"/ {args.hold_z / M_PER_FT:.2f} ft")

    # Shape geometry: validated and converted here, at the same boundary as the
    # hold altitude. Everything downstream is metres.
    if args.pattern and args.diagnose:
        print("--pattern and --diagnose are both autonomous flights; "
              "run one at a time.")
        return 2
    if args.square_ft <= 0.0 or args.circle_ft <= 0.0:
        print("--square-ft and --circle-ft must be positive.")
        return 2
    if args.pattern_speed <= 0.0:
        print("--pattern-speed must be positive.")
        return 2
    if args.laps < 1:
        print(f"[teleop] --laps {args.laps} makes no sense; using 1")
        args.laps = 1
    if args.pattern_speed > POS_SPEED_MS:
        print(f"[teleop] WARNING: --pattern-speed {args.pattern_speed:.2f} m/s "
              f"exceeds the {POS_SPEED_MS:.2f} m/s setpoint slew limit; the "
              f"shape will be flown slower than you asked and its corners "
              f"will be rounded.")
    print(f"[teleop] square (B key): {args.square_ft:.2f} ft side "
          f"= {args.square_ft * M_PER_FT:.3f} m   |   "
          f"circle (C key): {args.circle_ft:.2f} ft radius "
          f"= {args.circle_ft * M_PER_FT:.3f} m   |   "
          f"{args.laps} lap(s) at {args.pattern_speed:.2f} m/s")

    if args.frame_test:
        return run_frame_test(args)

    if args.motor_test:
        return run_motor_test(args)

    if args.check:
        return run_check(args)

    if not CFLIB_AVAILABLE:
        print(f"cflib is not importable ({_CFLIB_IMPORT_ERROR}).\n"
              f"  pip install cflib\n"
              f"(--check still works without it.)")
        return 3

    # --- Vicon first. No radio link until we know the pose stream is alive. ---
    vic = ViconThread(args.topic, args.expected_hz, args.max_yaw_rate)
    if not vic.wait_for_first_pose(10.0):
        print("NO POSE RECEIVED in 10 s. Refusing to connect to the drone.")
        vic.shutdown()
        return 1
    time.sleep(1.0)
    rate = vic.rate_hz()
    print(f"[vicon] streaming at {rate:.1f} Hz")
    if rate < 50.0:
        print(f"[vicon] WARNING: {rate:.1f} Hz is too low for position control. "
              f"You want >=50 Hz, ideally 100+.")
    # Trust the measurement over the CLI flag.
    vic.node.calibrate_rate(rate)

    # ---- Flight volume -------------------------------------------------------
    # Auto-centre on where the drone actually is unless told otherwise. This is
    # the fix for a Vicon origin that sits at a corner of the capture space.
    p0 = vic.latest()
    if args.bounds:
        box = Bounds(*args.bounds)
        origin = "explicit --bounds"
    else:
        box = Bounds.centered_on(p0.x, p0.y, *args.volume)
        args.bounds = [box.xmin, box.xmax, box.ymin, box.ymax, box.zmin, box.zmax]
        origin = (f"auto-centred on drone at ({p0.x:+.2f},{p0.y:+.2f}), "
                  f"size {args.volume[0]}x{args.volume[1]}x{args.volume[2]} m")
    print(f"[volume] {box.describe()}   ({origin})")
    print(f"[volume] drone at ({p0.x:+.2f},{p0.y:+.2f},{p0.z:+.2f}) m  "
          f"-> {'INSIDE' if not box.outside(p0.x, p0.y, p0.z) else 'OUTSIDE'}")
    print(f"[volume] escalation: >{GEOFENCE_MARGIN_M:.2f} m outside = auto-land, "
          f">{GEOFENCE_KILL_M:.2f} m outside = motors off")
    if box.outside(p0.x, p0.y, p0.z):
        print(f"[volume] WARNING: takeoff will be refused. Suggested:\n"
              f"         {Bounds.centered_on(p0.x, p0.y, *args.volume).as_cli()}")

    # ---- orientation integrity gate -----------------------------------------
    # Checked BEFORE the radio opens. A flipping quaternion inverts the position
    # loop, so arming into it is how you get an expanding spiral.
    if vic.node.total_yaw_rejects and not args.pos_only:
        print("\n" + "=" * 70)
        print("MOCAP ORIENTATION IS UNRELIABLE -- refusing to arm.")
        print("=" * 70)
        print(f"  {vic.node.total_yaw_rejects} impossible yaw jumps already, "
              f"peak {vic.node.max_yaw_rate_seen:.0f} deg/s, "
              f"while the drone has not even taken off.")
        print("  Your Vicon rigid body is rotationally AMBIGUOUS: the marker")
        print("  layout maps onto itself under rotation, so Tracker has two")
        print("  valid solutions and keeps swapping. Every swap inverts the")
        print("  frame the position controller works in.")
        print("")
        print("  FIX (do this): re-place markers so no rotation maps the set")
        print("  onto itself -- 4-5 markers at DIFFERENT HEIGHTS, irregular")
        print("  spacing. Then delete and re-create the rigid body in Tracker.")
        print("")
        print("  FLY NOW anyway, ignoring mocap orientation:")
        print("      python3 crazyflie_vicon_teleop.py --pos-only")
        print("=" * 70)
        vic.shutdown()
        return 5

    # ---- upright gate --------------------------------------------------------
    # The flip gate above catches an orientation that CHANGES impossibly. It
    # says nothing about one that is impossibly WRONG but perfectly steady --
    # a rigid body created with its Z axis inverted reports the drone upside
    # down, rock solid, with zero yaw rejects. Injecting that quaternion tells
    # the EKF the drone is inverted, and the attitude controller then drives
    # toward that "correction" the instant motors spool: a flip into the floor
    # at full thrust, not a drift.
    #
    # A drone that is about to take off is sitting on the ground, so its
    # reported tilt from vertical must be small. Uses only R[2][2], so no
    # roll/pitch sign or Euler-order convention is involved -- and near 180 deg
    # Euler roll wraps at +/-180, which is exactly where a naive check would
    # read plausible noise instead of an inversion.
    if p0 is not None and not args.pos_only:
        r22 = 1.0 - 2.0 * (p0.qx * p0.qx + p0.qy * p0.qy)
        tilt_deg = math.degrees(math.acos(max(-1.0, min(1.0, r22))))
        if tilt_deg > PREARM_TILT_DEG:
            print("\n" + "=" * 70)
            print("MOCAP SAYS THE DRONE IS NOT UPRIGHT -- refusing to arm.")
            print("=" * 70)
            print(f"  Reported tilt from vertical: {tilt_deg:.1f} deg "
                  f"(limit {PREARM_TILT_DEG:.0f} deg).")
            if tilt_deg > 120.0:
                print("  That is upside down. The rigid body's Z axis points DOWN.")
            print("")
            print("  The drone is sitting on the ground, so this is the RIGID")
            print("  BODY, not the drone. It was created from an inverted or")
            print("  badly tilted pose, and the axes are baked in that way.")
            print("")
            print("  Confirm with the drone's own accelerometer (no motors):")
            print("      python3 imu_tilt.py")
            print("  If the IMU says level and Vicon does not, it is the template.")
            print("")
            print("  FIX: stand the drone upright, flat and level, nose along")
            print("  Vicon +X, then DELETE and RE-CREATE the rigid body in")
            print("  Tracker. Editing it keeps the old template.")
            print("=" * 70)
            vic.shutdown()
            return 6

    kb = None
    teleop = None
    prepare_radio()
    cflib.crtp.init_drivers(enable_debug_driver=False)
    print(f"[cf] connecting to {args.uri} ...")
    try:
        with SyncCrazyflie(args.uri, cf=Crazyflie(rw_cache="./cache")) as scf:
            kb = make_keyboard(None if args.keyboard == "auto" else args.keyboard)
            teleop = Teleop(scf, vic, kb, args)
            teleop.configure()
            teleop.start_extpose_feed()
            time.sleep(1.0)

            if not teleop.reset_estimator_and_wait():
                print("Aborting: estimator never converged onto the Vicon pose.")
                return 2

            if args.pos_only:
                p0 = vic.latest()
                if p0 is not None and abs((p0.yaw_deg + 180) % 360 - 180) > 25.0:
                    print("\n" + "=" * 70)
                    print("--pos-only REQUIRES the drone to start facing world +X.")
                    print("=" * 70)
                    print(f"  Reported yaw is {p0.yaw_deg:+.1f} deg, not ~0.")
                    print("  Without the quaternion, the EKF's yaw is gyro-only and")
                    print("  kalman.resetEstimation initialises it to ZERO. If the")
                    print("  drone is not physically pointing along +X, the position")
                    print("  loop is rotated by that angle and WILL diverge -- which")
                    print("  is a fault introduced by this flag, not the one you are")
                    print("  trying to isolate.")
                    print("")
                    print("  Physically point the nose along Vicon +X and retry.")
                    print("  If the nose IS on +X and yaw still reads far from 0,")
                    print("  the rigid body itself is rotated by that amount --")
                    print("  that is your bug. Confirm with --frame-test.")
                    print("=" * 70)
                    return 6
            teleop.arm()
            teleop.recenter_setpoint()
            if args.no_fly:
                print("\n[--no-fly] Monitoring only. Watch ekf_err; it should "
                      "settle under 5 cm. Ctrl-C to exit.\n")
            teleop.run()
    except KeyboardInterrupt:
        print("\n[main] interrupted")
        if teleop:
            teleop.emergency_stop("KeyboardInterrupt")
    except Exception as exc:
        if teleop is None:
            # Failed before the link was up: no motors involved, so print the
            # targeted remedy instead of three nested libusb tracebacks.
            print(diagnose_radio_failure(exc, args.uri))
            return 4
        print(f"\n[main] FATAL: {exc}")
        teleop.emergency_stop(f"exception: {exc}")
        raise
    finally:
        if teleop:
            teleop.cleanup()
            if teleop.abort_reason:
                print(f"[main] aborted: {teleop.abort_reason}")
            if teleop.samples:
                if teleop.write_samples("hover_log.csv"):
                    try:
                        import hover_diagnostics
                        print(hover_diagnostics.report(
                            hover_diagnostics.analyze(teleop.samples)))
                    except Exception as exc:
                        print(f"[diagnose] analysis skipped ({exc}). Run:\n"
                              f"    python3 hover_diagnostics.py hover_log.csv")
                else:
                    print("[diagnose] too few samples to analyse "
                          "-- did it abort early?")
        if kb:
            kb.close()
        vic.shutdown()
        print("[main] done")
    return 0


if __name__ == "__main__":
    sys.exit(main())
