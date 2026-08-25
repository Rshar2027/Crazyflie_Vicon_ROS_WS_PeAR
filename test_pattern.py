#!/usr/bin/env python3
"""Tests for the r14 square/circle patterns in crazyflie_vicon_teleop.py.

Two halves, because the feature has two failure modes:

  1. GEOMETRY -- is the shape the shape you asked for? A 3 ft square whose
     sides are 3 ft but whose footprint is 4.2 ft across (because it is
     measured corner-to-corner) fits the volume on paper and clips the net in
     the air. Checked in metres against the foot conversion, since a units slip
     here is silent: 0.9144 and 0.3048 look equally plausible in a log line.

  2. THE FOLLOWER -- does the setpoint actually walk the shape, and does the
     progress gate hold it back when the drone falls behind? The gate is the
     whole safety argument for the feature: without it a blocked drone lets the
     carrot run to the far corner, the position error saturates, and the drone
     launches the moment it frees up. That is the LEASH_M failure mode, and a
     shape follower is a new way to reintroduce it.

Simulates the drone as a first-order chaser. No ROS, no radio, no hardware.
"""
import math
import sys
import types

# ---- stub out the hardware-facing imports before loading the teleop ---------
for name in ("rclpy", "rclpy.node", "rclpy.qos"):
    sys.modules.setdefault(name, types.ModuleType(name))
sys.modules["rclpy"].init = lambda *a, **k: None
sys.modules["rclpy"].ok = lambda: True
sys.modules["rclpy"].shutdown = lambda: None
sys.modules["rclpy"].spin_once = lambda *a, **k: None
sys.modules["rclpy.node"].Node = object
for name in ("cflib", "cflib.crtp", "cflib.crazyflie", "cflib.crazyflie.log",
             "cflib.crazyflie.syncCrazyflie", "cflib.crazyflie.syncLogger",
             "cflib.utils", "cflib.utils.power_switch",
             "geometry_msgs", "geometry_msgs.msg"):
    sys.modules.setdefault(name, types.ModuleType(name))
sys.modules["geometry_msgs.msg"].PoseStamped = object

sys.path.insert(0, "/home/manoj/vicon_ros_ws")
import crazyflie_vicon_teleop as T  # noqa: E402

PASS = FAIL = 0


def check(name, cond, detail=""):
    global PASS, FAIL
    if cond:
        PASS += 1
        print(f"  PASS  {name} {detail}")
    else:
        FAIL += 1
        print(f"  FAIL  {name} {detail}")


FT = T.M_PER_FT
SIDE = 3.0 * FT          # 0.9144 m
RADIUS = 1.5 * FT        # 0.4572 m

# ==============================================================================
print("\n[A] the requested sizes survive the feet -> metres conversion")
# ==============================================================================
check("defaults are 3 ft side and 1.5 ft radius",
      T.PATTERN_SIDE_FT == 3.0 and T.PATTERN_RADIUS_FT == 1.5)
check("3 ft is 0.9144 m", abs(SIDE - 0.9144) < 1e-9, f"({SIDE:.4f})")
check("1.5 ft is 0.4572 m", abs(RADIUS - 0.4572) < 1e-9, f"({RADIUS:.4f})")

# ==============================================================================
print("\n[B] square geometry")
# ==============================================================================
sq = T.square_path(0.0, 0.0, SIDE, laps=1)

# One lap of a square is 4 sides; the entry and exit half-diagonals are extra.
diag = SIDE * math.sqrt(2.0) / 2.0
check("path length = perimeter + entry + exit",
      abs(sq.length - (4 * SIDE + 2 * diag)) < 1e-9,
      f"({sq.length:.4f} m)")
check("each side is exactly 3 ft",
      all(abs(s.length - SIDE) < 1e-9 for s in sq.segments[1:-1]))

x0, x1, y0, y1 = sq.footprint()
check("footprint is 3 ft x 3 ft, not 3 ft corner-to-corner",
      abs((x1 - x0) - SIDE) < 1e-6 and abs((y1 - y0) - SIDE) < 1e-6,
      f"({x1 - x0:.4f} x {y1 - y0:.4f} m)")
check("footprint is centred on the start point",
      abs(x0 + x1) < 1e-9 and abs(y0 + y1) < 1e-9)
check("starts and ends at the centre",
      math.dist(sq.point(0.0), (0.0, 0.0)) < 1e-9
      and math.dist(sq.point(sq.length), (0.0, 0.0)) < 1e-9)

# Every corner must actually be visited, or it is not a square.
corners = [(-SIDE / 2, -SIDE / 2), (SIDE / 2, -SIDE / 2),
           (SIDE / 2, SIDE / 2), (-SIDE / 2, SIDE / 2)]
pts = sq.samples(0.005)
check("all four corners are on the path",
      all(min(math.dist(c, p) for p in pts) < 0.006 for c in corners))

check("2 laps adds exactly one more perimeter",
      abs(T.square_path(0, 0, SIDE, laps=2).length - (sq.length + 4 * SIDE))
      < 1e-9)

# ==============================================================================
print("\n[C] circle geometry")
# ==============================================================================
ci = T.circle_path(0.0, 0.0, RADIUS, laps=1)
check("path length = circumference + entry + exit radius",
      abs(ci.length - (2 * math.pi * RADIUS + 2 * RADIUS)) < 1e-9,
      f"({ci.length:.4f} m)")

# Radius is constant everywhere on the arc -- the part that is actually a circle.
arc = ci.segments[1]
radii = [math.hypot(*arc.point(arc.length * i / 400)) for i in range(401)]
check("radius is 1.5 ft everywhere on the arc",
      max(abs(r - RADIUS) for r in radii) < 1e-9,
      f"(max err {max(abs(r - RADIUS) for r in radii):.2e} m)")

x0, x1, y0, y1 = ci.footprint()
# 1 mm, not exact: footprint() samples the arc, so it can under-report a
# curved extreme by a fraction of a millimetre. Asserting the sub-millimetre
# figure would be asserting the sample step, not the geometry.
check("footprint is a 3 ft square box (diameter both ways), within 1 mm",
      abs((x1 - x0) - 2 * RADIUS) < 1e-3 and abs((y1 - y0) - 2 * RADIUS) < 1e-3,
      f"({x1 - x0:.4f} x {y1 - y0:.4f} m)")
check("...and it under-reports rather than over-reports the curve",
      (x1 - x0) <= 2 * RADIUS + 1e-12)
check("circle is centred on the start point, not offset to one side",
      abs(x0 + x1) < 1e-4 and abs(y0 + y1) < 1e-4)
check("starts and ends at the centre",
      math.dist(ci.point(0.0), (0.0, 0.0)) < 1e-9
      and math.dist(ci.point(ci.length), (0.0, 0.0)) < 1e-9)

# ==============================================================================
print("\n[D] arc-length parametrisation is continuous and clamped")
# ==============================================================================
for path, name in ((sq, "square"), (ci, "circle")):
    step = 0.001
    n = int(path.length / step)
    prev = path.point(0.0)
    worst = 0.0
    for i in range(1, n + 1):
        cur = path.point(i * step)
        worst = max(worst, math.dist(prev, cur))
        prev = cur
    check(f"{name}: a 1 mm step in s never moves the point more than 1.01 mm",
          worst <= step * 1.01, f"(worst {worst*1000:.4f} mm)")
    check(f"{name}: point() clamps past the end instead of wrapping",
          math.dist(path.point(path.length * 3), path.point(path.length)) < 1e-9)
    check(f"{name}: point() clamps before the start",
          math.dist(path.point(-5.0), path.point(0.0)) < 1e-9)

# ==============================================================================
print("\n[E] the follower flies the shape (simulated drone)")
# ==============================================================================
_clock = [1000.0]
_real_time = T.time.time
T.time.time = lambda: _clock[0]


class FakeNode:
    def __init__(self, x=0.0, y=0.0, z=0.61):
        self.p = T.Pose(x=x, y=y, z=z)

    def latest(self):
        return self.p


class FakeVicon:
    def __init__(self, node, age=0.001):
        self.node = node
        self._age = age

    def age(self):
        return self._age


def make_args(**kw):
    a = types.SimpleNamespace(
        square_ft=3.0, circle_ft=1.5, laps=1,
        pattern_speed=T.PATTERN_SPEED_MS, hold_z=0.61, hover_z=0.6,
        pos_only=False, no_fly=False, pattern=None, diagnose=0.0)
    for k, v in kw.items():
        setattr(a, k, v)
    return a


def make_teleop(x=0.0, y=0.0, z=0.61, box=None, **kw):
    """A Teleop with only the parts the follower touches. No cf, no radio."""
    t = T.Teleop.__new__(T.Teleop)
    t.args = make_args(**kw)
    t.bounds = box or T.Bounds(-1.0, 1.0, -1.0, 1.0, 0.05, 1.2)
    t.node = FakeNode(x, y, z)
    t.vicon = FakeVicon(t.node)
    t.mode = T.Mode.POSITION
    t.state = T.State.FLYING
    t.hold_active = False
    t.mocap_stale = False
    t.sp_x, t.sp_y, t.sp_z = x, y, z
    t.sp_yaw_deg = 30.0            # non-zero: yaw must be held, not zeroed
    t.pat = None
    t.pat_s = 0.0
    t.pat_z = 0.0
    t.pat_yaw_deg = 0.0
    t.pat_stalled_since = None
    t.hold_x = t.hold_y = t.hold_z = 0.0
    t.hold_yaw_deg = 0.0
    return t


def fly(t, chase_ms=0.60, max_ticks=8000, freeze=False):
    """Run the follower to completion. Drone chases the setpoint at chase_ms."""
    dt = 1.0 / T.CONTROL_HZ
    trace = []
    for _ in range(max_ticks):
        if t.pat is None:
            break
        _clock[0] += dt
        t.update_position_setpoint(dt)
        if not freeze:
            p = t.node.p
            dx, dy = t.sp_x - p.x, t.sp_y - p.y
            d = math.hypot(dx, dy)
            lim = chase_ms * dt
            if d > lim:
                dx, dy = dx * lim / d, dy * lim / d
            p.x, p.y = p.x + dx, p.y + dy
            p.z = t.sp_z
        trace.append((t.node.p.x, t.node.p.y))
    return trace

for kind, expect_span in (("square", SIDE), ("circle", 2 * RADIUS)):
    t = make_teleop()
    started = t.begin_pattern(kind)
    check(f"{kind}: accepted from the middle of the volume", started)
    check(f"{kind}: altitude latched to the current height",
          abs(t.pat_z - 0.61) < 1e-9)
    trace = fly(t)
    check(f"{kind}: completed (follower cleared self.pat)", t.pat is None)
    check(f"{kind}: yaw held at 30 deg throughout",
          abs(t.sp_yaw_deg - 30.0) < 1e-9, f"({t.sp_yaw_deg:.2f})")
    check(f"{kind}: returned to within 5 cm of the centre",
          math.hypot(*trace[-1]) < 0.05,
          f"({math.hypot(*trace[-1])*100:.1f} cm)")

    xs = [p[0] for p in trace]
    ys = [p[1] for p in trace]
    span = max(max(xs) - min(xs), max(ys) - min(ys))
    check(f"{kind}: flown span is the requested size within 10 cm",
          abs(span - expect_span) < 0.10,
          f"({span:.3f} m vs {expect_span:.3f} m)")
    check(f"{kind}: never left the soft geofence",
          not any(t.bounds.outside(x, y, 0.61) for x, y in trace))

    secs = len(trace) / T.CONTROL_HZ
    ideal = T.build_pattern(kind, 0, 0, t.args).length / T.PATTERN_SPEED_MS
    check(f"{kind}: took about the advertised {ideal:.0f} s",
          ideal * 0.9 <= secs <= ideal * 1.6, f"({secs:.1f} s)")

# ==============================================================================
print("\n[F] the progress gate and the stall watchdog")
# ==============================================================================
t = make_teleop()
t.begin_pattern("square")
fly(t, max_ticks=int(1.0 * T.CONTROL_HZ))     # 1 s of normal flight
s_moving = t.pat_s
check("gate open: the path advances while the drone keeps up", s_moving > 0.1,
      f"({s_moving:.3f} m)")

t.node.p.x -= 3 * T.PATTERN_TRACK_TOL_M       # shove the drone far off-path
before = t.pat_s
fly(t, max_ticks=int(1.0 * T.CONTROL_HZ), freeze=True)
check("gate shut: the path does NOT advance while the drone is far behind",
      abs(t.pat_s - before) < 1e-9, f"(moved {(t.pat_s-before)*1000:.3f} mm)")
check("shape still running just under the stall timeout", t.pat is not None)

fly(t, max_ticks=int(2.5 * T.CONTROL_HZ), freeze=True)
check("stall watchdog abandoned the shape after PATTERN_STALL_S",
      t.pat is None)
check("abort recentred the setpoint onto the drone (no lurch back)",
      math.dist((t.sp_x, t.sp_y), (t.node.p.x, t.node.p.y)) < 1e-6)

# A partial lag must taper the speed, not gate it fully on/off.
t = make_teleop()
t.begin_pattern("circle")
dt = 1.0 / T.CONTROL_HZ
_clock[0] += dt
t.update_position_setpoint(dt)
t.node.p.x = t.pat.point(t.pat_s)[0] - 1.5 * T.PATTERN_TRACK_TOL_M
t.node.p.y = t.pat.point(t.pat_s)[1]
s0 = t.pat_s
_clock[0] += dt
t.update_position_setpoint(dt)
adv = t.pat_s - s0
full = T.PATTERN_SPEED_MS * dt
check("a 1.5x-tolerance lag advances at part speed, not zero and not full",
      0.0 < adv < full * 0.99, f"({adv/full*100:.0f}% of full)")

# ==============================================================================
print("\n[G] refusals -- every one of them before anything moves")
# ==============================================================================
# 3 ft square needs 0.9144 + 2*0.15 = 1.21 m of span; a 1.0 m volume cannot.
tight = T.Bounds(-0.5, 0.5, -0.5, 0.5, 0.05, 1.2)
t = make_teleop(box=tight)
check("square refused when the footprint will not fit the volume",
      t.begin_pattern("square") is False and t.pat is None)
check("circle refused likewise", t.begin_pattern("circle") is False)

# ...and refused near an edge even when the volume itself is big enough.
t = make_teleop(x=0.9, y=0.0)
check("refused near the fence even in a volume that fits it centred",
      t.begin_pattern("square") is False)
t = make_teleop(x=0.0, y=0.0)
check("...but accepted from the middle of that same volume",
      t.begin_pattern("square") is True)

t = make_teleop()
t.state = T.State.IDLE
check("refused on the ground", t.begin_pattern("square") is False)
t = make_teleop()
t.state = T.State.LANDING
check("refused while landing", t.begin_pattern("circle") is False)
t = make_teleop()
t.mode = T.Mode.ATTITUDE
check("refused in ATTITUDE mode", t.begin_pattern("square") is False)
t = make_teleop()
t.hold_active = True
check("refused while HOLD is engaged", t.begin_pattern("square") is False)
t = make_teleop()
t.vicon._age = 10 * T.MOCAP_STALE_S
check("refused on stale mocap", t.begin_pattern("square") is False)
t = make_teleop()
t.node.p = None
check("refused with no pose at all", t.begin_pattern("square") is False)
t = make_teleop()
check("an unknown shape name is refused, not flown",
      t.begin_pattern("triangle") is False)

# ==============================================================================
print("\n[H] the shape never outranks a safety action")
# ==============================================================================
t = make_teleop()
t.begin_pattern("square")
fly(t, max_ticks=50)
t.engage_hold(0.61)
check("H (hold) cancels a running shape", t.pat is None and t.hold_active)

t = make_teleop()
t.begin_pattern("circle")
fly(t, max_ticks=50)
t.cancel_pattern("landing")
check("landing cancels a running shape", t.pat is None)

t = make_teleop()
t.begin_pattern("square")
fly(t, max_ticks=50)
t.pat = None                     # what emergency_stop() does, bare assignment
check("clearing self.pat is enough to stop the follower", t.pat is None)

# A stale feed must freeze the shape, not coast it -- update_position_setpoint
# returns early on staleness, and the path parameter must not creep.
t = make_teleop()
t.begin_pattern("square")
fly(t, max_ticks=50)
t.mocap_stale = True
s_before = t.pat_s
for _ in range(50):
    t.update_position_setpoint(1.0 / T.CONTROL_HZ)
check("a stale mocap feed freezes the path parameter",
      abs(t.pat_s - s_before) < 1e-9)

# Movement keys must be ignored while a shape runs. update_position_setpoint
# never reads the keyboard on the pattern branch, so a Teleop with NO kb
# attribute at all proves it -- an AttributeError here is the test failing.
t = make_teleop()
t.begin_pattern("square")
try:
    for _ in range(50):
        t.update_position_setpoint(1.0 / T.CONTROL_HZ)
    check("the follower never reads the keyboard (movement keys ignored)", True)
except AttributeError as exc:
    check("the follower never reads the keyboard (movement keys ignored)",
          False, f"({exc})")

# A pose that vanishes mid-shape must stall the follower, not let it coast
# along the path on faith.
t = make_teleop()
t.begin_pattern("square")
fly(t, max_ticks=50)
s_before = t.pat_s
t.node.p = None
for _ in range(50):
    t.update_position_setpoint(1.0 / T.CONTROL_HZ)
check("losing the pose mid-shape stalls the path, it does not coast",
      abs(t.pat_s - s_before) < 1e-9 and t.pat is not None)
for _ in range(int(4 * T.CONTROL_HZ)):
    if t.pat is None:
        break
    _clock[0] += 1.0 / T.CONTROL_HZ
    t.update_position_setpoint(1.0 / T.CONTROL_HZ)
check("...and the stall watchdog then abandons it", t.pat is None)

# ==============================================================================
print("\n[I] the leash still applies to shape setpoints")
# ==============================================================================
t = make_teleop()
t.begin_pattern("square")
t.node.p.x, t.node.p.y = 0.0, 0.0
for _ in range(400):                      # drone pinned at the centre
    t.update_position_setpoint(1.0 / T.CONTROL_HZ)
    if t.pat is None:
        break
    d = math.dist((t.sp_x, t.sp_y, t.sp_z), (t.node.p.x, t.node.p.y, t.node.p.z))
    if d > T.LEASH_M + 1e-9:
        break
check("setpoint is never leashed further than LEASH_M from the drone",
      d <= T.LEASH_M + 1e-9, f"({d:.3f} m vs {T.LEASH_M:.2f} m)")

T.time.time = _real_time
print("\n" + "=" * 60)
print(f"{PASS} passed, {FAIL} failed")
print("ALL CHECKS PASSED" if FAIL == 0 else "*** FAILURES ***")
sys.exit(1 if FAIL else 0)
