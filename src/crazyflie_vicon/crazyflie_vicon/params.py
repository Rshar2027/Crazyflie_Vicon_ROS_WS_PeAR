"""Parameter schemas for the crazyflie_vicon nodes.

WHY THIS FILE EXISTS
--------------------
Every one of these tools used to take its settings from argparse. Moving to
ROS means those settings become *node parameters*, which is better here in
three ways that matter:

  * they are declared, typed and described, so `ros2 param describe` answers
    "what does this do?" without opening the source;
  * they can be set from a launch file or a YAML file, so a flight
    configuration is a file you can diff and commit rather than a shell line
    somebody has to remember;
  * they are visible at runtime (`ros2 param list`), so what a running node is
    actually doing is inspectable instead of inferred.

WHAT IS DELIBERATELY NOT A PARAMETER
------------------------------------
The safety thresholds in teleop_core (MIN_FLIP_DEG, PREARM_TILT_DEG,
GEOFENCE_KILL_M, ...) stay module constants. They are not tuning knobs, they
are the reasons the vehicle survives, and a parameter is an invitation to turn
one off from the command line at 2 a.m. Change them in the source, with the
comment explaining the value sitting right next to it, or not at all.

SENTINELS
---------
ROS 2 parameters have no "unset" for a typed value, and an empty double array
has no inferable type. So two defaults carry a sentinel meaning instead:

  hold_z  = 0.0                    -> derive from hold_ft
  bounds  = [0, 0, 0, 0, 0, 0]     -> no explicit box; auto-centre via `volume`

Both are meaningless as real values (a zero-height hold, a zero-size box), so
nothing legitimate is being shadowed.
"""

from types import SimpleNamespace

from rcl_interfaces.msg import ParameterDescriptor


DEFAULT_URI = 'radio://0/80/2M/E7E7E7E701'
DEFAULT_TOPIC = '/vicon/crazyflie_001_n1/crazyflie_001_n1'

# A parameter is (name, default, description). The default's Python type is
# what ROS infers the parameter type from, so 1 vs 1.0 matters.

#: Shared by every node that listens to the mocap stream.
MOCAP_PARAMS = [
    ('topic', DEFAULT_TOPIC,
     'Vicon pose topic (geometry_msgs/PoseStamped) to subscribe to.'),
    ('expected_hz', 100.0,
     'Rate the mocap stream is expected to publish at. Sets the initial '
     'dropout threshold; the teleop re-calibrates it from the measured rate.'),
]

#: Everything the teleop flight node and its bench tests understand.
TELEOP_PARAMS = MOCAP_PARAMS + [
    ('uri', DEFAULT_URI,
     'Crazyradio URI of the drone.'),
    ('hover_z', 0.60,
     'Takeoff altitude for the T key, in metres.'),
    ('hold_ft', 2.0,
     'Altitude for the H (hold) button, in FEET.'),
    ('hold_z', 0.0,
     'Hold altitude in METRES. Overrides hold_ft when > 0.'),
    ('bounds', [0.0] * 6,
     'Absolute soft flight volume in Vicon world coordinates: '
     '[xmin, xmax, ymin, ymax, zmin, zmax]. All-zero means "unset" -- the box '
     'is then auto-centred on the drone using `volume`.'),
    ('volume', [2.0, 2.0, 1.20],
     'Flight volume size [width_x, depth_y, ceiling_z] in metres, '
     'AUTO-CENTRED on the drone at startup. Ignored when `bounds` is set.'),
    ('keyboard', 'auto',
     'Keyboard backend: auto | pygame | termios.'),
    ('yaw_sign', 1,
     'Flip to -1 if the drone yaws the wrong way (the CRTP setpoint yaw '
     'convention differs across firmware versions). Verify with props OFF.'),
    ('yaw_offset', 0.0,
     'Rotate the INJECTED quaternion by this many degrees about Z. An '
     'empirical correction for a rigid body whose X axis is not the nose. '
     'Prefer fixing the template in Tracker.'),
    ('extpose_hz', 50.0,
     'Rate at which mocap is injected into the EKF. The EKF DERIVES velocity '
     'from these updates, so this rate bounds velocity-estimate quality.'),
    ('max_yaw_rate', 720.0,
     'Reject the quaternion when reported yaw changes faster than this '
     '(deg/s). Catches mocap solver flips from an ambiguous marker layout.'),
    ('pos_only', False,
     'Inject position only, no quaternion. Diagnostic: if hover improves, the '
     'rigid-body axes are misaligned.'),
    ('no_fly', False,
     'Connect and feed the EKF but refuse to take off.'),
    ('diagnose', 0.0,
     'Auto mode: take off, hold, record this many seconds of hover, land, '
     'then analyse and report why it drifts. 0 disables.'),
]


def declare_args(node, spec):
    """Declare `spec` on `node` and return the values as an attribute bag.

    The flight logic was written against an argparse Namespace, so this hands
    back the same shape. That is not laziness: it keeps the ROS boundary
    exactly one function wide and leaves the safety-critical code below it
    untouched, and therefore still trustworthy.
    """
    out = {}
    for name, default, description in spec:
        node.declare_parameter(
            name, default, ParameterDescriptor(description=description))
        out[name] = node.get_parameter(name).value
    return SimpleNamespace(**out)


def normalise_teleop_args(args):
    """Resolve the sentinels documented at the top of this file.

    Feet become metres exactly once, here at the boundary, so everything
    downstream is metric. Mixing units inside a control loop is how you lose
    vehicles.
    """
    if not args.hold_z or args.hold_z <= 0.0:
        args.hold_z = args.hold_ft * 0.3048

    # An all-zero box is the "not set" sentinel, not a zero-size flight volume.
    bounds = list(args.bounds) if args.bounds else []
    args.bounds = bounds if (len(bounds) == 6 and any(bounds)) else None

    args.volume = list(args.volume) if args.volume else [2.0, 2.0, 1.20]

    if args.keyboard not in ('auto', 'pygame', 'termios'):
        raise ValueError(
            f'keyboard must be auto|pygame|termios, got {args.keyboard!r}')
    if args.yaw_sign not in (1, -1):
        raise ValueError(f'yaw_sign must be 1 or -1, got {args.yaw_sign!r}')
    return args
