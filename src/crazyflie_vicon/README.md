# crazyflie_vicon

Vicon-guided Crazyflie teleoperation and the bench diagnostics that make it safe
to arm. Every tool is a ROS 2 node, driven by ROS parameters.

This package replaces the standalone scripts that used to sit at the workspace
root. They are kept, unmodified, in [`legacy/`](../../legacy/) — nothing was
deleted.

## Build

```bash
source /opt/ros/humble/setup.bash
cd ~/vicon_ros_ws
colcon build --packages-select crazyflie_vicon
source install/setup.bash
```

## The tools

| Command | Radio? | Motors? | What it answers |
|---|---|---|---|
| `ros2 run crazyflie_vicon vicon_monitor` | no | no | Is the pose stream fast, fresh and gap-free? |
| `ros2 run crazyflie_vicon vicon_probe` | no | no | Is the rigid body stationary, upright, and free of solver flips? |
| `ros2 run crazyflie_vicon preflight_check` | no | no | Do the axes mean what the flight code assumes? (live readout, move it by hand) |
| `ros2 run crazyflie_vicon frame_test` | no | no | What is the constant yaw offset, handedness, Z sign, origin offset? (guided, 5 steps) |
| `ros2 run crazyflie_vicon tilt_origin_check` | no | no | Is a reported tilt the *template* or the *world calibration*? |
| `ros2 run crazyflie_vicon imu_tilt` | **yes** | no | Does the drone's own accelerometer agree with Vicon? |
| `ros2 run crazyflie_vicon motor_test` | **yes** | **YES** | Does the closed loop push *toward* the setpoint? (**PROPS OFF**) |
| `ros2 run crazyflie_vicon teleop` | **yes** | **YES** | Fly it. |
| `ros2 run crazyflie_vicon hover_analyze` | no | no | Why does it drift? (offline, reads a hover CSV) |
| `ros2 run crazyflie_vicon radio_doctor` | — | no | Who is holding the Crazyradio? |
| `ros2 run crazyflie_vicon ground_sender` | no | no | Forward the pose stream to a vehicle over UDP. |
| `ros2 run crazyflie_vicon version` | no | no | Which revision of the flight code is installed? |

## First flight protocol

Do not skip these. Each one rules out a failure that the next one cannot see.

```bash
# 0. stream up, in its own terminal, left running
ros2 launch crazyflie_vicon vicon_stack.launch.py hostname:=192.168.10.1

# 1. is the rigid body sane?           no radio, no motors
ros2 run crazyflie_vicon vicon_probe --ros-args -p duration:=30.0

# 2. do the axes mean what we think?   no radio, no motors
ros2 run crazyflie_vicon preflight_check

# 3. feed the EKF but never spin a motor
ros2 run crazyflie_vicon teleop --ros-args -p no_fly:=true
#    watch ekf_err; it should settle under 5 cm

# 4. props OFF, in your hand: does the loop push the right way?
ros2 run crazyflie_vicon motor_test

# 5. props on, tether or net, low ceiling
ros2 run crazyflie_vicon teleop --ros-args -p "volume:=[1.5, 1.5, 0.8]"
```

## Parameters

Everything that used to be a command-line flag is a node parameter. They are
declared with descriptions, so the source is not the documentation:

```bash
ros2 param list /crazyflie_teleop
ros2 param describe /crazyflie_teleop max_yaw_rate
ros2 param get /crazyflie_teleop bounds
```

Set them inline, or from the file you can commit and diff:

```bash
ros2 run crazyflie_vicon teleop --ros-args -p hover_z:=0.5 -p yaw_sign:=-1
ros2 run crazyflie_vicon teleop --ros-args \
    --params-file $(ros2 pkg prefix --share crazyflie_vicon)/config/crazyflie_vicon.yaml
```

Two defaults carry a sentinel meaning, because a ROS parameter has no "unset":

* `hold_z: 0.0` — derive the hold altitude from `hold_ft` instead.
* `bounds: [0,0,0,0,0,0]` — no explicit box; auto-centre one on the drone using
  `volume`.

**Safety thresholds are deliberately not parameters.** `PREARM_TILT_DEG`,
`MIN_FLIP_DEG`, `GEOFENCE_KILL_M` and friends live in `teleop_core.py` as
constants, next to the comment explaining the value. They are the reasons the
vehicle survives, not tuning knobs, and a parameter is an invitation to turn one
off from the command line at 2 a.m.

## Launch files

Launch covers the stacks you leave running. It deliberately does **not** cover
the interactive tools:

| File | Starts |
|---|---|
| `vicon_stack.launch.py` | `vicon_receiver` client + `vicon_monitor` |
| `vicon_probe.launch.py` | a passive capture + report |
| `ground_bridge.launch.py` | the UDP pose forwarder |

There is no `teleop.launch.py`, and that is on purpose: `ros2 launch` does not
give a child process a usable stdin, so a launched teleop would come up looking
healthy and silently ignore every key — including SPACE, the e-stop. Anything
that reads the keyboard (`teleop`, `preflight_check`, `frame_test`,
`motor_test`) is run with `ros2 run`, from a terminal you are sitting at.

## Layout

```
crazyflie_vicon/
  params.py          parameter schemas + the sentinel rules
  teleop_core.py     the flight code: mocap source, watchdogs, gates, control loop
  frame_check.py     rigid-body frame maths (no ROS)
  tilt_analysis.py   tilt template-vs-world discriminator (no ROS)
  hover_diagnostics.py  hover-drift analysis (no ROS)
  radio_tools.py     Crazyradio USB diagnosis (no ROS)
  nodes/             one thin module per executable
```

The analysis modules carry no ROS import on purpose: they are the parts worth
testing, and they are tested without a ROS graph.

## Tests

```bash
colcon test --packages-select crazyflie_vicon
colcon test-result --verbose --test-result-base build/crazyflie_vicon
```

`test/scripts/check_*.py` are the original standalone check programs, which
inject known defects into synthetic rigid bodies and verify the recovered
numbers. `test/test_checks.py` runs each as a subprocess under pytest. You can
still run any of them directly while debugging:

```bash
python3 src/crazyflie_vicon/test/scripts/check_flip_guard.py
```
