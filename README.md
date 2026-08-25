# vicon_ros_ws

Vicon-guided Crazyflie flight. This file is the command reference: how to get
the workstation talking to the Vicon PC, the ROS 2 commands that fly the drone,
and the older standalone Python invocations that do the same thing without a
ROS graph.

The flight code and its own documentation live in
[`src/crazyflie_vicon/`](src/crazyflie_vicon/README.md). The pre-ROS scripts are
kept verbatim in [`legacy/`](legacy/README.md).

**Read `src/crazyflie_vicon/README.md` before you arm motors.** Mocap fails
hard, not soft — one occluded marker and the EKF's position innovation
explodes. The first-flight protocol there exists because of that.

---

## Quick start

Three terminals. Every terminal needs both `source` lines first.

```bash
# every terminal
source /opt/ros/humble/setup.bash
source ~/vicon_ros_ws/install/setup.bash
```

```bash
# terminal 1 — the Vicon stream, left running
ros2 launch vicon_receiver client.launch.py

# terminal 2 — confirm pose is arriving
ros2 topic hz /vicon/crazyflie_001_n1/crazyflie_001_n1

# terminal 3 — fly (sit at this one; it reads the keyboard)
ros2 run crazyflie_vicon teleop
```

`SPACE` is the emergency stop. Know where it is before you press `T`.

---

## 1. Workstation setup — connecting to Vicon

The Vicon PC serves the DataStream SDK; the workstation is a client on the same
wired subnet. Wi-Fi is irrelevant to this — the mocap link is the Ethernet
cable.

| What | Value |
|---|---|
| Vicon PC (DataStream server) | `192.168.10.1` |
| This workstation | `192.168.10.2` on `enp4s0` |
| DataStream port | `801` (SDK default, not configured here) |
| ROS distro | `humble` |

### Bring the link up

```bash
# 1. is the wired interface up and addressed?
ip -brief addr show enp4s0
#    expect: enp4s0  UP  192.168.10.2/8

# 2. if it has no address, set one on the Vicon subnet
sudo ip addr add 192.168.10.2/8 dev enp4s0
sudo ip link set enp4s0 up

# 3. can we reach the Vicon PC at all? do this before blaming ROS
ping -c 3 192.168.10.1
```

If the ping fails, nothing below will work — check the cable, then check that
Vicon Tracker is running on the Vicon PC and the rigid body is created,
enabled, and named.

### Environment

```bash
source /opt/ros/humble/setup.bash
source ~/vicon_ros_ws/install/setup.bash
```

Put those two in `~/.bashrc` if you like, but re-run them by hand in any
terminal that predates a `colcon build` — a stale overlay is a confusing way to
lose an afternoon.

### Build the workspace

```bash
source /opt/ros/humble/setup.bash
cd ~/vicon_ros_ws
colcon build --packages-select crazyflie_vicon
source install/setup.bash
```

### Verify the stream

```bash
ros2 launch vicon_receiver client.launch.py

# in another terminal
ros2 topic list | grep vicon
ros2 topic hz   /vicon/crazyflie_001_n1/crazyflie_001_n1
ros2 topic echo /vicon/crazyflie_001_n1/crazyflie_001_n1 --once
```

A different Vicon PC address, or a different topic namespace:

```bash
ros2 launch vicon_receiver client.launch.py hostname:=192.168.10.1
ros2 launch vicon_receiver client.launch.py topic_namespace:=vicon buffer_size:=200
```

The topic name follows the Vicon rigid-body name:
`/vicon/<subject>/<segment>`. If you rename the object in Vicon Tracker, the
topic changes and every command below needs the new name.

---

## 2. ROS 2 commands

All of these need both `source` lines. Full parameter documentation is in
[`src/crazyflie_vicon/README.md`](src/crazyflie_vicon/README.md).

### Bring up the stream

```bash
# vicon_receiver alone
ros2 launch vicon_receiver client.launch.py

# vicon_receiver + the stream-health monitor (preferred)
ros2 launch crazyflie_vicon vicon_stack.launch.py
ros2 launch crazyflie_vicon vicon_stack.launch.py hostname:=192.168.10.1
```

### Pre-flight, no radio and no motors

```bash
# is the pose stream fast, fresh and gap-free?
ros2 run crazyflie_vicon vicon_monitor

# is the rigid body stationary, upright, free of solver flips?
ros2 run crazyflie_vicon vicon_probe --ros-args -p duration:=30.0

# do the axes mean what the flight code assumes? (pick the drone up by hand)
ros2 run crazyflie_vicon preflight_check

# yaw offset, handedness, Z sign, origin offset — guided, 5 steps
ros2 run crazyflie_vicon frame_test

# is a reported tilt the template, or the world calibration?
ros2 run crazyflie_vicon tilt_origin_check

# who is holding the Crazyradio?
ros2 run crazyflie_vicon radio_doctor
```

### Pre-flight, radio on

```bash
# does the drone's own accelerometer agree with Vicon?   radio, no motors
ros2 run crazyflie_vicon imu_tilt

# feed the EKF, never spin a motor — watch ekf_err settle under 5 cm
ros2 run crazyflie_vicon teleop --ros-args -p no_fly:=true

# PROPS OFF, in your hand: does the closed loop push toward the setpoint?
ros2 run crazyflie_vicon motor_test
```

### Fly

```bash
# defaults
ros2 run crazyflie_vicon teleop

# a specific rigid body and radio
ros2 run crazyflie_vicon teleop --ros-args \
    -p topic:=/vicon/crazyflie_001_n1/crazyflie_001_n1 \
    -p uri:=radio://0/80/2M/E7E7E7E701

# first props-on flight: small box, low ceiling, tether or net
ros2 run crazyflie_vicon teleop --ros-args -p "volume:=[1.5, 1.5, 0.8]"

# tuning
ros2 run crazyflie_vicon teleop --ros-args -p hover_z:=0.5 -p yaw_sign:=-1

# everything from the committed parameter file
ros2 run crazyflie_vicon teleop --ros-args \
    --params-file $(ros2 pkg prefix --share crazyflie_vicon)/config/crazyflie_vicon.yaml
```

Run teleop with `ros2 run`, from a terminal you are sitting at — **never**
`ros2 launch`. A launched node gets no usable stdin, so it comes up looking
healthy and silently ignores every key, including `SPACE`.

### Parameters

```bash
ros2 param list /crazyflie_teleop
ros2 param describe /crazyflie_teleop max_yaw_rate
ros2 param get /crazyflie_teleop bounds
```

Safety thresholds (`PREARM_TILT_DEG`, `MIN_FLIP_DEG`, `GEOFENCE_KILL_M`) are
constants in `teleop_core.py`, not parameters, and that is deliberate.

### After the flight

```bash
# why did it drift? offline, reads a hover CSV
ros2 run crazyflie_vicon hover_analyze

# forward the pose stream to a vehicle over UDP
ros2 run crazyflie_vicon ground_sender
ros2 launch crazyflie_vicon ground_bridge.launch.py

# which revision of the flight code is installed?
ros2 run crazyflie_vicon version
```

### Recording and replay

```bash
ros2 bag record /vicon/crazyflie_001_n1/crazyflie_001_n1
ros2 bag info  april26_flapper_run36
ros2 bag play  april26_flapper_run36
```

### Tests

```bash
colcon test --packages-select crazyflie_vicon
colcon test-result --verbose --test-result-base build/crazyflie_vicon
```

---

## 3. Python commands (standalone, no ROS graph)

These are the original scripts in [`legacy/`](legacy/). They are **not
maintained** — fix things in `src/crazyflie_vicon/`. Keep them for one purpose:
when a rewritten node disagrees with what you remember, run the original side
by side and find out which one is wrong.

The Vicon stream still has to be up (`ros2 launch vicon_receiver
client.launch.py`), and the scripts import each other by bare module name, so
run them from inside `legacy/`:

```bash
cd ~/vicon_ros_ws/legacy
```

### Checks

```bash
# frame check: no radio, no motors. Pick the drone up by hand and confirm
# +X forward, +Y left, +Z up, yaw increasing counter-clockwise from above.
python3 crazyflie_vicon_teleop.py --check

# radio connected, EKF fed, motors never spin
python3 crazyflie_vicon_teleop.py --topic /vicon/crazyflie_001_n1/crazyflie_001_n1 --no-fly

# other bench modes of the same script
python3 crazyflie_vicon_teleop.py --frame-test
python3 crazyflie_vicon_teleop.py --motor-test          # PROPS OFF
python3 crazyflie_vicon_teleop.py --diagnose 30
python3 crazyflie_vicon_teleop.py --version

# the standalone tools — positional args are optional unless noted
python3 vicon_probe.py 30                       # seconds [, output CSV path]
python3 vicon_probe.py 30 ~/vicon_probe.csv
python3 tilt_origin_check.py 60                 # seconds, default 60
python3 imu_tilt.py radio://0/80/2M/E7E7E7E701 300   # URI, sample count
python3 radio_doctor.py
python3 radio_doctor.py --fix
python3 vicon_pose_subscriber.py
python3 ground_sender.py

# offline drift analysis — the CSV argument is REQUIRED
python3 hover_diagnostics.py ../hover_log.csv
```

### Manual flight

```bash
python3 crazyflie_vicon_teleop.py --topic /vicon/crazyflie_001_n1/crazyflie_001_n1
```

### Autonomous shapes

`B` flies a 3 ft square, `C` a 1.5 ft radius circle. Both are centred on
wherever the drone is when you press the key, so **fly to the middle of the
volume first** or the geofence check refuses them. Press the key again to
abort; `H`, `L` and `SPACE` also override.

```bash
# take off, fly the shape, land, quit — no keyboard needed
python3 crazyflie_vicon_teleop.py --topic /vicon/crazyflie_001_n1/crazyflie_001_n1 --pattern square
python3 crazyflie_vicon_teleop.py --topic /vicon/crazyflie_001_n1/crazyflie_001_n1 --pattern circle

# slower / bigger / more laps
python3 crazyflie_vicon_teleop.py --pattern square --pattern-speed 0.15 --laps 2
python3 crazyflie_vicon_teleop.py --square-ft 4 --circle-ft 2
```

### Flags

| Flag | Default | Meaning |
|---|---|---|
| `--uri` | `radio://0/80/2M/E7E7E7E701` | Crazyradio URI |
| `--topic` | `/vicon/crazyflie1/crazyflie1` | mocap pose topic |
| `--hover-z` | `0.60` m | takeoff altitude for `T` |
| `--hold-ft` / `--hold-z` | 2 ft | `H` hold altitude, in feet or metres |
| `--bounds` | auto | geofence box, 6 values |
| `--volume` | — | `W D H`, auto-centres a box on the drone |
| `--yaw-sign` | `1` | flip to `-1` if yaw runs backwards |
| `--yaw-offset` | `0.0` | constant yaw correction |
| `--max-yaw-rate` | `720` °/s | yaw rate clamp |
| `--expected-hz` | — | mocap rate the watchdog enforces |
| `--extpose-hz` | — | rate poses are pushed to the EKF |
| `--keyboard` | `auto` | force `pygame` or `termios` |
| `--pos-only` | off | send position without attitude |
| `--check` / `--no-fly` / `--frame-test` / `--motor-test` | off | the bench modes above |
| `--pattern` | — | `square` or `circle`, autonomous |
| `--square-ft` / `--circle-ft` / `--laps` / `--pattern-speed` | 3 ft / 1.5 ft / 1 / — | shape geometry |
| `--diagnose SECONDS` | `0` | passive capture and report |

The ROS nodes take the same settings as parameters: `--hover-z 0.5` becomes
`--ros-args -p hover_z:=0.5`.

---

## Flight controls

Identical in the ROS node and the legacy script.

| Key | Action |
|---|---|
| `T` | take off to `hover_z` |
| `H` | **HOLD AT 2 FT** — latching panic button. Freezes x/y/yaw where the drone is now and drives altitude to the hold height; movement keys ignored until `H` again. On the ground it takes off to that height instead. |
| `B` | fly a 3 ft square, centred on the drone. Yaw frozen, altitude held, movement keys ignored. Press again to abort. |
| `C` | fly a 1.5 ft radius circle, same rules. The nose does not follow the circle. |
| `L` | land (controlled descent) |
| `SPACE` | **EMERGENCY STOP** — cuts motors instantly. The drone *will* fall. |
| `M` | toggle POSITION ⇄ ATTITUDE mode (only while landed) |
| `ESC` / `Ctrl-C` | quit (lands first if flying) |

POSITION mode — the setpoint moves in the drone's body frame:

| Key | Action |
|---|---|
| `W` / `S` | forward / back |
| `A` / `D` | left / right |
| `R` / `F` | up / down |
| `Q` / `E` | yaw left (CCW) / yaw right (CW) |
| `LSHIFT` | hold for 2× speed |
| `Z` | re-centre the setpoint on the drone's current Vicon position |

ATTITUDE mode — raw, no position hold, you are the only controller:

| Key | Action |
|---|---|
| `W` / `S` | pitch forward / back |
| `A` / `D` | roll left / right |
| `Q` / `E` | yaw rate left / right |
| `R` / `F` | thrust up / down (decays toward hover when idle) |

---

## Troubleshooting

| Symptom | Look at |
|---|---|
| no `/vicon/...` topics | `ping 192.168.10.1`; is Vicon Tracker running and the rigid body enabled? |
| topic exists, `ros2 topic hz` is silent | rigid body disabled or occluded in Tracker |
| `ros2 run` says package not found | you did not `source install/setup.bash`, or the build failed |
| teleop ignores every key | you used `ros2 launch` instead of `ros2 run`, or the terminal is not focused |
| radio will not open | `ros2 run crazyflie_vicon radio_doctor` — something else holds the Crazyradio |
| flies diagonally on a lateral command | rigid-body X is not the drone's forward. Stop. Run `preflight_check` and `frame_test`. This is the top cause of mocap Crazyflie crashes. |
| `ekf_err` will not settle | `vicon_probe` for solver flips; `imu_tilt` to see if the drone agrees with Vicon |
| it drifts in hover | `hover_analyze` on the hover CSV |
