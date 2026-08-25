# legacy/ — the pre-ROS standalone scripts

Kept verbatim, nothing deleted. These are the scripts as they were before the
toolkit moved into the `crazyflie_vicon` ROS 2 package, and they are here for
one reason: when a rewritten node disagrees with what you remember, you can run
the original side by side and find out which one is wrong.

They are **not** maintained. Fix things in `src/crazyflie_vicon/`.

| legacy script | now |
|---|---|
| `crazyflie_vicon_teleop.py` | `ros2 run crazyflie_vicon teleop` (and `preflight_check`, `frame_test`, `motor_test`, `version`) |
| `frame_check.py` | library: `crazyflie_vicon/frame_check.py` |
| `hover_diagnostics.py` | `ros2 run crazyflie_vicon hover_analyze` |
| `imu_tilt.py` | `ros2 run crazyflie_vicon imu_tilt` |
| `radio_doctor.py` | `ros2 run crazyflie_vicon radio_doctor` |
| `tilt_origin_check.py` | `ros2 run crazyflie_vicon tilt_origin_check` |
| `vicon_probe.py` | `ros2 run crazyflie_vicon vicon_probe` |
| `vicon_pose_subscriber.py` | `ros2 run crazyflie_vicon vicon_monitor` |
| `ground_sender.py` | `ros2 run crazyflie_vicon ground_sender` |
| `test_*.py` | `src/crazyflie_vicon/test/scripts/check_*.py`, run by `colcon test` |
| `commands` | see the Quick start in the repo README |

## Running one of these today

They import each other by bare module name and expect to be run from the
workspace root, so:

    cd legacy && python3 vicon_probe.py 30

Two of the old tests hard-coded `/home/manoj/vicon_ros_ws` on `sys.path` and
will still look there — that path now holds the package, not the scripts, so
run the copies under `src/crazyflie_vicon/test/scripts/` instead.
