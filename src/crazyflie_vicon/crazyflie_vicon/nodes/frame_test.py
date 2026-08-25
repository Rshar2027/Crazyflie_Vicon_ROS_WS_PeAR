"""`ros2 run crazyflie_vicon frame_test` -- guided bench rigid-body test.

No radio, no motors. Measures the constant yaw offset, frame handedness, Z
sign and rigid-body origin offset. It is interactive: it prompts and waits on
ENTER, so run it in a terminal you are sitting at, not from a launch file.
"""

from crazyflie_vicon import teleop_core


def main(argv=None):
    return teleop_core.entry('frame_test', argv)


if __name__ == '__main__':
    import sys
    sys.exit(main())
