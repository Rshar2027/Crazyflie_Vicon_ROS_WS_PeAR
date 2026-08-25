"""`ros2 run crazyflie_vicon preflight_check` -- frame/units verification.

No radio, no motors. Pick the drone up and confirm the axes read the way the
flight code assumes they do.
"""

from crazyflie_vicon import teleop_core


def main(argv=None):
    return teleop_core.entry('check', argv)


if __name__ == '__main__':
    import sys
    sys.exit(main())
