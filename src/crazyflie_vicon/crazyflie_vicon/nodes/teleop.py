"""`ros2 run crazyflie_vicon teleop` -- Vicon-guided keyboard flight."""

from crazyflie_vicon import teleop_core


def main(argv=None):
    return teleop_core.entry('teleop', argv)


if __name__ == '__main__':
    import sys
    sys.exit(main())
