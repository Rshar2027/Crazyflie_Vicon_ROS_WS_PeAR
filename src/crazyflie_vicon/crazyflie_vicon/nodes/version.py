"""`ros2 run crazyflie_vicon version` -- print the flight-code revision.

Its own executable rather than a parameter on the teleop, because the whole
point is to answer "which version am I actually running?" without touching
rclpy, the radio, or the mocap stream -- a question that has already cost one
debug cycle chasing a bug that was fixed in a file on another machine.
"""

from crazyflie_vicon.teleop_core import REVISION


def main(argv=None):
    print(REVISION)
    return 0


if __name__ == '__main__':
    import sys
    sys.exit(main())
