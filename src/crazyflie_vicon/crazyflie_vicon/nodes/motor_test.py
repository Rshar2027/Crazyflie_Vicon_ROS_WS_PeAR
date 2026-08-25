"""`ros2 run crazyflie_vicon motor_test` -- closed-loop sign test.

THE MOTORS SPIN. Props off, drone in your hand. Interactive: it will refuse to
start until you type the confirmation, so run it from a terminal.
"""

from crazyflie_vicon import teleop_core


def main(argv=None):
    return teleop_core.entry('motor_test', argv)


if __name__ == '__main__':
    import sys
    sys.exit(main())
