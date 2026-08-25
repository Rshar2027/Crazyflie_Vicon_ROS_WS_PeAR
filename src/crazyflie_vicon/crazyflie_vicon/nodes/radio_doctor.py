"""`ros2 run crazyflie_vicon radio_doctor` -- diagnose Crazyradio USB problems.

Built for one symptom: `usb.core.USBError: [Errno 16] Resource busy` when the
radio driver calls set_configuration. See radio_tools.py for the reasoning.

    ros2 run crazyflie_vicon radio_doctor                        # diagnose
    sudo -E env "PATH=$PATH" ros2 run crazyflie_vicon radio_doctor \\
        --ros-args -p fix:=true                                  # and repair

No ROS topics are involved -- this is a machine-level diagnosis. It is a node
anyway so the whole toolkit is reached one way, and so `fix` (which detaches
kernel drivers and resets the device) is a declared, described parameter rather
than a flag somebody half-remembers.
"""

import sys

import rclpy
from rclpy.node import Node

from crazyflie_vicon import radio_tools
from crazyflie_vicon.params import DEFAULT_URI, declare_args

DOCTOR_PARAMS = [
    ('fix', False,
     'Detach kernel drivers and USB-reset the device. Needs privileges. '
     'Changes machine state -- diagnosis alone changes nothing.'),
    ('uri', DEFAULT_URI, 'Radio URI to test the link against.'),
]


class RadioDoctor(Node):
    def __init__(self):
        super().__init__('radio_doctor')
        self.args = declare_args(self, DOCTOR_PARAMS)


def main(argv=None):
    rclpy.init(args=argv if argv is not None else sys.argv)
    node = RadioDoctor()
    args = node.args
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    return radio_tools.diagnose(args)


if __name__ == '__main__':
    sys.exit(main())
