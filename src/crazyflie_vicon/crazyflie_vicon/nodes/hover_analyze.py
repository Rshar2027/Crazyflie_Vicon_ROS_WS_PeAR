"""`ros2 run crazyflie_vicon hover_analyze` -- work out WHY hover drifts.

Offline analysis of a hover log (the CSV the teleop writes after a
`diagnose` run). No mocap, no radio: it reads a file and reasons about it.

    ros2 run crazyflie_vicon hover_analyze --ros-args -p csv:=hover_log.csv

It is a ROS node with parameters rather than a bare script so that every tool
in this package is reached the same way -- one command, one parameter
mechanism, one place to look things up.
"""

import sys

import rclpy
from rclpy.node import Node

from crazyflie_vicon import hover_diagnostics
from crazyflie_vicon.params import declare_args

ANALYZE_PARAMS = [
    ('csv', 'hover_log.csv',
     'Hover log to analyse, as written by the teleop after a `diagnose` run.'),
]


class HoverAnalyzer(Node):
    def __init__(self):
        super().__init__('hover_analyzer')
        self.args = declare_args(self, ANALYZE_PARAMS)


def main(argv=None):
    rclpy.init(args=argv if argv is not None else sys.argv)
    node = HoverAnalyzer()
    path = node.args.csv
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()

    try:
        samples = hover_diagnostics.load_csv(path)
    except OSError as exc:
        print(f'cannot read {path}: {exc}')
        return 1
    if not samples:
        print(f'{path} has no usable rows')
        return 1
    print(hover_diagnostics.report(hover_diagnostics.analyze(samples)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
