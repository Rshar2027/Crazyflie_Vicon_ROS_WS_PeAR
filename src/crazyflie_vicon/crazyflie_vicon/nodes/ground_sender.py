"""`ros2 run crazyflie_vicon ground_sender` -- forward Vicon pose over UDP.

Bridges the mocap stream to a vehicle that wants raw UDP rather than ROS (the
Flapper, in this lab). Packs the pose as 7 little-endian floats,
(x, y, z, qx, qy, qz, qw), and fires one datagram per received frame.

    ros2 run crazyflie_vicon ground_sender --ros-args \\
        -p topic:=/vicon/flapper1/flapper1 -p target_ip:=172.20.10.2

The destination used to be hard-coded, which meant the file had to be edited to
fly a different aircraft -- and an edited-in-place address is invisible in the
logs afterwards. It is a parameter now, and the node reports what it is
actually sending to at startup.
"""

import socket
import struct
import sys

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node

from crazyflie_vicon.params import MOCAP_PARAMS, declare_args

SENDER_PARAMS = MOCAP_PARAMS + [
    ('target_ip', '172.20.10.2', 'IP address the pose datagrams are sent to.'),
    ('target_port', 51001, 'UDP port the pose datagrams are sent to.'),
    ('log_every', 100,
     'Log one sent pose every Nth message. 0 disables. The original printed '
     'every frame, which at 100 Hz buries anything else in the console.'),
]


class PoseSender(Node):
    def __init__(self):
        super().__init__('pose_sender')
        self.args = declare_args(self, SENDER_PARAMS)
        self.dest = (self.args.target_ip, self.args.target_port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.count = 0
        self.sub = self.create_subscription(
            PoseStamped, self.args.topic, self.cb, 10)
        self.get_logger().info(
            f'Streaming {self.args.topic} to {self.dest[0]}:{self.dest[1]}')

    def cb(self, msg):
        p, o = msg.pose.position, msg.pose.orientation
        pkt = struct.pack('7f', p.x, p.y, p.z, o.x, o.y, o.z, o.w)
        try:
            self.sock.sendto(pkt, self.dest)
        except OSError as exc:
            # A send failure is the whole job of this node failing. Say so, but
            # do not die -- the link usually comes back and a dead node here
            # looks identical to a dead mocap stream from the vehicle's side.
            self.get_logger().warn(f'UDP send failed: {exc}', throttle_duration_sec=2.0)
            return
        self.count += 1
        if self.args.log_every and self.count % self.args.log_every == 0:
            self.get_logger().info(
                f'sent {self.count}  x={p.x:.3f} y={p.y:.3f} z={p.z:.3f}')

    def destroy_node(self):
        self.sock.close()
        return super().destroy_node()


def main(argv=None):
    rclpy.init(args=argv if argv is not None else sys.argv)
    node = PoseSender()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
