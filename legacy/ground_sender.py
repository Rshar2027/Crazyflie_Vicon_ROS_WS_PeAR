# ground_sender.py — pear-2 (Vicon PC)
import socket
import struct
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped   # ← fixed, was TransformStamped

FLAPPER_IP  = '172.20.10.2'
UDP_PORT    = 51001
VICON_TOPIC = '/vicon/flapper1/flapper1'      # ← confirm this matches your topic

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

class PoseSender(Node):
    def __init__(self):
        super().__init__('pose_sender')
        self.sub = self.create_subscription(
            PoseStamped,                    # ← fixed
            VICON_TOPIC,
            self.cb,
            10
        )
        self.get_logger().info(f'Streaming pose to {FLAPPER_IP}:{UDP_PORT}')

    def cb(self, msg):
        x  = msg.pose.position.x            # ← PoseStamped uses msg.pose.position
        y  = msg.pose.position.y
        z  = msg.pose.position.z
        qx = msg.pose.orientation.x
        qy = msg.pose.orientation.y
        qz = msg.pose.orientation.z
        qw = msg.pose.orientation.w
        pkt = struct.pack('7f', x, y, z, qx, qy, qz, qw)
        sock.sendto(pkt, (FLAPPER_IP, UDP_PORT))
        print(f'Sending → x={x:.3f}  y={y:.3f}  z={z:.3f}')

def main():
    rclpy.init()
    node = PoseSender()
    rclpy.spin(node)

if __name__ == '__main__':
    main()
