"""`ros2 run crazyflie_vicon vicon_monitor` -- is the pose stream good enough?

Verifies the mocap stream is fit to close a control loop on. Measures:

  * instantaneous and rolling publish rate (are we really at ~100+ Hz?)
  * end-to-end latency: Vicon frame timestamp vs wall-clock receive time
  * dropout events: gaps between messages larger than a threshold

Prints a one-line summary each second so the console stays readable.

    ros2 run crazyflie_vicon vicon_monitor
    ros2 run crazyflie_vicon vicon_monitor --ros-args \\
        -p topic:=/vicon/crazyflie_001_n1/crazyflie_001_n1 -p expected_hz:=100.0

Latency is only meaningful if the Vicon PC and this machine have synchronised
clocks (NTP/PTP). A constant ~50 ms figure that never varies is clock skew, not
network delay.
"""

import statistics
import sys
import time
from collections import deque

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from crazyflie_vicon.params import MOCAP_PARAMS, declare_args

MONITOR_PARAMS = MOCAP_PARAMS + [
    ('log_pose_every', 10,
     'Print a live pose line every Nth message, for the hand-move-the-drone '
     'sanity check. 0 disables.'),
]


class ViconMonitor(Node):
    def __init__(self):
        super().__init__('vicon_pose_monitor')
        self.args = declare_args(self, MONITOR_PARAMS)

        expected_hz = self.args.expected_hz
        self.expected_period = 1.0 / expected_hz
        # A dropout is a gap larger than 2x expected -- generous, catches real
        # occlusions without false-positives on jitter.
        self.dropout_threshold = 2.0 * self.expected_period

        # Rolling windows over the last ~1 second of messages.
        window = max(int(expected_hz), 50)
        self.recv_times = deque(maxlen=window)      # wall-clock receive times
        self.latencies = deque(maxlen=window)       # per-message latencies (s)

        self.total_messages = 0
        self.total_dropouts = 0
        self.max_dropout_s = 0.0
        self.last_recv_time = None

        # Sensor-data QoS: Vicon is high-rate, best-effort is the right fit.
        # A BEST_EFFORT subscription matches both BEST_EFFORT and RELIABLE
        # publishers, so this is the permissive choice -- if you see zero
        # messages the problem is the topic name or ROS_DOMAIN_ID, not QoS.
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.sub = self.create_subscription(
            PoseStamped, self.args.topic, self.position_callback, qos)
        self.get_logger().info(
            f'Subscribed to {self.args.topic} (expecting ~{expected_hz:.0f} Hz)')

        self.summary_timer = self.create_timer(1.0, self.print_summary)
        self.start_wall = time.time()

    def position_callback(self, msg):
        now = time.time()

        p = msg.pose.position
        o = msg.pose.orientation

        # Latency from message-stamp to wall-clock receive. Sanity filter for
        # silly values (clock skew between machines, etc.).
        stamp_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        latency = now - stamp_sec
        if 0.0 < latency < 1.0:
            self.latencies.append(latency)

        # Dropout detection based on inter-arrival time on the receive side.
        if self.last_recv_time is not None:
            gap = now - self.last_recv_time
            if gap > self.dropout_threshold:
                self.total_dropouts += 1
                if gap > self.max_dropout_s:
                    self.max_dropout_s = gap
                # Log each dropout so occlusion tests are easy to trace back to
                # a specific moment.
                self.get_logger().warn(
                    f'Dropout: {gap*1000:.1f} ms gap '
                    f'(at msg #{self.total_messages+1})')

        self.recv_times.append(now)
        self.last_recv_time = now
        self.total_messages += 1

        every = self.args.log_pose_every
        if every and self.total_messages % every == 0:
            self.get_logger().info(
                f'pos=({p.x:+.3f}, {p.y:+.3f}, {p.z:+.3f}) m  '
                f'quat=({o.x:+.3f}, {o.y:+.3f}, {o.z:+.3f}, {o.w:+.3f})')

    def print_summary(self):
        if len(self.recv_times) >= 2:
            span = self.recv_times[-1] - self.recv_times[0]
            rate = (len(self.recv_times) - 1) / span if span > 0 else 0.0
        else:
            rate = 0.0

        if self.latencies:
            lat_ms = [x * 1000 for x in self.latencies]
            lat_med = statistics.median(lat_ms)
            lat_p95 = (sorted(lat_ms)[int(0.95 * len(lat_ms)) - 1]
                       if len(lat_ms) >= 20 else max(lat_ms))
            lat_str = f'lat med={lat_med:.1f}ms p95={lat_p95:.1f}ms'
        else:
            lat_str = 'lat n/a'

        uptime = time.time() - self.start_wall
        self.get_logger().info(
            f'[summary t={uptime:.0f}s] rate={rate:.1f}Hz | {lat_str} | '
            f'total_msgs={self.total_messages} '
            f'dropouts={self.total_dropouts} '
            f'max_dropout={self.max_dropout_s*1000:.1f}ms')


def main(argv=None):
    rclpy.init(args=argv if argv is not None else sys.argv)
    node = ViconMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.get_logger().info(
            f'FINAL: {node.total_messages} messages, '
            f'{node.total_dropouts} dropouts, '
            f'max dropout {node.max_dropout_s*1000:.1f} ms')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
