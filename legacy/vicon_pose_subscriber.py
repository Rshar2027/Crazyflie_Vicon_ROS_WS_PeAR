"""
Phase 4 Vicon subscriber — verifies the pose stream is actually good enough
to close a control loop on later in Phase 5.

Measures:
  * Instantaneous & rolling publish rate (are we really at ~100+ Hz?)
  * End-to-end latency: Vicon frame timestamp vs. wall-clock receive time
  * Dropout events: gaps between consecutive messages larger than a threshold

Prints a one-line summary each second so the console stays readable.

Usage:
  ros2 run <your_package> vicon_pose_subscriber
  # OR just:
  python3 vicon_pose_subscriber.py

  # Optional args:
  python3 vicon_pose_subscriber.py --topic /vicon/crazyflie1/crazyflie1 --expected-hz 100

Subscribes to geometry_msgs/PoseStamped, which is what this fork of
vicon_receiver publishes. Header timestamps give real end-to-end latency
provided the Vicon PC and this machine have synchronised clocks (NTP/PTP).
"""

import argparse
import statistics
import time
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

# ---- Message type ---------------------------------------------------------
# This fork of vicon_receiver publishes geometry_msgs/PoseStamped — which is
# nice, because PoseStamped carries a header timestamp we can use directly
# for latency measurement.
from geometry_msgs.msg import PoseStamped
# ---------------------------------------------------------------------------


class ViconMonitor(Node):
    def __init__(self, topic: str, expected_hz: float):
        super().__init__("vicon_pose_monitor")

        self.expected_period = 1.0 / expected_hz
        # A dropout is a gap larger than 2x expected — generous, catches real
        # occlusions without false-positives on jitter.
        self.dropout_threshold = 2.0 * self.expected_period

        # Rolling windows over the last ~1 second of messages.
        window = max(int(expected_hz), 50)
        self.recv_times = deque(maxlen=window)      # wall-clock receive times
        self.latencies = deque(maxlen=window)       # per-message latencies (s)

        # Cumulative counters
        self.total_messages = 0
        self.total_dropouts = 0
        self.max_dropout_s = 0.0
        self.last_recv_time = None

        # Sensor-data QoS: Vicon is high-rate, best-effort is the right fit
        # (matches what most publishers use; falls back cleanly if the
        # publisher chose RELIABLE).
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.sub = self.create_subscription(
            PoseStamped, topic, self.position_callback, qos
        )
        self.get_logger().info(f"Subscribed to {topic} (expecting ~{expected_hz:.0f} Hz)")

        # One-per-second summary print.
        self.summary_timer = self.create_timer(1.0, self.print_summary)
        self.start_wall = time.time()

    def position_callback(self, msg):
        now = time.time()

        # PoseStamped field access
        x = msg.pose.position.x
        y = msg.pose.position.y
        z = msg.pose.position.z
        qx = msg.pose.orientation.x
        qy = msg.pose.orientation.y
        qz = msg.pose.orientation.z
        qw = msg.pose.orientation.w

        # Latency from message-stamp to wall-clock receive.
        # Sanity filter for silly values (clock skew between machines, etc.).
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
                # Log each dropout so occlusion tests are easy to trace back
                # to a specific moment. Comment out if too noisy.
                self.get_logger().warn(
                    f"Dropout: {gap*1000:.1f} ms gap "
                    f"(at msg #{self.total_messages+1})"
                )

        self.recv_times.append(now)
        self.last_recv_time = now
        self.total_messages += 1

        # Every 10th message, print a compact live pose line — useful for the
        # hand-move-the-drone sanity check without flooding the console.
        if self.total_messages % 10 == 0:
            self.get_logger().info(
                f"pos=({x:+.3f}, {y:+.3f}, {z:+.3f}) m  "
                f"quat=({qx:+.3f}, {qy:+.3f}, {qz:+.3f}, {qw:+.3f})"
            )

    def print_summary(self):
        # Instantaneous rate from the rolling window
        if len(self.recv_times) >= 2:
            span = self.recv_times[-1] - self.recv_times[0]
            rate = (len(self.recv_times) - 1) / span if span > 0 else 0.0
        else:
            rate = 0.0

        # Latency stats. Only meaningful if the Vicon PC clock and your
        # laptop clock are within a few ms of each other (NTP or PTP).
        # If med is unrealistically large (say >100ms) but stable, that's
        # probably clock skew, not real network latency — check with `ntpdate -q`
        # or by watching whether both machines are on chrony.
        if self.latencies:
            lat_ms = [l * 1000 for l in self.latencies]
            lat_med = statistics.median(lat_ms)
            lat_p95 = sorted(lat_ms)[int(0.95 * len(lat_ms)) - 1] if len(lat_ms) >= 20 else max(lat_ms)
            lat_str = f"lat med={lat_med:.1f}ms p95={lat_p95:.1f}ms"
        else:
            lat_str = "lat n/a"

        uptime = time.time() - self.start_wall
        self.get_logger().info(
            f"[summary t={uptime:.0f}s] rate={rate:.1f}Hz | "
            f"{lat_str} | "
            f"total_msgs={self.total_messages} "
            f"dropouts={self.total_dropouts} "
            f"max_dropout={self.max_dropout_s*1000:.1f}ms"
        )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--topic",
        default="/vicon/crazyflie1/crazyflie1",
        help="Vicon pose topic to subscribe to",
    )
    parser.add_argument(
        "--expected-hz",
        type=float,
        default=100.0,
        help="Expected publish rate (for dropout detection threshold)",
    )
    # rclpy.init consumes ROS args; separate them from ours.
    import sys
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = ViconMonitor(topic=args.topic, expected_hz=args.expected_hz)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Final summary on exit
        node.get_logger().info(
            f"FINAL: {node.total_messages} messages, "
            f"{node.total_dropouts} dropouts, "
            f"max dropout {node.max_dropout_s*1000:.1f} ms"
        )
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
