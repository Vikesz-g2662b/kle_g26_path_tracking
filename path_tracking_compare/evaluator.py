"""Kovetesi hiba merese es mentese CSV-be."""

import csv
from datetime import datetime
import math
import os
import signal

from nav_msgs.msg import Odometry, Path
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float64


def segment_distance(p, a, b):
    """Pont tavolsaga az a-b szakasztol."""
    dx = b[0] - a[0]
    dy = b[1] - a[1]
    length2 = dx * dx + dy * dy
    if length2 == 0.0:
        return math.dist(p, a)
    # vetites a szakaszra, 0..1 koze szoritva
    t = ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length2
    t = max(0.0, min(1.0, t))
    return math.dist(p, (a[0] + t * dx, a[1] + t * dy))


class Evaluator(Node):

    def __init__(self):
        super().__init__('evaluator')

        self.declare_parameter('method', 'unknown')
        self.declare_parameter('path_type', 'unknown')
        self.declare_parameter('output_dir', '~/path_tracking_results')
        method = self.get_parameter('method').value
        path_type = self.get_parameter('path_type').value
        output_dir = os.path.expanduser(self.get_parameter('output_dir').value)

        self.path = []
        self.errors = []
        self.start_time = None

        os.makedirs(output_dir, exist_ok=True)
        stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        self.filename = os.path.join(output_dir, f'{method}_{path_type}_{stamp}.csv')
        self.file = open(self.filename, 'w', newline='')
        self.writer = csv.writer(self.file)
        self.writer.writerow(['t', 'x', 'y', 'error'])

        path_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Path, '/path', self.path_callback, path_qos)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.error_pub = self.create_publisher(Float64, '/tracking_error', 10)

        self.get_logger().info(f'Mentes ide: {self.filename}')

    def path_callback(self, msg):
        self.path = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]

    def odom_callback(self, msg):
        if len(self.path) < 2:
            return
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        # legkozelebbi szakasz tavolsaga
        error = min(segment_distance((x, y), self.path[i], self.path[i + 1])
                    for i in range(len(self.path) - 1))

        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.start_time is None:
            self.start_time = t
        self.writer.writerow([f'{t - self.start_time:.3f}', f'{x:.3f}', f'{y:.3f}',
                              f'{error:.4f}'])
        self.errors.append(error)
        self.error_pub.publish(Float64(data=error))

    def summary(self):
        self.file.close()
        if not self.errors:
            self.get_logger().info('Nem volt meres')
            return
        n = len(self.errors)
        mean = sum(self.errors) / n
        rms = math.sqrt(sum(e * e for e in self.errors) / n)
        self.get_logger().info(
            f'Atlag: {mean:.3f} m, RMS: {rms:.3f} m, max: {max(self.errors):.3f} m, '
            f'mintak: {n}')

    def request_stop(self, signum, frame):
        self.running = False


def main(args=None):
    # ugyanaz a leallitas mint a controllerben, hogy a vegen meg kiirjuk az eredmenyt
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = Evaluator()
    node.running = True
    signal.signal(signal.SIGINT, node.request_stop)
    signal.signal(signal.SIGTERM, node.request_stop)

    while node.running and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)

    node.summary()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
