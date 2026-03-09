"""
Path Smoother Node — subscribes to raw waypoints and publishes a smooth path.

Uses the cubic_spline module to fit a C2-continuous spline, then samples it
densely and publishes the result for downstream trajectory generation.

Topics:
  Subscribes: /waypoints      (nav_msgs/Path)
  Publishes:  /smooth_path    (nav_msgs/Path)
              /smooth_path_marker (visualization_msgs/Marker)
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import Marker
import math

from trajectory_nav.cubic_spline import smooth_path


class PathSmootherNode(Node):

    def __init__(self):
        super().__init__('path_smoother')
        self.declare_parameter('num_samples', 200)

        latched_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        self.path_pub = self.create_publisher(Path, '/smooth_path', latched_qos)
        self.marker_pub = self.create_publisher(
            Marker, '/smooth_path_marker', latched_qos)

        self.create_subscription(
            Path, '/waypoints', self.waypoints_callback, latched_qos)

        self.get_logger().info('PathSmoother ready, waiting for waypoints...')

    def waypoints_callback(self, msg: Path):
        if len(msg.poses) < 2:
            self.get_logger().warn(
                f'Need at least 2 waypoints, got {len(msg.poses)}')
            return

        # Extract (x, y) tuples
        waypoints = [
            (ps.pose.position.x, ps.pose.position.y)
            for ps in msg.poses
        ]
        self.get_logger().info(
            f'Received {len(waypoints)} waypoints, fitting spline...')

        try:
            path = smooth_path(waypoints)
            num_samples = self.get_parameter('num_samples').value
            sampled = path.sample_uniform(num_samples)

            # Build smooth Path message
            smooth_msg = Path()
            smooth_msg.header.frame_id = msg.header.frame_id
            smooth_msg.header.stamp = self.get_clock().now().to_msg()

            for row in sampled:
                ps = PoseStamped()
                ps.header = smooth_msg.header
                ps.pose.position.x = float(row[0])
                ps.pose.position.y = float(row[1])
                theta = float(row[2])
                ps.pose.orientation.z = math.sin(theta / 2.0)
                ps.pose.orientation.w = math.cos(theta / 2.0)
                smooth_msg.poses.append(ps)

            self.path_pub.publish(smooth_msg)

            # Publish LINE_STRIP marker for RViz
            line = Marker()
            line.header = smooth_msg.header
            line.ns = 'smooth_path'
            line.id = 0
            line.type = Marker.LINE_STRIP
            line.action = Marker.ADD
            line.scale.x = 0.03
            line.color.r, line.color.g, line.color.b = 0.2, 0.8, 0.2
            line.color.a = 1.0
            for ps in smooth_msg.poses:
                line.points.append(ps.pose.position)
            self.marker_pub.publish(line)

            self.get_logger().info(
                f'Published smooth path: {len(sampled)} points, '
                f'length={path.total_length:.2f}m')

        except Exception as e:
            self.get_logger().error(f'Spline fitting failed: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = PathSmootherNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
