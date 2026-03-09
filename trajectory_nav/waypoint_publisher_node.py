"""
Waypoint Publisher Node — publishes a configurable set of 2D waypoints.

Loads waypoints from ROS2 parameters and publishes them as a nav_msgs/Path
with transient-local QoS (latching) so downstream nodes always receive them.
Also publishes RViz markers for visualization.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import Marker, MarkerArray
import math


class WaypointPublisherNode(Node):

    def __init__(self):
        super().__init__('waypoint_publisher')

        # Default waypoints: an S-curve path
        self.declare_parameter('waypoints_x',
            [0.0, 1.0, 2.0, 3.0, 4.0, 4.5, 4.5, 4.0, 3.0, 2.0])
        self.declare_parameter('waypoints_y',
            [0.0, 0.0, 0.5, 1.5, 2.0, 3.0, 4.0, 4.5, 4.5, 4.0])

        # Transient-local QoS = "latched" so late subscribers still get the data
        latched_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        self.path_pub = self.create_publisher(Path, '/waypoints', latched_qos)
        self.marker_pub = self.create_publisher(
            MarkerArray, '/waypoint_markers', latched_qos)

        # Publish after a short delay to let subscribers connect
        self.timer = self.create_timer(0.5, self.publish_waypoints)

    def publish_waypoints(self):
        self.timer.cancel()  # one-shot

        wx = self.get_parameter('waypoints_x').value
        wy = self.get_parameter('waypoints_y').value

        if len(wx) != len(wy) or len(wx) == 0:
            self.get_logger().error(
                'waypoints_x and waypoints_y must have same non-zero length!')
            return

        # Build Path message
        path = Path()
        path.header.frame_id = 'odom'
        path.header.stamp = self.get_clock().now().to_msg()

        markers = MarkerArray()

        for i, (x, y) in enumerate(zip(wx, wy)):
            # Pose
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)

            # Sphere marker
            m = Marker()
            m.header = path.header
            m.ns = 'waypoints'
            m.id = i
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose = ps.pose
            m.scale.x = m.scale.y = m.scale.z = 0.12
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.2, 0.2, 1.0
            markers.markers.append(m)

            # Text label
            t = Marker()
            t.header = path.header
            t.ns = 'waypoint_labels'
            t.id = i
            t.type = Marker.TEXT_VIEW_FACING
            t.action = Marker.ADD
            t.pose.position.x = float(x)
            t.pose.position.y = float(y)
            t.pose.position.z = 0.3
            t.scale.z = 0.15
            t.color.r = t.color.g = t.color.b = t.color.a = 1.0
            t.text = f'WP{i}'
            markers.markers.append(t)

        self.path_pub.publish(path)
        self.marker_pub.publish(markers)
        self.get_logger().info(f'Published {len(wx)} waypoints')


def main(args=None):
    rclpy.init(args=args)
    node = WaypointPublisherNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
