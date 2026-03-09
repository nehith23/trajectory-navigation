"""
Robot Path Tracker Node — publishes the robot's actual traversed path.

Subscribes to /odom and accumulates the robot's position into a nav_msgs/Path,
publishing it as /robot_path for RViz visualization. This creates a "breadcrumb
trail" showing where the robot has actually been.

Topics:
  Subscribes: /odom        (nav_msgs/Odometry)
  Publishes:  /robot_path  (nav_msgs/Path)
"""

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path, Odometry
from geometry_msgs.msg import PoseStamped
import math


class RobotPathTrackerNode(Node):

    def __init__(self):
        super().__init__('robot_path_tracker')

        self.declare_parameter('min_distance', 0.02)  # min distance between recorded points (m)
        self.declare_parameter('publish_rate', 5.0)    # Hz

        self.min_dist = self.get_parameter('min_distance').value
        self.path = Path()
        self.path.header.frame_id = 'odom'
        self.last_x = None
        self.last_y = None

        self.path_pub = self.create_publisher(Path, '/robot_path', 10)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)

        rate = self.get_parameter('publish_rate').value
        self.timer = self.create_timer(1.0 / rate, self.publish_path)

        self.get_logger().info('RobotPathTracker ready — recording breadcrumb trail')

    def odom_callback(self, msg: Odometry):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        # Only record if robot has moved at least min_distance
        if self.last_x is not None:
            dx = x - self.last_x
            dy = y - self.last_y
            if math.sqrt(dx*dx + dy*dy) < self.min_dist:
                return

        self.last_x = x
        self.last_y = y

        ps = PoseStamped()
        ps.header.frame_id = 'odom'
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose = msg.pose.pose
        self.path.poses.append(ps)

    def publish_path(self):
        if self.path.poses:
            self.path.header.stamp = self.get_clock().now().to_msg()
            self.path_pub.publish(self.path)


def main(args=None):
    rclpy.init(args=args)
    node = RobotPathTrackerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
