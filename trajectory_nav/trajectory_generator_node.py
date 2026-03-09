"""
Trajectory Generator Node — converts a smooth path into a time-stamped trajectory.

Applies a trapezoidal velocity profile along the smoothed path's arc-length,
producing trajectory points with (x, y, θ, t, v) for the controller to follow.

Topics:
  Subscribes: /smooth_path  (nav_msgs/Path)
  Publishes:  /trajectory   (nav_msgs/Path — with timestamps per pose)
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from builtin_interfaces.msg import Time
import math

from trajectory_nav.cubic_spline import smooth_path
from trajectory_nav.trajectory_generator import generate_trajectory


class TrajectoryGeneratorNode(Node):

    def __init__(self):
        super().__init__('trajectory_generator')

        self.declare_parameter('v_max', 0.22)   # m/s (TB3 Burger limit)
        self.declare_parameter('a_max', 0.5)    # m/s²
        self.declare_parameter('dt', 0.05)      # sampling interval (s)

        latched_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        self.traj_pub = self.create_publisher(Path, '/trajectory', latched_qos)

        self.create_subscription(
            Path, '/smooth_path', self.smooth_path_callback, latched_qos)

        self.get_logger().info('TrajectoryGenerator ready, waiting for smooth path...')

    def smooth_path_callback(self, msg: Path):
        if len(msg.poses) < 2:
            self.get_logger().warn('Smooth path too short')
            return

        # Re-extract waypoints and re-fit spline (to get the SmoothedPath object)
        waypoints = [
            (ps.pose.position.x, ps.pose.position.y)
            for ps in msg.poses
        ]

        try:
            path = smooth_path(waypoints)

            v_max = self.get_parameter('v_max').value
            a_max = self.get_parameter('a_max').value
            dt = self.get_parameter('dt').value

            trajectory = generate_trajectory(path, v_max=v_max, a_max=a_max, dt=dt)

            # Convert to Path message (timestamps encoded in each pose's header)
            base_time = self.get_clock().now()
            traj_msg = Path()
            traj_msg.header.frame_id = msg.header.frame_id
            traj_msg.header.stamp = base_time.to_msg()

            for pt in trajectory:
                ps = PoseStamped()
                # Encode trajectory timestamp as offset from base_time
                t_ns = int(pt.t * 1e9)
                total_ns = base_time.nanoseconds + t_ns
                ps.header.stamp = Time(
                    sec=int(total_ns // 1_000_000_000),
                    nanosec=int(total_ns % 1_000_000_000),
                )
                ps.header.frame_id = msg.header.frame_id
                ps.pose.position.x = pt.x
                ps.pose.position.y = pt.y
                ps.pose.position.z = pt.v  # encode velocity in z (for controller)
                ps.pose.orientation.z = math.sin(pt.theta / 2.0)
                ps.pose.orientation.w = math.cos(pt.theta / 2.0)
                traj_msg.poses.append(ps)

            self.traj_pub.publish(traj_msg)

            total_time = trajectory[-1].t if trajectory else 0.0
            self.get_logger().info(
                f'Published trajectory: {len(trajectory)} points, '
                f'duration={total_time:.1f}s, v_max={v_max}m/s')

        except Exception as e:
            self.get_logger().error(f'Trajectory generation failed: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryGeneratorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
