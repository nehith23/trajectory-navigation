"""
Trajectory Controller Node — Pure Pursuit controller with obstacle avoidance.

Subscribes to the generated trajectory, robot odometry, and LIDAR scan.
Computes velocity commands using Pure Pursuit, then applies a reactive
obstacle avoidance safety layer before publishing cmd_vel.

Topics:
  Subscribes: /trajectory     (nav_msgs/Path)
              /odom           (nav_msgs/Odometry)
              /scan           (sensor_msgs/LaserScan)
  Publishes:  /cmd_vel        (geometry_msgs/Twist)
              /tracking_error (std_msgs/Float64)
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import Path, Odometry
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64
import math

from trajectory_nav.trajectory_generator import TrajectoryPoint
from trajectory_nav.pure_pursuit import PurePursuitController
from trajectory_nav.obstacle_avoidance import ObstacleAvoidance


class TrajectoryControllerNode(Node):

    def __init__(self):
        super().__init__('trajectory_controller')

        # Controller parameters
        self.declare_parameter('lookahead_distance', 0.3)
        self.declare_parameter('max_linear_vel', 0.22)
        self.declare_parameter('max_angular_vel', 2.84)
        self.declare_parameter('goal_tolerance', 0.08)
        self.declare_parameter('control_rate', 20.0)  # Hz

        # Obstacle avoidance parameters
        self.declare_parameter('obstacle_stop_distance', 0.20)
        self.declare_parameter('obstacle_slowdown_distance', 0.50)
        self.declare_parameter('obstacle_cone_angle', 0.785)  # π/4 ≈ 45°

        ld = self.get_parameter('lookahead_distance').value
        max_v = self.get_parameter('max_linear_vel').value
        max_w = self.get_parameter('max_angular_vel').value
        goal_tol = self.get_parameter('goal_tolerance').value

        self.controller = PurePursuitController(
            lookahead_distance=ld,
            max_linear_vel=max_v,
            max_angular_vel=max_w,
            goal_tolerance=goal_tol,
        )

        self.obstacle_avoidance = ObstacleAvoidance(
            stop_distance=self.get_parameter('obstacle_stop_distance').value,
            slowdown_distance=self.get_parameter('obstacle_slowdown_distance').value,
            front_cone_angle=self.get_parameter('obstacle_cone_angle').value,
        )

        # State
        self.trajectory = []
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_theta = 0.0
        self.odom_received = False
        self.done = False
        self.latest_scan = None

        # Publishers
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.error_pub = self.create_publisher(Float64, '/tracking_error', 10)

        # Subscribers
        latched_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(
            Path, '/trajectory', self.trajectory_callback, latched_qos)
        self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)
        self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10)

        # Control loop timer
        rate = self.get_parameter('control_rate').value
        self.timer = self.create_timer(1.0 / rate, self.control_loop)

        self.get_logger().info(
            f'TrajectoryController ready (Ld={ld}m, v_max={max_v}m/s, '
            f'obstacle avoidance ON)')

    def trajectory_callback(self, msg: Path):
        """Decode trajectory from Path message."""
        self.trajectory = []
        for ps in msg.poses:
            pt = TrajectoryPoint(
                x=ps.pose.position.x,
                y=ps.pose.position.y,
                theta=2.0 * math.atan2(
                    ps.pose.orientation.z, ps.pose.orientation.w),
                t=0.0,  # not needed for control
                v=ps.pose.position.z,  # velocity encoded in z
            )
            self.trajectory.append(pt)
        self.done = False
        self.get_logger().info(
            f'Received trajectory with {len(self.trajectory)} points')

    def odom_callback(self, msg: Odometry):
        """Extract robot pose from odometry."""
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.robot_theta = 2.0 * math.atan2(q.z, q.w)
        self.odom_received = True

    def scan_callback(self, msg: LaserScan):
        """Store latest LIDAR scan for obstacle detection."""
        self.latest_scan = msg

    def control_loop(self):
        """Main control loop — runs at control_rate Hz."""
        if not self.trajectory or not self.odom_received or self.done:
            return

        cmd, done = self.controller.compute_command(
            self.robot_x, self.robot_y, self.robot_theta, self.trajectory)

        if done:
            self.done = True
            self.cmd_pub.publish(Twist())
            self.get_logger().info('🏁 Goal reached! Stopping.')
            return

        v_cmd = cmd.linear
        w_cmd = cmd.angular

        # --- Obstacle avoidance safety layer ---
        if self.latest_scan is not None:
            obs_info = self.obstacle_avoidance.check_obstacles(
                ranges=list(self.latest_scan.ranges),
                angle_min=self.latest_scan.angle_min,
                angle_increment=self.latest_scan.angle_increment,
            )
            v_cmd, w_cmd = self.obstacle_avoidance.modify_command(
                v_cmd, w_cmd, obs_info)

            if obs_info.is_blocked:
                self.get_logger().warn(
                    f'⚠️ Obstacle at {obs_info.min_distance:.2f}m — STOPPED',
                    throttle_duration_sec=2.0)
            elif obs_info.speed_factor < 1.0:
                self.get_logger().info(
                    f'🐢 Obstacle at {obs_info.min_distance:.2f}m — '
                    f'speed reduced to {obs_info.speed_factor:.0%}',
                    throttle_duration_sec=2.0)

        # Publish velocity command
        twist = Twist()
        twist.linear.x = v_cmd
        twist.angular.z = w_cmd
        self.cmd_pub.publish(twist)

        # Publish tracking error
        cte = self.controller.cross_track_error(
            self.robot_x, self.robot_y, self.trajectory)
        error_msg = Float64()
        error_msg.data = cte
        self.error_pub.publish(error_msg)


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryControllerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
