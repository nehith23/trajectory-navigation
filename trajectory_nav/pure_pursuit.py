"""
Pure Pursuit trajectory tracking controller for differential-drive robots.

Algorithm steps:
  1. Find the closest point on the reference trajectory to the robot.
  2. Select a look-ahead point at distance L_d ahead of the closest point.
  3. Compute the curvature (arc) needed to reach the look-ahead point.
  4. Convert curvature to (linear_velocity, angular_velocity) commands.

Design choice: Pure Pursuit over PID because:
  - Geometrically intuitive (easy to explain and debug)
  - Single tuning parameter (look-ahead distance L_d)
  - Well-suited for differential-drive kinematics
  - Naturally handles curves without oscillation
  - Widely used in autonomous vehicles and mobile robots

Look-ahead distance L_d tradeoff:
  - Small L_d → tight tracking, but oscillates on noisy odometry
  - Large L_d → smoother motion, but cuts corners on tight turns
"""

import numpy as np
from dataclasses import dataclass
from typing import List, Tuple

from trajectory_nav.trajectory_generator import TrajectoryPoint


@dataclass
class VelocityCommand:
    """Output velocity command."""

    linear: float   # m/s
    angular: float  # rad/s


class PurePursuitController:
    """
    Pure Pursuit controller for trajectory tracking.

    Args:
        lookahead_distance: How far ahead on the path to aim (m).
        max_linear_vel:     Velocity clamp (m/s). TB3 Burger = 0.22.
        max_angular_vel:    Angular velocity clamp (rad/s). TB3 Burger = 2.84.
        goal_tolerance:     Distance to final waypoint to declare 'done' (m).
    """

    def __init__(
        self,
        lookahead_distance: float = 0.3,
        max_linear_vel: float = 0.22,
        max_angular_vel: float = 2.84,
        goal_tolerance: float = 0.08,
    ):
        self.ld = lookahead_distance
        self.max_v = max_linear_vel
        self.max_w = max_angular_vel
        self.goal_tol = goal_tolerance

    def compute_command(
        self,
        robot_x: float,
        robot_y: float,
        robot_theta: float,
        trajectory: List[TrajectoryPoint],
    ) -> Tuple[VelocityCommand, bool]:
        """
        Compute velocity command to track the trajectory.

        Args:
            robot_x, robot_y: Robot position in odom frame (m).
            robot_theta:      Robot heading in odom frame (rad).
            trajectory:       Reference trajectory to follow.

        Returns:
            (VelocityCommand, done) — done=True when goal is reached.
        """
        if not trajectory:
            return VelocityCommand(0.0, 0.0), True

        # --- Step 1: Find closest trajectory point ---
        positions = np.array([[pt.x, pt.y] for pt in trajectory])
        robot_pos = np.array([robot_x, robot_y])
        distances = np.linalg.norm(positions - robot_pos, axis=1)
        closest_idx = int(np.argmin(distances))

        # --- Step 2: Check if goal reached ---
        goal = trajectory[-1]
        goal_dist = np.hypot(goal.x - robot_x, goal.y - robot_y)
        if goal_dist < self.goal_tol:
            return VelocityCommand(0.0, 0.0), True

        # --- Step 3: Find look-ahead point ---
        la_idx = closest_idx
        for i in range(closest_idx, len(trajectory)):
            d = np.hypot(trajectory[i].x - robot_x, trajectory[i].y - robot_y)
            if d >= self.ld:
                la_idx = i
                break
            la_idx = i

        la_x = trajectory[la_idx].x
        la_y = trajectory[la_idx].y

        # --- Step 4: Transform to robot's local frame ---
        dx = la_x - robot_x
        dy = la_y - robot_y
        local_x = np.cos(-robot_theta) * dx - np.sin(-robot_theta) * dy
        local_y = np.sin(-robot_theta) * dx + np.cos(-robot_theta) * dy

        # --- Step 5: Compute curvature ---
        # Pure Pursuit formula: κ = 2 * local_y / L_d²
        ld_actual = np.hypot(local_x, local_y)
        if ld_actual < 1e-6:
            ld_actual = self.ld

        curvature = 2.0 * local_y / (ld_actual**2)

        # --- Step 6: Compute velocity commands ---
        v_ref = trajectory[closest_idx].v
        v_ref = max(v_ref, 0.05)

        # Slow down on sharp turns
        curvature_factor = 1.0 / (1.0 + abs(curvature) * 2.0)
        v_cmd = v_ref * curvature_factor

        # ω = v × κ  (differential-drive kinematics)
        w_cmd = v_cmd * curvature

        # Clamp to hardware limits
        v_cmd = float(np.clip(v_cmd, 0.0, self.max_v))
        w_cmd = float(np.clip(w_cmd, -self.max_w, self.max_w))

        return VelocityCommand(linear=v_cmd, angular=w_cmd), False

    def cross_track_error(
        self,
        robot_x: float,
        robot_y: float,
        trajectory: List[TrajectoryPoint],
    ) -> float:
        """Minimum distance from robot to any trajectory point."""
        if not trajectory:
            return 0.0
        positions = np.array([[pt.x, pt.y] for pt in trajectory])
        distances = np.linalg.norm(positions - [robot_x, robot_y], axis=1)
        return float(np.min(distances))
