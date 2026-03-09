"""
Reactive obstacle avoidance using LIDAR scan data.

Provides a safety layer that modifies velocity commands based on proximity
to obstacles detected by the robot's laser scanner.

Behavior:
  - If obstacle detected within stop_distance: full stop
  - If obstacle within slowdown_distance: reduce speed proportionally
  - If clear: pass through original command unchanged

This is a reactive layer — it doesn't replan the path, it just prevents
collisions. For a production system, you'd combine this with a global
replanner (e.g., nav2 with costmaps).

Design choice: Reactive avoidance is simple and reliable for the extra
credit requirement. It demonstrates sensor integration and safety-aware
control without overcomplicating the architecture.
"""

import numpy as np
from dataclasses import dataclass
from typing import List, Optional


@dataclass
class ObstacleInfo:
    """Information about the nearest obstacle in the robot's path."""

    min_distance: float    # Distance to closest obstacle in the  forward cone (m)
    angle: float           # Angle to the closest obstacle (rad, 0 = straight ahead)
    is_blocked: bool       # True if obstacle within stop_distance
    speed_factor: float    # 0.0 (stop) to 1.0 (full speed)


class ObstacleAvoidance:
    """
    Reactive obstacle avoidance using LIDAR data.

    Args:
        stop_distance:     Full stop if obstacle closer than this (m).
        slowdown_distance: Start slowing down at this distance (m).
        front_cone_angle:  Half-angle of the forward detection cone (rad).
                           Default π/4 (45°) = 90° total forward cone.
    """

    def __init__(
        self,
        stop_distance: float = 0.20,
        slowdown_distance: float = 0.50,
        front_cone_angle: float = np.pi / 4,
    ):
        self.stop_dist = stop_distance
        self.slow_dist = slowdown_distance
        self.cone_angle = front_cone_angle

    def check_obstacles(
        self,
        ranges: List[float],
        angle_min: float,
        angle_increment: float,
    ) -> ObstacleInfo:
        """
        Analyze a LIDAR scan for obstacles in the forward cone.

        Args:
            ranges:          List of range measurements from the scan.
            angle_min:       Start angle of the scan (rad).
            angle_increment: Angular step between consecutive beams (rad).

        Returns:
            ObstacleInfo describing the nearest obstacle situation.
        """
        if not ranges:
            return ObstacleInfo(
                min_distance=float('inf'), angle=0.0,
                is_blocked=False, speed_factor=1.0,
            )

        ranges_arr = np.array(ranges, dtype=float)

        # Compute angle for each beam
        angles = angle_min + np.arange(len(ranges_arr)) * angle_increment

        # Normalize angles to [-π, π]
        angles = np.arctan2(np.sin(angles), np.cos(angles))

        # Select beams in the forward cone: |angle| < cone_angle
        forward_mask = np.abs(angles) < self.cone_angle

        # Filter out invalid readings (0, inf, nan)
        valid_mask = forward_mask & np.isfinite(ranges_arr) & (ranges_arr > 0.01)

        if not np.any(valid_mask):
            return ObstacleInfo(
                min_distance=float('inf'), angle=0.0,
                is_blocked=False, speed_factor=1.0,
            )

        forward_ranges = ranges_arr[valid_mask]
        forward_angles = angles[valid_mask]

        min_idx = int(np.argmin(forward_ranges))
        min_dist = float(forward_ranges[min_idx])
        min_angle = float(forward_angles[min_idx])

        # Determine speed factor
        if min_dist <= self.stop_dist:
            speed_factor = 0.0
            is_blocked = True
        elif min_dist <= self.slow_dist:
            # Linear interpolation: stop_dist → 0.0, slow_dist → 1.0
            speed_factor = (min_dist - self.stop_dist) / (self.slow_dist - self.stop_dist)
            is_blocked = False
        else:
            speed_factor = 1.0
            is_blocked = False

        return ObstacleInfo(
            min_distance=min_dist,
            angle=min_angle,
            is_blocked=is_blocked,
            speed_factor=speed_factor,
        )

    def modify_command(
        self,
        linear_vel: float,
        angular_vel: float,
        obstacle_info: ObstacleInfo,
    ) -> tuple:
        """
        Modify velocity commands based on obstacle proximity.

        Returns:
            (modified_linear, modified_angular)
        """
        if obstacle_info.is_blocked:
            return 0.0, 0.0

        modified_linear = linear_vel * obstacle_info.speed_factor
        # Keep angular velocity unchanged — the robot should still steer
        return modified_linear, angular_vel
