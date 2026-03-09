"""
Tests for the Pure Pursuit controller.

Validates:
  - Straight trajectory → near-zero angular velocity
  - Goal detection when robot is at the goal
  - Cross-track error computation
  - Correct turning direction (left vs right)
  - Empty trajectory handling
"""

import pytest
import numpy as np
from trajectory_nav.trajectory_generator import TrajectoryPoint
from trajectory_nav.pure_pursuit import PurePursuitController, VelocityCommand


class TestPurePursuit:

    @pytest.fixture
    def controller(self):
        return PurePursuitController(
            lookahead_distance=0.3,
            max_linear_vel=0.22,
            max_angular_vel=2.84,
            goal_tolerance=0.1,
        )

    @pytest.fixture
    def straight_trajectory(self):
        """Straight line along x-axis."""
        return [
            TrajectoryPoint(x=float(i) * 0.1, y=0.0, theta=0.0, t=float(i) * 0.5, v=0.2)
            for i in range(50)
        ]

    def test_straight_line_zero_omega(self, controller, straight_trajectory):
        """Robot on a straight line, heading along x — angular velocity should be ~0."""
        cmd, done = controller.compute_command(
            robot_x=0.0, robot_y=0.0, robot_theta=0.0,
            trajectory=straight_trajectory)
        assert not done
        assert abs(cmd.angular) < 0.3, \
            f"Angular velocity {cmd.angular:.3f} should be near zero on straight path"

    def test_goal_reached(self, controller, straight_trajectory):
        """Robot at the goal should report done=True."""
        goal = straight_trajectory[-1]
        cmd, done = controller.compute_command(
            robot_x=goal.x, robot_y=goal.y, robot_theta=0.0,
            trajectory=straight_trajectory)
        assert done
        assert abs(cmd.linear) < 1e-6
        assert abs(cmd.angular) < 1e-6

    def test_turns_left_for_left_offset(self, controller, straight_trajectory):
        """Robot to the right of the path should turn left (positive ω)."""
        cmd, done = controller.compute_command(
            robot_x=0.0, robot_y=-0.3, robot_theta=0.0,
            trajectory=straight_trajectory)
        assert not done
        assert cmd.angular > 0, "Should turn left (positive ω) when path is to the left"

    def test_turns_right_for_right_offset(self, controller, straight_trajectory):
        """Robot to the left of the path should turn right (negative ω)."""
        cmd, done = controller.compute_command(
            robot_x=0.0, robot_y=0.3, robot_theta=0.0,
            trajectory=straight_trajectory)
        assert not done
        assert cmd.angular < 0, "Should turn right (negative ω) when path is to the right"

    def test_velocity_within_limits(self, controller, straight_trajectory):
        """Output velocity should never exceed hardware limits."""
        cmd, _ = controller.compute_command(
            robot_x=0.0, robot_y=0.0, robot_theta=0.0,
            trajectory=straight_trajectory)
        assert 0 <= cmd.linear <= controller.max_v + 1e-6
        assert abs(cmd.angular) <= controller.max_w + 1e-6

    def test_empty_trajectory(self, controller):
        """Empty trajectory should return done=True."""
        cmd, done = controller.compute_command(0.0, 0.0, 0.0, [])
        assert done

    def test_cross_track_error(self, controller, straight_trajectory):
        """CTE for robot on the path should be near zero."""
        cte = controller.cross_track_error(0.0, 0.0, straight_trajectory)
        assert cte < 0.01

    def test_cross_track_error_offset(self, controller, straight_trajectory):
        """CTE for robot 0.5m off the path should be ~0.5."""
        cte = controller.cross_track_error(1.0, 0.5, straight_trajectory)
        assert abs(cte - 0.5) < 0.01

    def test_forward_velocity_positive(self, controller, straight_trajectory):
        """Controller should always produce non-negative linear velocity."""
        for x in np.linspace(0, 3, 10):
            cmd, done = controller.compute_command(
                robot_x=x, robot_y=0.0, robot_theta=0.0,
                trajectory=straight_trajectory)
            if not done:
                assert cmd.linear >= 0, "Linear velocity must be non-negative"
