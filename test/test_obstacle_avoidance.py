"""
Tests for the obstacle avoidance module.

Validates:
  - No obstacle → full speed
  - Obstacle within stop distance → full stop
  - Obstacle in slowdown zone → proportional speed reduction
  - Obstacle behind the robot → ignored
  - Empty scan handling
"""

import pytest
import numpy as np
from trajectory_nav.obstacle_avoidance import ObstacleAvoidance


class TestObstacleAvoidance:

    @pytest.fixture
    def avoider(self):
        return ObstacleAvoidance(
            stop_distance=0.20,
            slowdown_distance=0.50,
            front_cone_angle=np.pi / 4,  # 45° half-angle
        )

    def _make_scan(self, num_beams=360, default_range=5.0,
                   obstacle_angle_deg=0, obstacle_range=None):
        """Create a fake LIDAR scan with one optional obstacle."""
        ranges = [default_range] * num_beams
        angle_min = -np.pi  # -180°
        angle_increment = 2 * np.pi / num_beams  # 1° per beam

        if obstacle_range is not None:
            # Convert angle to beam index
            obstacle_angle_rad = np.radians(obstacle_angle_deg)
            idx = int((obstacle_angle_rad - angle_min) / angle_increment)
            idx = idx % num_beams
            ranges[idx] = obstacle_range

        return ranges, angle_min, angle_increment

    def test_no_obstacle_full_speed(self, avoider):
        """No obstacles → speed_factor should be 1.0."""
        ranges, angle_min, angle_inc = self._make_scan()
        info = avoider.check_obstacles(ranges, angle_min, angle_inc)
        assert info.speed_factor == 1.0
        assert not info.is_blocked

    def test_obstacle_stop(self, avoider):
        """Obstacle within stop_distance → full stop."""
        ranges, angle_min, angle_inc = self._make_scan(
            obstacle_angle_deg=0, obstacle_range=0.15)
        info = avoider.check_obstacles(ranges, angle_min, angle_inc)
        assert info.is_blocked
        assert info.speed_factor == 0.0

    def test_obstacle_slowdown(self, avoider):
        """Obstacle in slowdown zone → speed between 0 and 1."""
        ranges, angle_min, angle_inc = self._make_scan(
            obstacle_angle_deg=0, obstacle_range=0.35)
        info = avoider.check_obstacles(ranges, angle_min, angle_inc)
        assert not info.is_blocked
        assert 0.0 < info.speed_factor < 1.0

    def test_obstacle_behind_ignored(self, avoider):
        """Obstacle directly behind (180°) should be ignored."""
        ranges, angle_min, angle_inc = self._make_scan(
            obstacle_angle_deg=180, obstacle_range=0.1)
        info = avoider.check_obstacles(ranges, angle_min, angle_inc)
        assert info.speed_factor == 1.0
        assert not info.is_blocked

    def test_obstacle_at_side_ignored(self, avoider):
        """Obstacle at 90° (outside 45° cone) should be ignored."""
        ranges, angle_min, angle_inc = self._make_scan(
            obstacle_angle_deg=90, obstacle_range=0.1)
        info = avoider.check_obstacles(ranges, angle_min, angle_inc)
        assert info.speed_factor == 1.0

    def test_modify_command_blocked(self, avoider):
        """Blocked → both velocities should be zero."""
        ranges, angle_min, angle_inc = self._make_scan(
            obstacle_angle_deg=0, obstacle_range=0.15)
        info = avoider.check_obstacles(ranges, angle_min, angle_inc)
        v, w = avoider.modify_command(0.2, 0.5, info)
        assert v == 0.0
        assert w == 0.0

    def test_modify_command_slowdown(self, avoider):
        """Slowdown → linear velocity reduced, angular preserved."""
        ranges, angle_min, angle_inc = self._make_scan(
            obstacle_angle_deg=0, obstacle_range=0.35)
        info = avoider.check_obstacles(ranges, angle_min, angle_inc)
        v, w = avoider.modify_command(0.2, 0.5, info)
        assert 0.0 < v < 0.2
        assert w == 0.5  # angular unchanged

    def test_empty_scan(self, avoider):
        """Empty ranges → treat as no obstacle."""
        info = avoider.check_obstacles([], -np.pi, 0.01)
        assert info.speed_factor == 1.0
        assert not info.is_blocked

    def test_min_distance_reported(self, avoider):
        """Should report the actual minimum distance."""
        ranges, angle_min, angle_inc = self._make_scan(
            obstacle_angle_deg=10, obstacle_range=0.30)
        info = avoider.check_obstacles(ranges, angle_min, angle_inc)
        assert abs(info.min_distance - 0.30) < 0.01
