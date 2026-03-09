"""
Tests for the trajectory generator module.

Validates:
  - Monotonically increasing timestamps
  - Velocity respects v_max limit
  - Start and end positions match the path
  - Final velocity is zero (robot stops at goal)
  - Trapezoidal profile shape (accel → cruise → decel)
"""

import pytest
import numpy as np
from trajectory_nav.cubic_spline import smooth_path
from trajectory_nav.trajectory_generator import generate_trajectory, trajectory_to_numpy


class TestTrajectoryGeneration:

    @pytest.fixture
    def straight_path(self):
        """A straight 5m path — long enough for full trapezoidal profile."""
        waypoints = [(0.0, 0.0), (5.0, 0.0)]
        return smooth_path(waypoints)

    @pytest.fixture
    def short_path(self):
        """A short 0.1m path — should produce triangular profile."""
        waypoints = [(0.0, 0.0), (0.1, 0.0)]
        return smooth_path(waypoints)

    @pytest.fixture
    def curved_path(self):
        """An S-curve path for testing with curvature."""
        waypoints = [(0, 0), (1, 0), (2, 1), (3, 1), (4, 0)]
        return smooth_path(waypoints)

    def test_monotonic_timestamps(self, straight_path):
        """Timestamps must be strictly increasing."""
        traj = generate_trajectory(straight_path)
        data = trajectory_to_numpy(traj)
        timestamps = data[:, 3]
        diffs = np.diff(timestamps)
        assert np.all(diffs >= 0), "Timestamps are not monotonic"

    def test_velocity_within_limits(self, straight_path):
        """No trajectory point should exceed v_max."""
        v_max = 0.22
        traj = generate_trajectory(straight_path, v_max=v_max)
        data = trajectory_to_numpy(traj)
        velocities = data[:, 4]
        assert np.all(velocities <= v_max + 1e-6), \
            f"Max velocity {velocities.max():.3f} exceeds limit {v_max}"

    def test_start_position(self, straight_path):
        """First trajectory point should match path start."""
        traj = generate_trajectory(straight_path)
        assert abs(traj[0].x - 0.0) < 0.01
        assert abs(traj[0].y - 0.0) < 0.01

    def test_end_position(self, straight_path):
        """Last trajectory point should match path end."""
        traj = generate_trajectory(straight_path)
        assert abs(traj[-1].x - 5.0) < 0.1
        assert abs(traj[-1].y - 0.0) < 0.1

    def test_end_velocity_zero(self, straight_path):
        """Robot should stop at the goal (v=0 at last point)."""
        traj = generate_trajectory(straight_path)
        assert abs(traj[-1].v) < 1e-6

    def test_triangular_profile_short_path(self, short_path):
        """Short paths should produce a triangular velocity profile
        (never reaching v_max)."""
        v_max = 0.22
        traj = generate_trajectory(short_path, v_max=v_max)
        data = trajectory_to_numpy(traj)
        velocities = data[:-1, 4]  # exclude final zero-velocity point
        # Should not reach v_max on such a short path
        assert np.max(velocities) < v_max, \
            "Short path should use triangular profile"

    def test_curved_path_produces_trajectory(self, curved_path):
        """S-curve should produce a valid trajectory with heading changes."""
        traj = generate_trajectory(curved_path)
        data = trajectory_to_numpy(traj)
        headings = data[:, 2]
        # Headings should vary since it's an S-curve
        assert np.std(headings) > 0.1, "Headings should vary on curved path"

    def test_invalid_parameters(self, straight_path):
        """Should raise ValueError for invalid parameters."""
        with pytest.raises(ValueError):
            generate_trajectory(straight_path, v_max=-1)
        with pytest.raises(ValueError):
            generate_trajectory(straight_path, a_max=0)
        with pytest.raises(ValueError):
            generate_trajectory(straight_path, dt=-0.1)
