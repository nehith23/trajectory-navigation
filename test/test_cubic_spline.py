"""
Tests for the cubic spline path smoothing module.

Validates:
  - Endpoint interpolation (spline passes through original waypoints)
  - C2 continuity (smooth curvature transitions at knots)
  - Edge cases (minimum waypoints, collinear points)
  - Uniform sampling correctness
"""

import pytest
import numpy as np
from trajectory_nav.cubic_spline import smooth_path


class TestSmoothPath:
    """Tests for the smooth_path() function."""

    def test_endpoint_interpolation(self):
        """Spline must pass exactly through original waypoints."""
        waypoints = [(0.0, 0.0), (1.0, 0.0), (2.0, 1.0), (3.0, 1.0)]
        path = smooth_path(waypoints)

        for i, (wx, wy) in enumerate(waypoints):
            s = path.arc_lengths[i]
            x, y = path.evaluate(s)
            assert abs(x - wx) < 1e-6, f"Waypoint {i}: x={x}, expected {wx}"
            assert abs(y - wy) < 1e-6, f"Waypoint {i}: y={y}, expected {wy}"

    def test_total_length_positive(self):
        """Total arc-length must be positive for non-degenerate paths."""
        waypoints = [(0.0, 0.0), (3.0, 4.0)]
        path = smooth_path(waypoints)
        assert path.total_length > 0
        # For 2 points, total length should be the Euclidean distance
        assert abs(path.total_length - 5.0) < 1e-6

    def test_two_points_is_linear(self):
        """Two waypoints should produce a linear interpolation."""
        waypoints = [(0.0, 0.0), (4.0, 3.0)]
        path = smooth_path(waypoints)

        # Midpoint should be on the line
        x, y = path.evaluate(path.total_length / 2.0)
        assert abs(x - 2.0) < 1e-3
        assert abs(y - 1.5) < 1e-3

    def test_c2_continuity(self):
        """Curvature should be continuous (no jumps) at interior knots."""
        waypoints = [(0, 0), (1, 0), (2, 1), (3, 1), (4, 0)]
        path = smooth_path(waypoints)

        for i in range(1, len(waypoints) - 1):
            s = path.arc_lengths[i]
            eps = 1e-5
            k_before = path.curvature(s - eps)
            k_after = path.curvature(s + eps)
            assert abs(k_before - k_after) < 0.1, \
                f"Curvature discontinuity at knot {i}: {k_before:.4f} vs {k_after:.4f}"

    def test_heading_straight_line(self):
        """Heading on a straight horizontal line should be ~0 radians."""
        waypoints = [(0.0, 0.0), (5.0, 0.0)]
        path = smooth_path(waypoints)
        h = path.heading(path.total_length / 2.0)
        assert abs(h) < 1e-6

    def test_heading_vertical_line(self):
        """Heading on a straight vertical line should be ~π/2 radians."""
        waypoints = [(0.0, 0.0), (0.0, 5.0)]
        path = smooth_path(waypoints)
        h = path.heading(path.total_length / 2.0)
        assert abs(h - np.pi / 2) < 1e-6

    def test_too_few_waypoints(self):
        """Should raise ValueError for fewer than 2 waypoints."""
        with pytest.raises(ValueError):
            smooth_path([(0.0, 0.0)])

    def test_zero_length_path(self):
        """Should raise ValueError for identical waypoints."""
        with pytest.raises(ValueError):
            smooth_path([(1.0, 1.0), (1.0, 1.0)])

    def test_collinear_points(self):
        """Collinear waypoints should produce a near-linear path."""
        waypoints = [(0, 0), (1, 1), (2, 2), (3, 3)]
        path = smooth_path(waypoints)

        # Sample midpoint — should be near (1.5, 1.5)
        x, y = path.evaluate(path.total_length / 2.0)
        assert abs(x - 1.5) < 0.1
        assert abs(y - 1.5) < 0.1


class TestSmoothedPathSampling:
    """Tests for SmoothedPath.sample_uniform()."""

    def test_sample_count(self):
        """Uniform sampling should return the requested number of points."""
        waypoints = [(0, 0), (1, 0), (2, 1)]
        path = smooth_path(waypoints)
        samples = path.sample_uniform(100)
        assert samples.shape == (100, 3)

    def test_sample_endpoints(self):
        """First and last samples should match first and last waypoints."""
        waypoints = [(1.0, 2.0), (3.0, 4.0), (5.0, 2.0)]
        path = smooth_path(waypoints)
        samples = path.sample_uniform(200)

        assert abs(samples[0, 0] - 1.0) < 1e-4
        assert abs(samples[0, 1] - 2.0) < 1e-4
        assert abs(samples[-1, 0] - 5.0) < 1e-4
        assert abs(samples[-1, 1] - 2.0) < 1e-4

    def test_sample_minimum(self):
        """Requesting fewer than 2 samples should return at least 2."""
        waypoints = [(0, 0), (1, 1)]
        path = smooth_path(waypoints)
        samples = path.sample_uniform(1)
        assert samples.shape[0] >= 2
