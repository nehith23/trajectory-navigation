"""
Cubic spline path smoothing with arc-length parameterization.

Uses scipy.interpolate.CubicSpline to fit independent x(s) and y(s) splines
against the cumulative arc-length parameter s. This guarantees:
  - C2 continuity (smooth curvature transitions)
  - Exact interpolation of original waypoints
  - Natural boundary conditions (zero second derivative at endpoints)

Design choice: Arc-length parameterization (instead of simple index-based)
ensures uniform sampling regardless of waypoint spacing, which is critical
for generating consistent velocity profiles downstream.
"""

import numpy as np
from scipy.interpolate import CubicSpline as ScipyCubicSpline
from dataclasses import dataclass
from typing import List, Tuple


@dataclass
class SmoothedPath:
    """Result of path smoothing — contains the spline and sampling methods."""

    x_spline: ScipyCubicSpline
    y_spline: ScipyCubicSpline
    arc_lengths: np.ndarray  # cumulative arc-length at each original waypoint
    total_length: float

    def evaluate(self, s: float) -> Tuple[float, float]:
        """Evaluate the path at arc-length s. Returns (x, y)."""
        s = np.clip(s, 0.0, self.total_length)
        return float(self.x_spline(s)), float(self.y_spline(s))

    def heading(self, s: float) -> float:
        """Heading angle (radians) at arc-length s."""
        s = np.clip(s, 0.0, self.total_length)
        dx = float(self.x_spline(s, 1))  # first derivative
        dy = float(self.y_spline(s, 1))
        return float(np.arctan2(dy, dx))

    def curvature(self, s: float) -> float:
        """
        Signed curvature at arc-length s.
        κ = (x'y'' - y'x'') / (x'² + y'²)^(3/2)
        """
        s = np.clip(s, 0.0, self.total_length)
        dx = float(self.x_spline(s, 1))
        dy = float(self.y_spline(s, 1))
        ddx = float(self.x_spline(s, 2))
        ddy = float(self.y_spline(s, 2))
        denom = (dx**2 + dy**2) ** 1.5
        if denom < 1e-12:
            return 0.0
        return (dx * ddy - dy * ddx) / denom

    def sample_uniform(self, num_points: int = 200) -> np.ndarray:
        """
        Sample the path uniformly by arc-length.

        Returns:
            np.ndarray of shape (num_points, 3) with columns [x, y, theta].
        """
        num_points = max(num_points, 2)
        s_values = np.linspace(0.0, self.total_length, num_points)

        x_vals = self.x_spline(s_values)
        y_vals = self.y_spline(s_values)

        # Headings from first derivatives
        dx = self.x_spline(s_values, 1)
        dy = self.y_spline(s_values, 1)
        theta_vals = np.arctan2(dy, dx)

        return np.column_stack([x_vals, y_vals, theta_vals])


def smooth_path(waypoints: List[Tuple[float, float]]) -> SmoothedPath:
    """
    Fit a cubic spline through 2D waypoints using arc-length parameterization.

    Args:
        waypoints: List of (x, y) tuples. Must have at least 2 points.

    Returns:
        SmoothedPath object with evaluate/sample methods.

    Raises:
        ValueError: If fewer than 2 waypoints or zero path length.
    """
    if len(waypoints) < 2:
        raise ValueError(f"Need at least 2 waypoints, got {len(waypoints)}")

    points = np.array(waypoints, dtype=float)
    x, y = points[:, 0], points[:, 1]

    # Compute cumulative arc-length as the spline parameter
    diffs = np.diff(points, axis=0)
    segment_lengths = np.sqrt(np.sum(diffs**2, axis=1))
    arc_lengths = np.concatenate([[0.0], np.cumsum(segment_lengths)])
    total_length = arc_lengths[-1]

    if total_length < 1e-12:
        raise ValueError("All waypoints are at the same location (zero path length)")

    # Handle duplicate arc-lengths (overlapping waypoints)
    for i in range(1, len(arc_lengths)):
        if arc_lengths[i] <= arc_lengths[i - 1]:
            arc_lengths[i] = arc_lengths[i - 1] + 1e-10

    # Fit independent cubic splines for x(s) and y(s)
    # bc_type='natural': second derivative = 0 at endpoints
    x_spline = ScipyCubicSpline(arc_lengths, x, bc_type='natural')
    y_spline = ScipyCubicSpline(arc_lengths, y, bc_type='natural')

    return SmoothedPath(
        x_spline=x_spline,
        y_spline=y_spline,
        arc_lengths=arc_lengths,
        total_length=total_length,
    )
