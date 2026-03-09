"""
Trapezoidal velocity profile trajectory generator.

Takes a SmoothedPath and produces a time-stamped trajectory by applying a
trapezoidal (or triangular, for short paths) velocity profile along the
arc-length of the path.

Trapezoidal profile phases:
  1. Accelerate from 0 to v_max at rate a_max
  2. Cruise at v_max
  3. Decelerate from v_max to 0 at rate a_max

Design choice: Trapezoidal profiles are industry-standard for motion planning
because they respect hardware acceleration limits while being simple to compute
and producing minimum-time trajectories under constant acceleration constraints.
"""

import numpy as np
from dataclasses import dataclass
from typing import List

from trajectory_nav.cubic_spline import SmoothedPath


@dataclass
class TrajectoryPoint:
    """A single point on the time-parameterized trajectory."""

    x: float
    y: float
    theta: float  # heading (rad)
    t: float      # timestamp from start (s)
    v: float      # linear velocity at this point (m/s)


def generate_trajectory(
    path: SmoothedPath,
    v_max: float = 0.22,
    a_max: float = 0.5,
    dt: float = 0.05,
) -> List[TrajectoryPoint]:
    """
    Generate a time-parameterized trajectory using a trapezoidal velocity profile.

    Args:
        path:  A fitted SmoothedPath from cubic_spline.smooth_path().
        v_max: Maximum linear velocity (m/s). TurtleBot3 Burger max = 0.22.
        a_max: Maximum linear acceleration (m/s²).
        dt:    Time step for trajectory sampling (s).

    Returns:
        List of TrajectoryPoint with monotonically increasing timestamps.

    Raises:
        ValueError: If parameters are non-positive.
    """
    if v_max <= 0 or a_max <= 0 or dt <= 0:
        raise ValueError("v_max, a_max, and dt must all be positive")

    L = path.total_length
    if L < 1e-9:
        x, y = path.evaluate(0.0)
        return [TrajectoryPoint(x=x, y=y, theta=0.0, t=0.0, v=0.0)]

    # --- Compute trapezoidal profile parameters ---
    t_accel = v_max / a_max           # time to reach v_max
    d_accel = 0.5 * a_max * t_accel**2  # distance during acceleration

    if 2.0 * d_accel >= L:
        # Path too short to reach v_max → triangular profile
        v_peak = np.sqrt(a_max * L)
        d_accel_phase = L / 2.0
    else:
        # Full trapezoidal profile
        v_peak = v_max
        d_accel_phase = d_accel

    d_decel_start = L - d_accel_phase

    # --- Sample trajectory by stepping through time ---
    trajectory: List[TrajectoryPoint] = []
    t = 0.0
    s = 0.0

    while s < L:
        # Determine velocity based on current phase
        if s < d_accel_phase:
            # Acceleration phase: v = sqrt(2 * a * s)
            v = np.sqrt(2.0 * a_max * max(s, 0.0))
            v = min(v, v_peak)
        elif s < d_decel_start:
            # Cruise phase
            v = v_peak
        else:
            # Deceleration phase: v = sqrt(2 * a * remaining_distance)
            s_remaining = L - s
            v = np.sqrt(2.0 * a_max * max(s_remaining, 0.0))
            v = min(v, v_peak)

        # Minimum velocity to prevent stalling
        v = max(v, 0.01)

        x, y = path.evaluate(s)
        theta = path.heading(s)
        trajectory.append(TrajectoryPoint(x=x, y=y, theta=theta, t=t, v=v))

        s += v * dt
        t += dt

    # Final point exactly at the end with zero velocity
    x_end, y_end = path.evaluate(L)
    theta_end = path.heading(L)
    trajectory.append(TrajectoryPoint(
        x=x_end, y=y_end, theta=theta_end, t=t, v=0.0
    ))

    return trajectory


def trajectory_to_numpy(trajectory: List[TrajectoryPoint]) -> np.ndarray:
    """
    Convert trajectory to numpy array for plotting/analysis.

    Returns:
        np.ndarray of shape (N, 5) with columns [x, y, theta, t, v].
    """
    return np.array(
        [[pt.x, pt.y, pt.theta, pt.t, pt.v] for pt in trajectory]
    )
