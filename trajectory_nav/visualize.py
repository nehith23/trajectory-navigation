#!/usr/bin/env python3
"""
Visualization script — generates plots for the trajectory navigation pipeline.

Produces four publication-quality plots:
  1. Path comparison: original waypoints vs. smoothed spline
  2. Velocity profile: trapezoidal shape over time
  3. Curvature profile: along the path arc-length
  4. Simulated tracking: reference path vs. simulated robot trajectory

Run standalone (no ROS needed):
    python3 trajectory_nav/visualize.py

Outputs saved to: plots/ directory
"""

import numpy as np
import matplotlib
matplotlib.use('Agg')  # non-interactive backend for headless environments
import matplotlib.pyplot as plt
from pathlib import Path
import os

from trajectory_nav.cubic_spline import smooth_path
from trajectory_nav.trajectory_generator import generate_trajectory, trajectory_to_numpy
from trajectory_nav.pure_pursuit import PurePursuitController


# --------------------------------------------------------------------------
# Configuration
# --------------------------------------------------------------------------
WAYPOINTS = [
    (0.0, 0.0), (1.0, 0.0), (2.0, 0.5), (3.0, 1.5),
    (4.0, 2.0), (4.5, 3.0), (4.5, 4.0), (4.0, 4.5),
    (3.0, 4.5), (2.0, 4.0),
]
V_MAX = 0.18       # m/s
A_MAX = 0.4        # m/s²
DT = 0.05          # s
LOOKAHEAD = 0.3    # m

# Plot style
plt.rcParams.update({
    'font.size': 12,
    'font.family': 'sans-serif',
    'figure.figsize': (10, 7),
    'axes.grid': True,
    'grid.alpha': 0.3,
    'lines.linewidth': 2,
})

COLORS = {
    'waypoints': '#E74C3C',
    'smooth': '#2ECC71',
    'trajectory': '#3498DB',
    'robot': '#E67E22',
    'velocity': '#9B59B6',
    'curvature': '#1ABC9C',
    'error': '#E74C3C',
}


def ensure_output_dir():
    """Create plots/ directory if it doesn't exist."""
    out_dir = Path(__file__).parent.parent / 'plots'
    out_dir.mkdir(exist_ok=True)
    return out_dir


def simulate_robot(trajectory, controller, dt=0.05):
    """
    Simulate a differential-drive robot following the trajectory.

    Simple kinematic simulation (no noise) to show the controller working.
    Returns arrays of (x, y, theta, t, cross_track_error).
    """
    x, y, theta = 0.0, 0.0, 0.0
    t = 0.0

    robot_x, robot_y, robot_theta, robot_t, cte_list = [], [], [], [], []

    max_steps = 5000
    for _ in range(max_steps):
        cmd, done = controller.compute_command(x, y, theta, trajectory)
        if done:
            break

        cte = controller.cross_track_error(x, y, trajectory)

        robot_x.append(x)
        robot_y.append(y)
        robot_theta.append(theta)
        robot_t.append(t)
        cte_list.append(cte)

        # Kinematic update (differential drive)
        x += cmd.linear * np.cos(theta) * dt
        y += cmd.linear * np.sin(theta) * dt
        theta += cmd.angular * dt
        t += dt

    return (np.array(robot_x), np.array(robot_y), np.array(robot_theta),
            np.array(robot_t), np.array(cte_list))


def plot_path_comparison(waypoints, smooth_samples, out_dir):
    """Plot 1: Original waypoints vs smoothed path."""
    fig, ax = plt.subplots(figsize=(10, 8))

    wp = np.array(waypoints)

    # Smoothed path
    ax.plot(smooth_samples[:, 0], smooth_samples[:, 1],
            color=COLORS['smooth'], linewidth=2.5, label='Smoothed Path (Cubic Spline)',
            zorder=2)

    # Original waypoints connected
    ax.plot(wp[:, 0], wp[:, 1], '--', color='gray', linewidth=1, alpha=0.6,
            label='Linear Segments', zorder=1)

    # Waypoint markers
    ax.scatter(wp[:, 0], wp[:, 1], color=COLORS['waypoints'], s=100,
               zorder=3, label='Original Waypoints', edgecolors='white', linewidths=1.5)

    # Label waypoints
    for i, (x, y) in enumerate(waypoints):
        ax.annotate(f'WP{i}', (x, y), textcoords='offset points',
                    xytext=(8, 8), fontsize=9, color='#555')

    ax.set_xlabel('X (m)')
    ax.set_ylabel('Y (m)')
    ax.set_title('Path Smoothing: Waypoints → Cubic Spline')
    ax.legend(loc='lower right')
    ax.set_aspect('equal')
    ax.grid(True, alpha=0.3)

    fig.tight_layout()
    fig.savefig(out_dir / 'path_comparison.png', dpi=150, bbox_inches='tight')
    plt.close(fig)
    print(f'  ✅ Saved: {out_dir}/path_comparison.png')


def plot_velocity_profile(traj_data, out_dir):
    """Plot 2: Trapezoidal velocity profile over time."""
    fig, ax = plt.subplots(figsize=(10, 5))

    t = traj_data[:, 3]
    v = traj_data[:, 4]

    ax.fill_between(t, 0, v, color=COLORS['velocity'], alpha=0.2)
    ax.plot(t, v, color=COLORS['velocity'], linewidth=2, label='Velocity Profile')

    ax.axhline(y=V_MAX, color='red', linestyle='--', linewidth=1, alpha=0.5,
               label=f'v_max = {V_MAX} m/s')

    # Annotate phases
    # Find cruise start/end
    cruise_mask = np.abs(v - V_MAX) < 0.01
    if np.any(cruise_mask):
        cruise_start = t[np.argmax(cruise_mask)]
        cruise_end = t[len(t) - 1 - np.argmax(cruise_mask[::-1])]
        ax.axvspan(0, cruise_start, alpha=0.05, color='green', label='Accel Phase')
        ax.axvspan(cruise_start, cruise_end, alpha=0.05, color='blue', label='Cruise Phase')
        ax.axvspan(cruise_end, t[-1], alpha=0.05, color='orange', label='Decel Phase')

    ax.set_xlabel('Time (s)')
    ax.set_ylabel('Linear Velocity (m/s)')
    ax.set_title('Trapezoidal Velocity Profile')
    ax.legend(loc='upper right')
    ax.set_ylim(bottom=-0.01)

    fig.tight_layout()
    fig.savefig(out_dir / 'velocity_profile.png', dpi=150, bbox_inches='tight')
    plt.close(fig)
    print(f'  ✅ Saved: {out_dir}/velocity_profile.png')


def plot_curvature(path_obj, out_dir):
    """Plot 3: Curvature along the path arc-length."""
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 8))

    s_values = np.linspace(0, path_obj.total_length, 500)
    curvatures = [path_obj.curvature(s) for s in s_values]
    headings = [path_obj.heading(s) for s in s_values]

    # Curvature plot
    ax1.plot(s_values, curvatures, color=COLORS['curvature'], linewidth=2)
    ax1.fill_between(s_values, 0, curvatures, color=COLORS['curvature'], alpha=0.15)
    ax1.axhline(y=0, color='gray', linewidth=0.5)
    ax1.set_xlabel('Arc Length (m)')
    ax1.set_ylabel('Curvature κ (1/m)')
    ax1.set_title('Path Curvature Profile')

    # Heading plot
    headings_deg = np.degrees(headings)
    ax2.plot(s_values, headings_deg, color=COLORS['trajectory'], linewidth=2)
    ax2.set_xlabel('Arc Length (m)')
    ax2.set_ylabel('Heading θ (degrees)')
    ax2.set_title('Path Heading Profile')

    fig.tight_layout()
    fig.savefig(out_dir / 'curvature_heading.png', dpi=150, bbox_inches='tight')
    plt.close(fig)
    print(f'  ✅ Saved: {out_dir}/curvature_heading.png')


def plot_tracking_performance(waypoints, smooth_samples, traj_data,
                               robot_x, robot_y, robot_t, cte, out_dir):
    """Plot 4: Simulated tracking — reference vs actual + cross-track error."""
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14, 6))

    # Left: spatial trajectories
    wp = np.array(waypoints)
    ax1.plot(smooth_samples[:, 0], smooth_samples[:, 1],
             color=COLORS['smooth'], linewidth=2, label='Reference Path', alpha=0.7)
    ax1.plot(robot_x, robot_y,
             color=COLORS['robot'], linewidth=2, linestyle='--', label='Robot (Simulated)')
    ax1.scatter(wp[:, 0], wp[:, 1], color=COLORS['waypoints'], s=80, zorder=3,
                edgecolors='white', linewidths=1.5, label='Waypoints')

    # Start and end markers
    ax1.scatter([robot_x[0]], [robot_y[0]], color='green', s=150, marker='^',
                zorder=4, label='Start')
    ax1.scatter([robot_x[-1]], [robot_y[-1]], color='red', s=150, marker='s',
                zorder=4, label='End')

    ax1.set_xlabel('X (m)')
    ax1.set_ylabel('Y (m)')
    ax1.set_title('Trajectory Tracking Performance')
    ax1.legend(loc='lower right', fontsize=10)
    ax1.set_aspect('equal')

    # Right: cross-track error over time
    ax2.plot(robot_t, cte * 100, color=COLORS['error'], linewidth=1.5)
    ax2.fill_between(robot_t, 0, cte * 100, color=COLORS['error'], alpha=0.15)
    ax2.set_xlabel('Time (s)')
    ax2.set_ylabel('Cross-Track Error (cm)')
    ax2.set_title(f'Tracking Error (mean={np.mean(cte)*100:.1f}cm, max={np.max(cte)*100:.1f}cm)')

    fig.tight_layout()
    fig.savefig(out_dir / 'tracking_performance.png', dpi=150, bbox_inches='tight')
    plt.close(fig)
    print(f'  ✅ Saved: {out_dir}/tracking_performance.png')


def main():
    print('📊 Generating trajectory navigation plots...\n')

    out_dir = ensure_output_dir()

    # --- Run the pipeline ---
    print('  Running pipeline...')
    path_obj = smooth_path(WAYPOINTS)
    smooth_samples = path_obj.sample_uniform(300)
    trajectory = generate_trajectory(path_obj, v_max=V_MAX, a_max=A_MAX, dt=DT)
    traj_data = trajectory_to_numpy(trajectory)

    print(f'    Path length: {path_obj.total_length:.2f}m')
    print(f'    Trajectory points: {len(trajectory)}')
    print(f'    Duration: {trajectory[-1].t:.1f}s\n')

    # --- Simulate robot tracking ---
    print('  Simulating robot...')
    controller = PurePursuitController(
        lookahead_distance=LOOKAHEAD,
        max_linear_vel=V_MAX + 0.04,  # controller max slightly above traj max
        max_angular_vel=2.84,
        goal_tolerance=0.08,
    )
    robot_x, robot_y, robot_theta, robot_t, cte = simulate_robot(
        trajectory, controller, dt=DT)
    print(f'    Simulation steps: {len(robot_x)}')
    print(f'    Mean CTE: {np.mean(cte)*100:.1f}cm')
    print(f'    Max CTE: {np.max(cte)*100:.1f}cm\n')

    # --- Generate plots ---
    print('  Generating plots...')
    plot_path_comparison(WAYPOINTS, smooth_samples, out_dir)
    plot_velocity_profile(traj_data, out_dir)
    plot_curvature(path_obj, out_dir)
    plot_tracking_performance(
        WAYPOINTS, smooth_samples, traj_data,
        robot_x, robot_y, robot_t, cte, out_dir)

    print(f'\n🎉 All plots saved to: {out_dir}/')


if __name__ == '__main__':
    main()
