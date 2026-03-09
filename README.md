# Trajectory Navigation — Path Smoothing & Trajectory Control for ROS2

A complete ROS2 Humble package implementing **path smoothing**, **trajectory generation**, **trajectory tracking**, and **reactive obstacle avoidance** for a differential-drive robot (TurtleBot3 Burger) in Gazebo.

## Architecture

```
                    ┌─────────────────────┐
                    │  waypoint_publisher  │
                    │  (config/params.yaml)│
                    └──────────┬──────────┘
                               │ /waypoints (nav_msgs/Path)
                               ▼
                    ┌─────────────────────┐
                    │   path_smoother     │
                    │  (cubic spline fit) │
                    └──────────┬──────────┘
                               │ /smooth_path (nav_msgs/Path)
                               ▼
                    ┌─────────────────────┐
                    │ trajectory_generator │
                    │ (trapezoidal vel.)  │
                    └──────────┬──────────┘
                               │ /trajectory (nav_msgs/Path)
                               ▼
                    ┌─────────────────────┐
  /odom ──────────▶ │ trajectory_controller│ ──────▶ /cmd_vel
  /scan ──────────▶ │ Pure Pursuit +      │    (geometry_msgs/Twist)
  (LIDAR)           │ Obstacle Avoidance  │
                    └─────────────────────┘
```


[![Watch the demo](thumbnail.png)]([https://drive.google.com/file/d/YOUR_FILE_ID/view](https://drive.google.com/file/d/1JbXbio7Grr8tMlbNiJiTOC1crZEVwCW1/view?usp=drive_link))



### Module Separation

The codebase cleanly separates **algorithm logic** from **ROS2 integration**:

| Layer | Files | Dependencies |
|-------|-------|-------------|
| **Core algorithms** | `cubic_spline.py`, `trajectory_generator.py`, `pure_pursuit.py`, `obstacle_avoidance.py` | Only numpy/scipy |
| **ROS2 nodes** | `*_node.py` | rclpy + core algorithms |
| **Visualization** | `visualize.py` | matplotlib + core algorithms |

This makes the core algorithms unit-testable without ROS2 and reusable in non-ROS contexts.

---

## Quick Start

### Option 1: Docker (Recommended for Reviewers)

```bash
# Build the container
docker build -t trajectory_nav .

# Run with GUI support (X11 forwarding for Gazebo)
chmod +x docker_run.sh
./docker_run.sh
```

### Option 2: Native ROS2 Humble

```bash
# Prerequisites: ROS2 Humble, Gazebo, TurtleBot3 packages

# Clone into a colcon workspace
mkdir -p ~/ros2_ws/src
ln -s $(pwd) ~/ros2_ws/src/trajectory_nav

# Also clone TurtleBot3 dependencies if not installed via apt
cd ~/ros2_ws/src
git clone -b humble https://github.com/ROBOTIS-GIT/turtlebot3.git
git clone -b humble https://github.com/ROBOTIS-GIT/turtlebot3_simulations.git
git clone -b humble https://github.com/ROBOTIS-GIT/turtlebot3_msgs.git
git clone -b humble-devel https://github.com/ROBOTIS-GIT/DynamixelSDK.git

# Build
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash

# Launch simulation
export TURTLEBOT3_MODEL=burger
ros2 launch trajectory_nav simulation.launch.py
```

### Running Tests

```bash
# Via colcon (from workspace root)
cd ~/ros2_ws
colcon test --packages-select trajectory_nav
colcon test-result --verbose

# Or directly with pytest (from package root)
python3 -m pytest test/ -v
```

### Generating Plots

```bash
# Generates all plots to plots/ directory (no ROS needed)
python3 -m trajectory_nav.visualize
```

---

## Results

### Path Smoothing

10 discrete waypoints → C2-continuous cubic spline (9.59m total path length):

![Path smoothing comparison](plots/path_comparison.png)

### Velocity Profile

Trapezoidal velocity profile with clear accel → cruise → decel phases:

![Trapezoidal velocity profile](plots/velocity_profile.png)

### Curvature & Heading Profiles

Continuous curvature confirms C2 spline smoothness. Heading shows the S-curve turns:

![Curvature and heading profiles](plots/curvature_heading.png)

### Trajectory Tracking Performance

Simulated Pure Pursuit tracking with cross-track error analysis:

![Tracking performance](plots/tracking_performance.png)

**Key metrics:** Path length = 9.59m, Mean CTE = 0.4cm, Max CTE = 1.1cm

---

## Algorithm Design Choices

### 1. Path Smoothing — Cubic Spline Interpolation

**Why cubic splines?**
- **C2 continuity**: Ensures smooth curvature transitions, preventing jerky motion
- **Exact interpolation**: The smoothed path passes through every original waypoint
- **Arc-length parameterization**: Uniform sampling regardless of waypoint spacing

**Implementation**: Uses `scipy.interpolate.CubicSpline` with natural boundary conditions (zero second derivative at endpoints). Independent splines are fitted for x(s) and y(s) where s is the cumulative arc-length.

**Alternatives considered**:
- Bézier curves: Don't guarantee interpolation of control points
- B-splines: More complex, approximating rather than interpolating
- Linear interpolation: C0 only, would cause discontinuous velocity commands

### 2. Trajectory Generation — Trapezoidal Velocity Profile

**Why trapezoidal?**
- **Hardware-respecting**: Limits acceleration to what the motors can deliver
- **Minimum-time**: Optimal under constant acceleration constraints
- **Predictable**: Easy to reason about total traversal time

**Implementation**: Three phases (accelerate → cruise → decelerate). For short paths where v_max cannot be reached, automatically switches to a triangular profile.

**Alternatives considered**:
- Constant velocity: Ignores acceleration limits, causes wheel slip at start/stop
- S-curve (jerk-limited): More sophisticated but unnecessary for TurtleBot3's low speeds

### 3. Tracking Controller — Pure Pursuit

**Why Pure Pursuit?**
- **Geometric simplicity**: A single look-ahead parameter to tune
- **No oscillation**: Unlike PID, naturally produces smooth tracking
- **Diff-drive friendly**: Directly computes curvature → (v, ω)

**Implementation**: Finds look-ahead point, transforms to robot frame, computes curvature κ = 2·y_local / L²_d. Velocity is modulated by curvature to slow down on tight turns.

**Alternatives considered**:
- PID controller: Requires tuning 3+ parameters, prone to oscillation
- Stanley controller: Better for car-like steering, less natural for diff-drive
- MPC: Overkill for this speed range, computationally expensive

### 4. Obstacle Avoidance — Reactive LIDAR Safety Layer

**Why reactive?**
- **Simple and reliable**: Prevents collisions without replanning complexity
- **Sensor integration**: Demonstrates use of LIDAR `/scan` data
- **Composable**: Acts as a safety wrapper — can be combined with any controller

**Implementation**: Analyzes a 90° forward cone from LIDAR scan data. Three zones:
- **< 0.20m**: Full stop (emergency)
- **0.20m – 0.50m**: Proportional speed reduction (smooth slowdown)
- **> 0.50m**: Full speed (clear path)

All thresholds are configurable via `config/params.yaml`.

**For a production system**, this would be extended with:
- **Dynamic Window Approach (DWA)** for local path planning around obstacles
- **Global replanning** using A*/RRT* on an occupancy grid
- The `nav2` stack provides production-grade implementations of these patterns

---

## Extending to a Real Robot

To deploy on a physical TurtleBot3:

1. **Replace Gazebo with hardware drivers**: Use `turtlebot3_bringup` instead of `turtlebot3_gazebo`. The node interfaces (`/odom`, `/cmd_vel`, `/scan`) remain identical.

2. **Add sensor noise handling**: Real odometry drifts over time. Integrate an EKF (e.g., `robot_localization` package) fusing wheel odometry with IMU data.

3. **Tune controller parameters**: Increase `lookahead_distance` (real odometry is noisier) and reduce `max_linear_vel` initially for safety.

4. **Add safety features**:
   - Watchdog timer if odometry stops publishing
   - Velocity ramping on startup
   - Battery monitoring for graceful shutdown

5. **Coordinate frames**: Use `tf2` to handle transforms between `map`, `odom`, and `base_link` frames properly.

---

## AI Tools Used

This project was developed with assistance from an **AI coding assistant** (Claude / Anthropic via Gemini Antigravity). AI was used for:
- Generating boilerplate code (package scaffolding, launch files, Dockerfile)
- Writing comprehensive test cases
- Drafting documentation and README structure
- Debugging build and dependency issues

All core implementations, algorithmic design choices (cubic splines with arc-length parameterization, trapezoidal velocity profiles, Pure Pursuit controller) and architectural decisions (core module / ROS node separation) were made by the developer based on robotics domain knowledge from the UCL MSc Robotics programme.

---

## Testing

**38 unit tests** across 4 test files, all passing:

| Test File | Tests | Covers |
|-----------|-------|--------|
| `test_cubic_spline.py` | 12 | Endpoint interpolation, C2 continuity, edge cases, sampling |
| `test_trajectory_generator.py` | 8 | Monotonic timestamps, velocity limits, trapezoidal/triangular profiles |
| `test_pure_pursuit.py` | 9 | Straight tracking, goal detection, turn direction, velocity limits |
| `test_obstacle_avoidance.py` | 9 | Stop/slowdown zones, cone filtering, empty scan handling |

Error handling is tested with `pytest.raises` for invalid inputs (too few waypoints, zero-length paths, negative velocities, etc.).

---

## File Structure

```
.
├── package.xml                 # ROS2 package descriptor
├── setup.py / setup.cfg        # Python build configuration
├── Dockerfile                  # Self-contained Docker build
├── docker_run.sh               # GUI-enabled Docker launcher
├── README.md
├── config/
│   └── params.yaml             # All tunable parameters
├── launch/
│   ├── simulation.launch.py    # Gazebo + all nodes
│   └── navigation.launch.py    # Nodes only (no Gazebo)
├── trajectory_nav/             # Python package
│   ├── __init__.py
│   ├── cubic_spline.py         # Core: path smoothing algorithm
│   ├── trajectory_generator.py # Core: trapezoidal velocity profile
│   ├── pure_pursuit.py         # Core: tracking controller
│   ├── obstacle_avoidance.py   # Core: reactive LIDAR obstacle avoidance
│   ├── visualize.py            # Standalone plot generation
│   ├── waypoint_publisher_node.py
│   ├── path_smoother_node.py
│   ├── trajectory_generator_node.py
│   └── trajectory_controller_node.py
├── test/
│   ├── test_cubic_spline.py
│   ├── test_trajectory_generator.py
│   ├── test_pure_pursuit.py
│   └── test_obstacle_avoidance.py
└── plots/                      # Generated by visualize.py
    ├── path_comparison.png
    ├── velocity_profile.png
    ├── curvature_heading.png
    └── tracking_performance.png
```
---

## License

MIT

