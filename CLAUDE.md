# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this package does

A ROS2 Jazzy Python package that estimates vertical velocity by fusing IMU (`/imu/data`) and depth sensor (`/depth`) data with a complementary filter, publishing to `/vertical_velocity`. Positive velocity = descending.

```
v_depth = (depth_now - depth_prev) / dt
v_imu   = v_prev + (a_z - gravity) * dt
v_fused = alpha * v_imu + (1 - alpha) * v_depth
```

Key parameters (tunable at launch, no code change needed):
- `alpha` (default `0.98`): higher = trust IMU more for fast dynamics
- `max_dt` (default `1.0`): resets filter state when time gap between depth messages exceeds this (guards against sensor dropout spikes)
- `gravity` (default `9.81`): gravitational acceleration in m/s²; tunable for different latitudes/altitudes
- `depth_scale` (default `1.0`): multiplied onto raw depth readings before the filter; use `0.001` for mm sensors, `0.01` for cm sensors

## Commands

### Local build (requires ROS2 Jazzy + Ubuntu 24.04)

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone <repo>
cd ~/ros2_ws
colcon build --packages-select sensor_fusion_pkg
source install/setup.bash
```

### Run

```bash
ros2 launch sensor_fusion_pkg fused_data.launch.py
ros2 launch sensor_fusion_pkg fused_data.launch.py alpha:=0.95 max_dt:=0.5
```

### Tests

Tests do **not** require a running ROS2 system. Callbacks are called directly with synthetic messages.

```bash
# From the workspace root after sourcing
pytest src/sensor_fusion_pkg/test/test_fused_data.py -v

# Run a single test
pytest src/sensor_fusion_pkg/test/test_fused_data.py::test_stale_dt_resets_filter -v
```

### Docker (CI path — also runs tests at build time)

```bash
docker build -t sensor_fusion_pkg .          # tests run here; build fails if any test fails
docker run --rm sensor_fusion_pkg            # launches the node
docker run --rm sensor_fusion_pkg ros2 launch sensor_fusion_pkg fused_data.launch.py alpha:=0.95
```

## Architecture

All logic lives in a single node class `FusedDataNode` ([sensor_fusion_pkg/fused_data_node.py](sensor_fusion_pkg/fused_data_node.py)).

**Callback design (important):** Fusion is depth-triggered, not time-triggered.
- `imu_callback` stores the latest `Imu` message in `self.latest_imu` and records the wall-clock arrival time in `self.latest_imu_time`.
- `depth_callback` does all the work: checks for stale IMU data, reads `self.latest_imu`, computes `dt` from wall-clock time (`get_clock().now()`), runs the complementary filter, and publishes to all three topics (`/vertical_velocity`, `/vertical_velocity/depth`, `/vertical_velocity/imu`).

`dt` is wall-clock time between consecutive depth messages — not derived from message header timestamps. This avoids any dependency on the IMU's timestamp format or clock source, and adapts automatically to whatever rate the depth sensor publishes at. A `TimeSynchronizer` was intentionally avoided to keep things simple.

**Filter state:**
- `self.v_fused` — current velocity estimate
- `self.prev_depth`, `self.prev_time` — previous depth and wall-clock timestamp (both `None` until the first valid depth message after an IMU message arrives)
- `self.latest_imu` — most recent IMU message (`None` until first IMU arrives)
- `self.latest_imu_time` — wall-clock time when the last IMU message arrived (`None` until first IMU arrives)

**Reset conditions:**
- `dt <= 0` or `dt > max_dt`: re-initializes `prev_depth`/`prev_time` to current values, sets `v_fused = 0.0`, does not publish.
- IMU age `> max_dt`: full state reset — clears `latest_imu`, `latest_imu_time`, `prev_depth`, `prev_time`, sets `v_fused = 0.0`. Node waits for a fresh IMU message before fusing again.

**Subscriptions** use `qos_profile_sensor_data` (best effort, volatile) to match the QoS profile that hardware IMU and depth drivers typically publish with. A mismatch would silently drop all incoming messages.

**Parameter validation:** `alpha` must be in `[0.0, 1.0]`; `max_dt`, `gravity`, and `depth_scale` must all be positive. `ValueError` is raised at startup if any is out of range. All four parameters also support live updates via `ros2 param set` — the `_on_set_parameters` callback re-validates and applies each change immediately without a node restart.

**Orientation compensation:** `_vertical_acceleration(imu)` rotates the body-frame acceleration vector into the world frame using `_rotate_by_quaternion` (quaternion-vector rotation via the cross-product form, no external dependencies) before subtracting gravity. Falls back to raw `linear_acceleration.z` when `orientation_covariance[0] == -1.0` (ROS convention for "unknown") or the quaternion is all zeros (uninitialized).

## Test pattern

The test suite ([test/test_fused_data.py](test/test_fused_data.py)) uses two fixtures:
- `ros` (module-scoped): calls `rclpy.init()` / `rclpy.shutdown()` once for the whole file.
- `node` (function-scoped): creates and destroys a fresh `FusedDataNode` per test.

Time is manipulated by directly decrementing `node.prev_time` (e.g., `node.prev_time -= 0.1`) to simulate elapsed time without sleeping. Similarly, `node.latest_imu_time` can be decremented to simulate a stale IMU.

When testing the exact filter blend, compute the expected value using the actual `dt` the node ran with — not a hardcoded constant — to avoid wall-clock sensitivity on CI:

```python
prev_time_before = node.prev_time        # capture after the test decrement
node.depth_callback(make_depth(value))
actual_dt = node.prev_time - prev_time_before  # node sets prev_time = current_time after fusion
expected = node.alpha * v_imu + (1 - node.alpha) * ((depth_2 - depth_1) / actual_dt)
```

## CI

GitHub Actions (`.github/workflows/ci.yml`) runs on every push/PR to any branch. It simply runs `docker build`, which executes pytest in the builder stage — if any test fails, the entire build (and CI check) fails.
