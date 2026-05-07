# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this package does

A ROS2 Jazzy Python package that estimates vertical velocity by fusing IMU (`/imu/data`) and depth sensor (`/depth`) data with a complementary filter, publishing to `/vertical_velocity`. Positive velocity = descending.

```
v_depth = (depth_now - depth_prev) / dt
v_imu   = v_prev + (a_z - 9.81) * dt
v_fused = alpha * v_imu + (1 - alpha) * v_depth
```

Key parameters (tunable at launch, no code change needed):
- `alpha` (default `0.98`): higher = trust IMU more for fast dynamics
- `max_dt` (default `1.0`): resets filter state when time gap between depth messages exceeds this (guards against sensor dropout spikes)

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
- `imu_callback` only stores the latest `Imu` message in `self.latest_imu`.
- `depth_callback` does all the work: reads `self.latest_imu`, computes `dt` from wall-clock time (`get_clock().now()`), runs the complementary filter, and publishes.

This means `dt` adapts automatically to whatever rate the depth sensor publishes at — no hardcoded frequency. A `TimeSynchronizer` was intentionally avoided to keep things simple.

**Filter state:**
- `self.v_fused` — current velocity estimate
- `self.prev_depth`, `self.prev_time` — previous depth and wall-clock timestamp (both `None` until the first valid depth message after an IMU message arrives)
- `self.latest_imu` — most recent IMU message (`None` until first IMU arrives)

**Reset conditions:** `dt <= 0` or `dt > max_dt` resets `v_fused = 0.0` and re-initializes `prev_depth`/`prev_time` to the current values without publishing.

## Test pattern

The test suite ([test/test_fused_data.py](test/test_fused_data.py)) uses two fixtures:
- `ros` (module-scoped): calls `rclpy.init()` / `rclpy.shutdown()` once for the whole file.
- `node` (function-scoped): creates and destroys a fresh `FusedDataNode` per test.

Time is manipulated by directly decrementing `node.prev_time` (e.g., `node.prev_time -= 0.1`) to simulate elapsed time without sleeping.

## CI

GitHub Actions (`.github/workflows/ci.yml`) runs on every push/PR to any branch. It simply runs `docker build`, which executes pytest in the builder stage — if any test fails, the entire build (and CI check) fails.
