# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this package does

A ROS2 Jazzy Python package that estimates vertical velocity by fusing IMU (`/imu/data`) and depth sensor (`/depth`) data with a complementary filter, publishing to `/vertical_velocity`. All published velocities are z-up (REP-103): positive = ascending, negative = descending. Depth is assumed to increase downward.

With `use_header_stamps:=true`, the node subscribes to `/depth/stamped` (`geometry_msgs/PointStamped`, depth in `point.z`) instead of `/depth`, times samples by header stamps instead of arrival time, integrates every IMU sample between depth stamps instead of holding the latest one, and also publishes `geometry_msgs/TwistStamped` on `/vertical_velocity/stamped`.

```
a_z_world = third row of R(q) . linear_acceleration   # sensor frame -> world frame
v_depth   = -(depth_now - depth_prev) / dt             # negated so it is z-up like the IMU term
v_imu     = v_prev + (a_z_world - gravity) * dt
v_fused   = alpha * v_imu + (1 - alpha) * v_depth
```

`world_z_acceleration()` computes `a_z_world` from the (normalised) IMU `orientation` quaternion. If `orientation_covariance[0] == -1` or the quaternion is all zeros, it falls back to the raw sensor z (assumes the IMU is level) and logs a warning once (`self.warned_no_orientation`).

Key parameters (tunable at launch, no code change needed):
- `alpha` (default `0.98`): higher = trust IMU more for fast dynamics
- `max_dt` (default `1.0`): resets filter state when time gap between depth messages exceeds this (guards against sensor dropout spikes)
- `gravity` (default `9.81`): gravitational acceleration in m/s²; tunable for different latitudes/altitudes
- `depth_scale` (default `1.0`): multiplied onto raw depth readings before the filter; use `0.001` for mm sensors, `0.01` for cm sensors
- `use_header_stamps` (default `false`): use header stamps for `dt` and IMU age, read `/depth/stamped`, and publish `/vertical_velocity/stamped`
- `frame_id` (default `odom`): `header.frame_id` of `/vertical_velocity/stamped`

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
ros2 launch sensor_fusion_pkg fused_data.launch.py use_header_stamps:=true
```

### Tests

Tests do **not** require a running ROS2 system. Callbacks are called directly with synthetic messages, except the two SIGINT tests, which start `main()` in a subprocess and interrupt it.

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
- `imu_callback` stores the latest `Imu` message in `self.latest_imu`. By default it also stores the arrival time on the node's clock in `self.latest_imu_time`, and that's all. In stamped mode it computes `world_z_acceleration(msg) - gravity` for the sample (per-sample orientation fallback), drops it if non-finite, inserts `(stamp_seconds, a_z)` into the sorted `self.imu_samples` with `bisect.insort`, sets `self.latest_imu_time` to the newest buffered stamp, and drops samples more than `2 * max_dt` older than that (keeping the newest of them).
- `depth_callback` (`/depth`, `std_msgs/Float32`, default mode) passes the depth and its arrival time (`get_clock().now()`) to `fuse()`.
- `depth_stamped_callback` (`/depth/stamped`, `geometry_msgs/PointStamped`, only subscribed when `use_header_stamps` is set) passes `point.z`, the header stamp in seconds, and the stamp itself to `fuse()`.
- `fuse(current_depth, current_time, stamp=None)` does all the work: checks for stale IMU data, computes `dt`, runs the complementary filter, and publishes to the three `Float32` topics (`/vertical_velocity`, `/vertical_velocity/depth`, `/vertical_velocity/imu`). By default the IMU term is `(world_z_acceleration(self.latest_imu) - gravity) * dt`. When `stamp` is given (stamped mode) it is `integrate_imu(prev_time, current_time)`, the fuse step also publishes a `TwistStamped` on `/vertical_velocity/stamped` with that stamp, `frame_id` and `twist.linear.z = v_fused`, and it ends with `drop_imu_samples_before(current_time)`.
- `integrate_imu(t0, t1)` is a per-sample zero-order hold. Each buffered acceleration is held until the next sample's stamp, the newest sample at or before `t0` covers the start, and the last one is held up to `t1`. Samples after `t1` are left for the next interval, and if nothing is at or before `t0`, the first sample is held back to `t0`.

By default `dt` is the arrival-time difference between consecutive depth messages, because `Float32` has no header. With `use_header_stamps` it is the difference between depth header stamps, and the IMU age is the depth stamp minus the IMU stamp, so both drivers must stamp from the same clock. Either way `dt` adapts to whatever rate the depth sensor publishes at. A `TimeSynchronizer` was intentionally avoided to keep things simple. Both modes fuse at the depth rate. The default mode uses only the latest IMU sample, while stamped mode integrates every IMU sample in the interval.

**Filter state:**
- `self.v_fused` — current velocity estimate
- `self.prev_depth`, `self.prev_time` — previous depth and its time in seconds, the arrival time or the header stamp (both `None` until the first valid depth message after an IMU message arrives)
- `self.latest_imu` — most recent IMU message (`None` until first IMU arrives)
- `self.latest_imu_time` — time of the last IMU message in seconds: the arrival time, or in stamped mode the newest buffered stamp (`None` until first IMU arrives)
- `self.imu_samples` — stamped mode only: sorted `(stamp_seconds, a_z_world - gravity)` tuples, always empty in default mode
- `self.vel_stamped_pub` — the `TwistStamped` publisher, `None` unless `use_header_stamps` is set

**Reset conditions:**
- Stamped mode only, `dt == 0` (a duplicate depth stamp): the sample is skipped with a warning. No reset, no publish, state untouched.
- `dt <= 0` or `dt > max_dt`: re-initializes `prev_depth`/`prev_time` to current values, sets `v_fused = 0.0`, does not publish. In stamped mode `dt < 0` means an out-of-order stamp.
- IMU age `> max_dt`: full state reset — clears `latest_imu`, `latest_imu_time`, `imu_samples`, `prev_depth`, `prev_time`, sets `v_fused = 0.0`. Node waits for a fresh IMU message before fusing again.

**Subscriptions** use `qos_profile_sensor_data` (best effort, volatile) to match the QoS profile that hardware IMU and depth drivers typically publish with. A mismatch drops all incoming messages; the only sign is an "incompatible QoS" warning at discovery.

**Shutdown (`main()`):** `rclpy.spin()` is wrapped to catch `KeyboardInterrupt` and `ExternalShutdownException`. Cleanup first ignores further SIGINTs, because under `ros2 launch` a terminal Ctrl-C reaches the node twice (directly and again when launch forwards it). It then calls `rclpy.try_shutdown()`, because on Ctrl-C rclpy's signal handler has usually shut the context down already and a plain `rclpy.shutdown()` raises `RCLError`. `rclpy.init()` doesn't return a context manager on Jazzy.

**Parameter validation:** `alpha` must be in `[0.0, 1.0]`; `max_dt`, `gravity`, and `depth_scale` must all be positive. `ValueError` is raised at startup if any is out of range.

## Test pattern

The test suite ([test/test_fused_data.py](test/test_fused_data.py)) uses three fixtures:
- `ros` (module-scoped): calls `rclpy.init()` / `rclpy.shutdown()` once for the whole file.
- `node` (function-scoped): creates and destroys a fresh `FusedDataNode` per test.
- `stamped_node` (function-scoped): the same, with `use_header_stamps` set through `parameter_overrides` (`FusedDataNode` forwards keyword arguments to `Node`).

Time is manipulated by directly decrementing `node.prev_time` (e.g., `node.prev_time -= 0.1`) to simulate elapsed time without sleeping. Similarly, `node.latest_imu_time` can be decremented to simulate a stale IMU.

When testing the exact filter blend, compute the expected value using the actual `dt` the node ran with — not a hardcoded constant — to avoid wall-clock sensitivity on CI:

```python
prev_time_before = node.prev_time        # capture after the test decrement
node.depth_callback(make_depth(value))
actual_dt = node.prev_time - prev_time_before  # node sets prev_time = current_time after fusion
expected = node.alpha * v_imu + (1 - node.alpha) * ((depth_1 - depth_2) / actual_dt)  # z-up: depth increase is negative
```

`test_main_exits_cleanly_on_sigint` and `test_main_survives_a_second_sigint_during_shutdown` use the `_interrupt_main()` helper. It runs `main()` in a subprocess, waits for the startup log line plus 1 s so the node is spinning, sends SIGINT (optionally a second one), and returns the exit code and output.

Stamped-mode tests don't touch `prev_time`. They build messages with `make_stamped_imu(az, sec, nanosec)` and `make_stamped_depth(value, sec, nanosec)` and call `depth_stamped_callback`, so `dt` is fixed by the stamps (use steps like 0.5 s or 0.25 s that are exact in binary) and the expected values can use it directly. The IMU integration tests set `alpha = 1.0` so `v_fused` equals the integrated IMU velocity, feed IMU and depth messages in stamp order (or with the IMU deliberately ahead), and compare against the sum of acceleration × time to the next sample with `rel=1e-9`, since 100 Hz stamps like 100.01 s aren't exact in binary.

## CI

GitHub Actions (`.github/workflows/ci.yml`) runs on pushes to `main` and on every pull request. It simply runs `docker build`, which executes pytest in the builder stage — if any test fails, the entire build (and CI check) fails.
