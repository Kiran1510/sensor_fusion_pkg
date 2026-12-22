# sensor_fusion_pkg

![CI](https://github.com/Kiran1510/sensor_fusion_pkg/actions/workflows/ci.yml/badge.svg)

A ROS2 Jazzy package that estimates vertical velocity by fusing IMU and depth sensor data using a complementary filter.

---

## Basic Overview

Estimating vertical velocity from a single sensor has some limitations:

- **Depth differentiation ONLY** is drift free but noisy at high frequency since small measurement errors get amplified when you divide by a short time step.
- **IMU integration ONLY** is smooth and responsive but gathers drift over time due to the accelerometer's bias.

A complementary filter solves both problems by combining the 'best of both worlds'.

```
a_z_world = R(q)[row 3] · a_sensor                 # IMU acceleration rotated into the world frame (z-up)
v_depth   = -(depth_now - depth_prev) / dt         # noisy but drift free (negated: depth increases downward)
v_imu     = v_prev + (a_z_world - gravity) * dt    # smooth but drifts
v_fused   = alpha * v_imu + (1 - alpha) * v_depth  # best of both worlds
```

`R(q)` is the rotation matrix of the IMU's `orientation` quaternion `(x, y, z, w)`, which takes a vector from the sensor frame into the world frame. Only its third row is needed, and the quaternion is normalised first:

```
a_z_world = 2(xz - wy) * a_x + 2(yz + wx) * a_y + (1 - 2(x² + y²)) * a_z
```

A stationary IMU reads `+gravity` upward in the world frame whatever its tilt, so subtracting `gravity` after the rotation leaves only the true vertical acceleration. Subtracting it from the raw sensor z axis would be wrong whenever the IMU is tilted: at 30° of roll or pitch the sensor z axis reads `gravity * cos(30°)`, a spurious -1.31 m/s².

If the IMU driver doesn't provide orientation (`orientation_covariance[0] == -1`, the `sensor_msgs/Imu` convention) or publishes an all-zero quaternion, the node falls back to the raw sensor z axis (`a_z_world = a_z`), which is only correct while the IMU is level, and logs a warning once.

By default `v_imu` holds the latest IMU sample over the whole depth interval. With `use_header_stamps`, the `(a_z_world - gravity) * dt` term becomes a sum over every IMU sample in the interval, each weighted by the time until the next sample's stamp (see [Header Timestamps (opt-in)](#header-timestamps-opt-in)).

The default value of `alpha` is set to `0.98`, so the filter trusts the IMU for any quick response and lets the depth term slowly correct any drift.

---

## Package Structure

```
sensor_fusion_pkg/
├── sensor_fusion_pkg/
│   ├── __init__.py
│   └── fused_data_node.py       # main node
├── launch/
│   └── fused_data.launch.py     # launch file
├── test/
│   └── test_fused_data.py       # unit tests
├── .github/
│   └── workflows/
│       └── ci.yml               # github actions CI
├── resource/
│   └── sensor_fusion_pkg        # ament resource index marker
├── package.xml
├── setup.py
├── setup.cfg
├── Dockerfile
├── entrypoint.sh
├── .dockerignore
├── .gitignore
├── CLAUDE.md
├── LICENSE                      # GNU GPL v3
└── README.md
```

---

## Topics

| Topic | Type | Direction | Description |
|---|---|---|---|
| `/imu/data` | `sensor_msgs/Imu` | Subscriber | IMU linear acceleration and orientation |
| `/depth` | `std_msgs/Float32` | Subscriber | Depth reading in metres |
| `/vertical_velocity` | `std_msgs/Float32` | Publisher | Complementary filter estimate (m/s) |
| `/vertical_velocity/depth` | `std_msgs/Float32` | Publisher | Raw depth-derived velocity (m/s), for comparison |
| `/vertical_velocity/imu` | `std_msgs/Float32` | Publisher | Raw IMU-integrated velocity (m/s), for comparison |
| `/depth/stamped` | `geometry_msgs/PointStamped` | Subscriber, only with `use_header_stamps` | Depth in metres in `point.z`. Replaces `/depth` |
| `/vertical_velocity/stamped` | `geometry_msgs/TwistStamped` | Publisher, only with `use_header_stamps` | Filter estimate (m/s) in `twist.linear.z`, stamped with the depth sample's stamp |

All velocity outputs, including `twist.linear.z` on the stamped topic, follow the [REP-103](https://www.ros.org/reps/rep-0103.html) z-up convention: **positive = ascending, negative = descending**. Depth is expected to increase downward, so the depth rate is negated before fusion to match the IMU term. The IMU `orientation` is expected relative to a z-up world frame (ENU, as REP-103 specifies).

> **Sign change:** earlier versions documented "positive = descending" and blended a z-down depth rate with a z-up IMU velocity, so the two terms pushed against each other whenever the vehicle accelerated. Both sources are now z-up before fusion, which flips the published sign of `/vertical_velocity` (and of the raw topics) relative to the old documentation: descending now reads negative.

---

## Parameters

| Parameter | Type | Default | Valid range | Description |
|---|---|---|---|---|
| `alpha` | float | `0.98` | `[0.0, 1.0]` | Complementary filter coefficient. Higher values make the filter trust the IMU more. |
| `max_dt` | float | `1.0` | `> 0` | Maximum allowed time gap between messages (seconds). Larger gaps are treated as sensor data failure and reset the filter. If the IMU stops publishing for longer than this, the filter also resets and waits for a fresh IMU reading rather than fusing with stale acceleration data. |
| `gravity` | float | `9.81` | `> 0` | Gravitational acceleration in m/s². Tunable for different latitudes or altitudes. |
| `depth_scale` | float | `1.0` | `> 0` | Scale factor applied to raw depth readings before they enter the filter. Use `0.001` for sensors that publish in mm, `0.01` for cm. |
| `use_header_stamps` | bool | `false` | | Time samples by their header stamps instead of their arrival time. See [Header Timestamps (opt-in)](#header-timestamps-opt-in). |
| `frame_id` | string | `odom` | | `header.frame_id` of `/vertical_velocity/stamped`. Only used with `use_header_stamps`. |

---

## Header Timestamps (opt-in)

By default the node times every sample by when it arrives on its own clock (`get_clock().now()`), because `/depth` is a `std_msgs/Float32` with no header. Setting `use_header_stamps:=true` makes it use the time each sample was taken instead:

- `/depth/stamped` (`geometry_msgs/PointStamped`) replaces `/depth`. `point.z` is the depth in metres, positive downward, the same as `/depth`, and `depth_scale` still applies. `point.x` and `point.y` are ignored.
- `dt` is the difference between consecutive depth header stamps.
- The IMU age is the depth stamp minus the latest IMU `header.stamp`. If it exceeds `max_dt`, the filter resets, as it does by default.
- A depth stamp equal to the previous one is a duplicate. It is skipped with a warning, and the filter carries on from the last good sample. A stamp older than the previous one (out of order) gives `dt < 0` and resets the filter, as does a gap above `max_dt`.
- The estimate is also published as a `geometry_msgs/TwistStamped` on `/vertical_velocity/stamped`. `twist.linear.z` is `v_fused` (z-up), `header.stamp` is the depth sample's stamp and `header.frame_id` is the `frame_id` parameter. The other twist fields are always zero. The three `Float32` topics are still published.

Fusion still runs once per depth sample, but the IMU term no longer holds just the latest IMU message over the whole depth interval. It integrates every IMU sample between the two depth stamps:

- Each sample's acceleration, rotated into the world frame with gravity removed, is held from its stamp until the next sample's stamp.
- The newest sample at or before the previous depth stamp covers the start of the interval, and the last sample is held up to the current depth stamp. Samples stamped after the depth stamp are kept for the next interval, so the order in which IMU and depth messages arrive doesn't matter.
- The orientation fallback applies per sample. A non-finite sample is dropped, which holds the sample before it over its slot, and it doesn't count as a fresh IMU reading for the staleness check.
- The buffer is trimmed after every depth sample. If depth stops arriving, it keeps at most about `2 * max_dt` of IMU samples.

With a 100 Hz IMU and 20 Hz depth, that uses all five IMU samples in each interval instead of one.

When to use it:

- **rosbag replay.** Arrival-time `dt` shrinks or grows with the playback rate, so replaying faster or slower scales every velocity. Header stamps give the same output at any rate. In a synthetic test that replays a steady 0.5 m/s descent at twice real time, `/vertical_velocity/depth` reads about -0.99 m/s with arrival times and exactly -0.5 m/s with header stamps.
- **Drivers with latency or jitter.** Transport delays end up in an arrival-time `dt`. A header stamp carries the acquisition time.
- **An IMU much faster than depth.** Every IMU sample contributes to the velocity, not only the one that happens to be newest when a depth sample arrives.
- **Consumers that need to know when a velocity applies**, such as a state estimator fusing `/vertical_velocity/stamped` with other stamped measurements.

Both drivers must stamp from the same clock, because the node compares IMU and depth stamps directly. If the IMU clock is behind the depth clock by more than `max_dt`, every sample is rejected as stale. If it is ahead, an IMU that stops publishing is not detected.

```bash
ros2 launch sensor_fusion_pkg fused_data.launch.py use_header_stamps:=true
ros2 launch sensor_fusion_pkg fused_data.launch.py use_header_stamps:=true frame_id:=map
```

---

## Building and Running Locally

### Prerequisites

- ROS2 Jazzy
- Ubuntu 24.04

### Build

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/Kiran1510/sensor_fusion_pkg
cd ~/ros2_ws
colcon build --packages-select sensor_fusion_pkg
source install/setup.bash
```

### Run

```bash
ros2 launch sensor_fusion_pkg fused_data.launch.py
```

To override the default values at launch:

```bash
ros2 launch sensor_fusion_pkg fused_data.launch.py alpha:=0.95 max_dt:=0.5
ros2 launch sensor_fusion_pkg fused_data.launch.py gravity:=9.78 depth_scale:=0.001
```

### Test

Run from the workspace root after sourcing:

```bash
pytest src/sensor_fusion_pkg/test/test_fused_data.py -v
```

---

## Building and Running with Docker

### Prerequisites

- Docker

### Building the image

```bash
git clone https://github.com/Kiran1510/sensor_fusion_pkg
cd sensor_fusion_pkg
docker build -t sensor_fusion_pkg .
```

Unit tests run automatically during the Docker build. If any test fails, the build fails.

### Test Results

The pytest step of a Docker build of this package:

```text
============================= test session starts ==============================
platform linux -- Python 3.12.3, pytest-7.4.4, pluggy-1.4.0 -- /usr/bin/python3
...
collecting ... collected 46 items

src/sensor_fusion_pkg/test/test_fused_data.py::test_node_initialises PASSED [  2%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_imu_callback_stores_message PASSED [  4%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_depth_callback_ignored_without_imu PASSED [  6%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_first_depth_message_initialises_state PASSED [  8%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_stationary_velocity_is_near_zero PASSED [ 10%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_descending_gives_negative_velocity PASSED [ 13%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_ascending_gives_positive_velocity PASSED [ 15%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_depth_and_imu_velocities_agree_in_sign PASSED [ 17%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_stale_dt_resets_filter PASSED [ 19%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_negative_dt_resets_filter PASSED [ 21%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_filter_blend_matches_equation PASSED [ 23%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_stale_imu_resets_filter PASSED [ 26%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_raw_depth_publisher_value PASSED [ 28%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_raw_imu_publisher_value PASSED [ 30%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_nan_depth_is_ignored PASSED [ 32%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_inf_depth_is_ignored PASSED [ 34%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_nan_imu_acceleration_is_ignored PASSED [ 36%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_depth_scale_applied PASSED [ 39%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_gravity_compensation_uses_parameter PASSED [ 41%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_tilted_stationary_imu_gives_zero_velocity PASSED [ 43%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_non_unit_quaternion_is_normalised PASSED [ 45%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_constant_vertical_acceleration_integrates_exactly PASSED [ 47%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_missing_orientation_falls_back_to_raw_z_and_warns_once PASSED [ 50%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_zero_quaternion_falls_back_to_raw_z PASSED [ 52%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_alpha_parameter_default PASSED [ 54%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_max_dt_parameter_default PASSED [ 56%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_gravity_parameter_default PASSED [ 58%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_depth_scale_parameter_default PASSED [ 60%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_use_header_stamps_parameter_default PASSED [ 63%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_frame_id_parameter_default PASSED [ 65%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_default_mode_has_no_stamped_topics PASSED [ 67%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_stamped_mode_swaps_depth_topic PASSED [ 69%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_stamped_dt_comes_from_header_stamps PASSED [ 71%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_stamped_duplicate_stamp_is_skipped_without_reset PASSED [ 73%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_stamped_out_of_order_stamp_is_rejected PASSED [ 76%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_stamped_stale_imu_resets_filter PASSED [ 78%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_stamped_output_carries_depth_stamp_and_frame_id PASSED [ 80%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_default_mode_does_not_buffer_imu_samples PASSED [ 82%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_stamped_mode_integrates_every_imu_sample PASSED [ 84%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_stamped_integration_handles_varying_acceleration PASSED [ 86%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_stamped_integration_holds_samples_across_partial_intervals PASSED [ 89%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_stamped_nan_imu_sample_is_skipped PASSED [ 91%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_stamped_orientation_fallback_is_per_sample PASSED [ 93%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_stamped_imu_buffer_is_bounded_without_depth PASSED [ 95%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_main_exits_cleanly_on_sigint PASSED [ 97%]
src/sensor_fusion_pkg/test/test_fused_data.py::test_main_survives_a_second_sigint_during_shutdown PASSED [100%]

============================== 46 passed in 3.11s ==============================
```

### Run the node

```bash
docker run --rm sensor_fusion_pkg
```

### Run with custom parameters

```bash
docker run --rm sensor_fusion_pkg \
  ros2 launch sensor_fusion_pkg fused_data.launch.py alpha:=0.95
```

---

## CI

This repo uses github actions. On every push to `main` and on every pull request, github automatically builds the docker image and runs the unit tests. Results are shown under the **Actions** tab in the repository.

The workflow is defined in `.github/workflows/ci.yml`.

---

## Some Discussions

**Why a complementary filter and not a Kalman filter?**

A Kalman filter would actually be optimal but we need to tune the noise covariance matrices for different sensors.

A complementary filter will get the same thing done by fusing IMU and depth with a single parameter (`alpha`). `alpha` is applied once per depth sample, so its effective time constant, `alpha * dt / (1 - alpha)` (about 1.2 s at 40 Hz with the default `0.98`), depends on the depth sensor's rate.

The filter doesn't estimate attitude itself. It relies on the IMU driver's `orientation` to rotate the accelerometer reading into the world frame, removes gravity from the world z axis, and only then integrates, so pitching or rolling doesn't show up as vertical acceleration. If the driver reports no orientation, it falls back to the raw sensor z axis (correct only while level). Both inputs are converted to the same z-up sign before they are blended.

The design priority is code clarity over algorithmic complexity: a single tunable parameter is easier to read, test and tune than a set of noise covariances.

**Why two separate callbacks instead of a time synchronizer?**

A `message_filters.ApproximateTimeSynchronizer` would pair messages by timestamp, but it adds unnecessary complexity.

Instead, the IMU callback stores the latest reading (in stamped mode, every reading since the last depth sample) and the depth callback triggers fusion using it.

The filter computes `dt` between consecutive depth samples on every update, from their arrival times by default or from their header stamps with `use_header_stamps`, so it adapts to whatever rate the sensors publish at without hardcoding any frequencies. The IMU rate (typically anywhere from 100 Hz to 1 kHz) doesn't enter `dt` at all; the latest IMU message only has to be no more than `max_dt` older than the depth sample.

**Why is `max_dt` a parameter?**

Sensor dropout followed by a sudden large `dt` would cause a very large spike in velocity readings. `max_dt` is sort of a safeguard against this by resetting the filter's state whenever the time gap is too large.

Making it a parameter means it can be tuned at launch time for different sensors without modifying any code.

**Arrival time or header timestamps?**

`/depth` is a `std_msgs/Float32`, which has no header, so in the default mode there is no depth timestamp to use. The node times both sensors by their arrival on its own clock (`get_clock().now()`), which keeps `dt` and the IMU age in one time base. The timestamp format is not the issue, since `header.stamp` is always a `builtin_interfaces/Time`. The cost is that arrival time includes transport latency and jitter, and when a bag is replayed it scales with the playback rate.

With `use_header_stamps`, depth arrives as a `PointStamped` and both `dt` and the IMU age come from header stamps, which removes those problems as long as both drivers stamp from the same clock. It is opt-in so that existing setups keep the same topics and behaviour.

**Why `qos_profile_sensor_data` on the subscriptions?**

Most hardware IMU and depth sensor drivers publish with best-effort, volatile QoS (`qos_profile_sensor_data`). ROS2 delivers nothing between incompatible QoS profiles, so subscribing with the default reliable profile would result in the node receiving nothing from real hardware. The only sign is an "incompatible QoS" warning logged when the publisher is discovered.

---

## License

Licensed under the GNU General Public License v3.0 (`GPL-3.0-only`). See [LICENSE](LICENSE) for the full text.
