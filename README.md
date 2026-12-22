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
├── CMakeLists.txt
├── Dockerfile
├── entrypoint.sh
└── .dockerignore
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

All three velocity topics follow the [REP-103](https://www.ros.org/reps/rep-0103.html) z-up convention: **positive = ascending, negative = descending**. Depth is expected to increase downward, so the depth rate is negated before fusion to match the IMU term. The IMU `orientation` is expected relative to a z-up world frame (ENU, as REP-103 specifies).

> **Sign change:** earlier versions documented "positive = descending" and blended a z-down depth rate with a z-up IMU velocity, so the two terms pushed against each other whenever the vehicle accelerated. Both sources are now z-up before fusion, which flips the published sign of `/vertical_velocity` (and of the raw topics) relative to the old documentation: descending now reads negative.

---

## Parameters

| Parameter | Type | Default | Valid range | Description |
|---|---|---|---|---|
| `alpha` | float | `0.98` | `[0.0, 1.0]` | Complementary filter coefficient. Higher values make the filter trust the IMU more. |
| `max_dt` | float | `1.0` | `> 0` | Maximum allowed time gap between messages (seconds). Larger gaps are treated as sensor data failure and reset the filter. If the IMU stops publishing for longer than this, the filter also resets and waits for a fresh IMU reading rather than fusing with stale acceleration data. |
| `gravity` | float | `9.81` | `> 0` | Gravitational acceleration in m/s². Tunable for different latitudes or altitudes. |
| `depth_scale` | float | `1.0` | `> 0` | Scale factor applied to raw depth readings before they enter the filter. Use `0.001` for sensors that publish in mm, `0.01` for cm. |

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

![Pytest Results](media/pytest.png)

Pytest Results shown above.

![Docker Build 1](media/image_1.png)

![Docker Build 2](media/image_2.png)

![Docker Build 3](media/image_3.png)
 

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

This repo uses github actions. On every push and pull request, github automatically builds the docker image and runs the unit tests. Results are shown under the **Actions** tab in the repository.

The workflow is defined in `.github/workflows/ci.yml`.

---

## Some Discussions

**Why a complementary filter and not a Kalman filter?**

A Kalman filter would actually be optimal but we need to tune the noise covariance matrices for different sensors.

A complementary filter will get the same thing done by fusing IMU and depth with a single parameter (`alpha`). `alpha` is applied once per depth sample, so its effective time constant, `alpha * dt / (1 - alpha)` (about 1.2 s at 40 Hz with the default `0.98`), depends on the depth sensor's rate.

The filter doesn't estimate attitude itself. It relies on the IMU driver's `orientation` to rotate the accelerometer reading into the world frame, removes gravity from the world z axis, and only then integrates, so pitching or rolling doesn't show up as vertical acceleration. If the driver reports no orientation, it falls back to the raw sensor z axis (correct only while level). Both inputs are converted to the same z-up sign before they are blended.

Given that the requirements state that code clarity is more important than the complexity of algorithm, this works better.

**Why two separate callbacks instead of a time synchronizer?**

A `message_filters.ApproximateTimeSynchronizer` would pair messages by timestamp, but it adds unnecessary complexity.

Instead, the IMU callback stores the latest reading and the depth callback triggers fusion using that reading.

The filter computes `dt` from the wall clock time on every update, so it automatically adapts to whatever rate the sensors publish at without hardcoding any frequencies. (I've worked with IMUs and 40Hz is a standard rate)

**Why is `max_dt` a parameter?**

Sensor dropout followed by a sudden large `dt` would cause a very large spike in velocity readings. `max_dt` is sort of a safeguard against this by resetting the filter's state whenever the time gap is too large.

Making it a parameter means it can be tuned at launch time for different sensors without modifying any code.

**Why wall-clock time instead of IMU header timestamps?**

The `std_msgs/Float32` depth message has no header, so there is no depth timestamp to synchronize against. Using wall clock arrival time (`get_clock().now()`) for both sensors keeps the time domain consistent and avoids unrequired dependency on the IMU's clock source or timestamp format, which changes depending on the product vendor.

**Why `qos_profile_sensor_data` on the subscriptions?**

Most hardware IMU and depth sensor drivers publish with best-effort, volatile QoS (`qos_profile_sensor_data`). ROS2 silently drops messages when the publisher and subscriber QoS profiles are incompatible, so subscribing with the default reliable profile would result in the node receiving nothing from real hardware without any error being logged.
