#!/usr/bin/env python3
"""
vertical velocity estimator using a complementary filter.

subscribes to:
    /imu/data  (sensor_msgs/Imu)    - IMU linear acceleration in m/s^2
    /depth     (std_msgs/Float32)       - depth reading in meters

publishes to:
    /vertical_velocity        (std_msgs/Float32) - complementary filter estimate (m/s)
    /vertical_velocity/depth  (std_msgs/Float32) - raw depth-derived velocity (m/s)
    /vertical_velocity/imu    (std_msgs/Float32) - raw IMU-integrated velocity (m/s)

    positive = descending, negative = ascending

how it works:
    depth differentiation alone is noisy. IMU integration alone drifts over time.
    a complementary filter combines both, making use of each's advantages, 
    while disregarding their disadvantages, since IMU handles fast changes, and
    depth derivative corrects long term drift.

        v_depth = (depth_now - depth_prev) / dt
        v_imu   = v_prev + (a_z - 9.81) * dt
        v_fused = alpha * v_imu + (1 - alpha) * v_depth

parameters:
    alpha       (float, default 0.98) - filter coefficient/constant. a high alpha means we trust the IMU more at fast timescales.
                                        a low alpha means we trust the depth derivative more (this would be laggy but drift free).
    max_dt      (float, default 1.0)  - reject gaps larger than these many seconds.
    gravity     (float, default 9.81) - gravitational acceleration in m/s^2. tunable for different latitudes/altitudes.
    depth_scale (float, default 1.0)  - scale factor applied to raw depth readings. use to convert sensor units to metres
                                        (e.g. 0.001 for mm, 0.01 for cm).
"""

import math

import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32

#defining acceleration due to gravity. we'll subtract this from the IMU's Z axis later.
GRAVITY = 9.81


class FusedDataNode(Node):

    def __init__(self):
        super().__init__("fused_data")

        #some of the tunable parameters
        self.declare_parameter("alpha", 0.98)
        self.declare_parameter("max_dt", 1.0)
        self.declare_parameter("gravity", GRAVITY)
        self.declare_parameter("depth_scale", 1.0)
        self.alpha = self.get_parameter("alpha").value
        self.max_dt = self.get_parameter("max_dt").value
        self.gravity = self.get_parameter("gravity").value
        self.depth_scale = self.get_parameter("depth_scale").value

        if not (0.0 <= self.alpha <= 1.0):
            raise ValueError(f"alpha must be in [0, 1], got {self.alpha}")
        if self.max_dt <= 0.0:
            raise ValueError(f"max_dt must be positive, got {self.max_dt}")
        if self.gravity <= 0.0:
            raise ValueError(f"gravity must be positive, got {self.gravity}")
        if self.depth_scale <= 0.0:
            raise ValueError(f"depth_scale must be positive, got {self.depth_scale}")

        #the filter state
        self.v_fused = 0.0
        self.prev_depth = None
        self.prev_time = None

        #the latest IMU reading will be stored here until a depth message arrives
        self.latest_imu = None
        self.latest_imu_time = None

        #the subscribers and publishers
        self.create_subscription(Imu, "/imu/data", self.imu_callback, qos_profile_sensor_data)
        self.create_subscription(Float32, "/depth", self.depth_callback, qos_profile_sensor_data)
        self.vel_pub = self.create_publisher(Float32, "/vertical_velocity", 10)
        self.vel_depth_pub = self.create_publisher(Float32, "/vertical_velocity/depth", 10)
        self.vel_imu_pub = self.create_publisher(Float32, "/vertical_velocity/imu", 10)

        self.add_on_set_parameters_callback(self._on_set_parameters)

        self.get_logger().info("fused_data node started.")

    def imu_callback(self, msg):
        #we'll just store the latest IMU message. the sensor fusion happens in depth_callback.
        self.latest_imu = msg
        self.latest_imu_time = self.get_clock().now().nanoseconds * 1e-9

    def depth_callback(self, msg):
        #we'll need an IMU reading before we can fuse anything
        if self.latest_imu is None:
            return

        current_depth = msg.data
        if not math.isfinite(current_depth):
            return
        current_depth *= self.depth_scale

        current_time = self.get_clock().now().nanoseconds * 1e-9

        #if the IMU has gone silent, reset rather than fusing with stale acceleration
        imu_age = current_time - self.latest_imu_time
        if imu_age > self.max_dt:
            self.get_logger().warning(f"IMU data stale ({imu_age:.3f}s). Resetting.")
            self.v_fused = 0.0
            self.prev_depth = None
            self.prev_time = None
            self.latest_imu = None
            self.latest_imu_time = None
            return

        #the first message. we initialise the state and wait for the next one
        if self.prev_time is None:
            self.prev_depth = current_depth
            self.prev_time = current_time
            return

        dt = current_time - self.prev_time

        #we'll skip readings if time gap is invalid or too large (eg. after a sensor dropout)
        if dt <= 0.0 or dt > self.max_dt:
            self.get_logger().warning(f"Skipping: dt={dt:.3f}s out of range. Resetting.")
            self.prev_depth = current_depth
            self.prev_time = current_time
            self.v_fused = 0.0
            return

        #the depth derived velocity (noisy but drift free)
        v_depth = (current_depth - self.prev_depth) / dt

        #the IMU derived velocity (smooth but drifts if not corrected)
        az_world = self._vertical_acceleration(self.latest_imu)
        if not math.isfinite(az_world):
            return
        a_z = az_world - self.gravity
        v_imu = self.v_fused + a_z * dt

        #the complementary filter
        self.v_fused = self.alpha * v_imu + (1.0 - self.alpha) * v_depth

        #we'll then publish
        out = Float32()
        out.data = self.v_fused
        self.vel_pub.publish(out)

        depth_out = Float32()
        depth_out.data = v_depth
        self.vel_depth_pub.publish(depth_out)

        imu_out = Float32()
        imu_out.data = v_imu
        self.vel_imu_pub.publish(imu_out)

        self.get_logger().debug(
            f"v_depth={v_depth:.3f}  v_imu={v_imu:.3f}  v_fused={self.v_fused:.3f} m/s")

        self.prev_depth = current_depth
        self.prev_time = current_time


    def _vertical_acceleration(self, imu):
        """Return the world-frame vertical acceleration from an IMU message.

        If the message carries a valid orientation quaternion, the body-frame
        acceleration vector is rotated into the world frame and the z component
        is returned. Falls back to raw linear_acceleration.z when orientation
        is unavailable (all-zero quaternion or covariance[0] == -1).
        """
        az = imu.linear_acceleration.z
        q = imu.orientation
        orientation_unavailable = (
            imu.orientation_covariance[0] == -1.0
            or (q.x == 0.0 and q.y == 0.0 and q.z == 0.0 and q.w == 0.0)
        )
        if not orientation_unavailable:
            ax = imu.linear_acceleration.x
            ay = imu.linear_acceleration.y
            _, _, az = self._rotate_by_quaternion(
                (ax, ay, az), (q.x, q.y, q.z, q.w)
            )
        return az

    @staticmethod
    def _rotate_by_quaternion(v, q):
        """Rotate vector v=(vx,vy,vz) by unit quaternion q=(qx,qy,qz,qw).

        Computes v' = q * v * q^{-1} using the Rodrigues rotation formula.
        No external dependencies required.
        """
        vx, vy, vz = v
        qx, qy, qz, qw = q
        tx = 2.0 * (qy * vz - qz * vy)
        ty = 2.0 * (qz * vx - qx * vz)
        tz = 2.0 * (qx * vy - qy * vx)
        return (
            vx + qw * tx + qy * tz - qz * ty,
            vy + qw * ty + qz * tx - qx * tz,
            vz + qw * tz + qx * ty - qy * tx,
        )

    def _on_set_parameters(self, params):
        """Validate and apply live parameter updates."""
        for param in params:
            if param.name == "alpha":
                if not (0.0 <= param.value <= 1.0):
                    return SetParametersResult(
                        successful=False,
                        reason=f"alpha must be in [0, 1], got {param.value}")
                self.alpha = param.value
            elif param.name == "max_dt":
                if param.value <= 0.0:
                    return SetParametersResult(
                        successful=False,
                        reason=f"max_dt must be positive, got {param.value}")
                self.max_dt = param.value
            elif param.name == "gravity":
                if param.value <= 0.0:
                    return SetParametersResult(
                        successful=False,
                        reason=f"gravity must be positive, got {param.value}")
                self.gravity = param.value
            elif param.name == "depth_scale":
                if param.value <= 0.0:
                    return SetParametersResult(
                        successful=False,
                        reason=f"depth_scale must be positive, got {param.value}")
                self.depth_scale = param.value
        return SetParametersResult(successful=True)


def main(args=None):
    rclpy.init(args=args)
    node = FusedDataNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
