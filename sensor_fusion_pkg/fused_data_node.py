#!/usr/bin/env python3
"""
vertical velocity estimator using a complementary filter.

subscribes to:
    /imu/data  (sensor_msgs/Imu)    - IMU linear acceleration in m/s^2 and orientation
    /depth     (std_msgs/Float32)       - depth reading in meters, increasing downward

publishes to:
    /vertical_velocity        (std_msgs/Float32) - complementary filter estimate (m/s)
    /vertical_velocity/depth  (std_msgs/Float32) - raw depth-derived velocity (m/s)
    /vertical_velocity/imu    (std_msgs/Float32) - raw IMU-integrated velocity (m/s)

    all three are z-up (REP-103): positive = ascending, negative = descending

with use_header_stamps set, /depth is replaced by:
    /depth/stamped  (geometry_msgs/PointStamped) - point.z is the depth in meters, increasing downward

and this is published as well as the three topics above:
    /vertical_velocity/stamped  (geometry_msgs/TwistStamped) - twist.linear.z is the filter estimate,
                                                                stamped with the depth sample's stamp

how it works:
    depth differentiation alone is noisy. IMU integration alone drifts over time.
    a complementary filter combines both, making use of each's advantages, 
    while disregarding their disadvantages, since IMU handles fast changes, and
    depth derivative corrects long term drift.

        a_z_world = third row of R(q) . linear_acceleration   (sensor frame -> world frame)
        v_depth   = -(depth_now - depth_prev) / dt             (negated: depth increases downward)
        v_imu     = v_prev + (a_z_world - gravity) * dt
        v_fused   = alpha * v_imu + (1 - alpha) * v_depth

    R(q) is the rotation matrix of the IMU orientation quaternion. if the IMU has no orientation
    (orientation_covariance[0] == -1) or sends a zero quaternion, the raw sensor z is used instead,
    which assumes the IMU is level, and a warning is logged once.

    by default v_imu uses the latest IMU sample over the whole depth interval. with use_header_stamps,
    every IMU sample between the two depth stamps is integrated instead, each one held until the
    next sample's stamp:

        v_imu     = v_prev + sum over IMU samples of (a_z_world - gravity) * (time until the next sample)

parameters:
    alpha       (float, default 0.98) - filter coefficient/constant. a high alpha means we trust the IMU more at fast timescales.
                                        a low alpha means we trust the depth derivative more (this would be laggy but drift free).
    max_dt      (float, default 1.0)  - reject gaps larger than these many seconds.
    gravity     (float, default 9.81) - gravitational acceleration in m/s^2. tunable for different latitudes/altitudes.
    depth_scale (float, default 1.0)  - scale factor applied to raw depth readings. use to convert sensor units to metres
                                        (e.g. 0.001 for mm, 0.01 for cm).
    use_header_stamps (bool, default False) - time samples by their header stamps instead of their arrival time.
                                              dt comes from consecutive /depth/stamped stamps, the IMU age is
                                              the depth stamp minus the IMU stamp, and every IMU sample is
                                              integrated by its stamp. useful for rosbag replay.
    frame_id    (string, default "odom") - header.frame_id of /vertical_velocity/stamped.
"""

import bisect
import math
import signal

from geometry_msgs.msg import PointStamped, TwistStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32

#defining acceleration due to gravity. we'll subtract this from the world frame z axis later.
GRAVITY = 9.81


def stamp_to_seconds(stamp):
    """convert a header stamp (builtin_interfaces/Time) to seconds."""
    return stamp.sec + stamp.nanosec * 1e-9


class FusedDataNode(Node):

    def __init__(self, **kwargs):
        #kwargs are passed on to Node, e.g. parameter_overrides in the tests
        super().__init__("fused_data", **kwargs)

        #some of the tunable parameters
        self.declare_parameter("alpha", 0.98)
        self.declare_parameter("max_dt", 1.0)
        self.declare_parameter("gravity", GRAVITY)
        self.declare_parameter("depth_scale", 1.0)
        self.declare_parameter("use_header_stamps", False)
        self.declare_parameter("frame_id", "odom")
        self.alpha = self.get_parameter("alpha").value
        self.max_dt = self.get_parameter("max_dt").value
        self.gravity = self.get_parameter("gravity").value
        self.depth_scale = self.get_parameter("depth_scale").value
        self.use_header_stamps = self.get_parameter("use_header_stamps").value
        self.frame_id = self.get_parameter("frame_id").value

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

        #stamped mode only: every IMU sample as (stamp in seconds, world frame z acceleration minus
        #gravity), kept sorted by stamp so fuse() can integrate all of them between depth samples
        self.imu_samples = []

        #set after we've warned that the IMU has no orientation, so the warning is only logged once
        self.warned_no_orientation = False

        #the subscribers and publishers. in stamped mode the depth input needs a header, so
        #/depth/stamped replaces /depth, and a stamped copy of the estimate is published too
        self.create_subscription(Imu, "/imu/data", self.imu_callback, qos_profile_sensor_data)
        if self.use_header_stamps:
            self.create_subscription(
                PointStamped, "/depth/stamped", self.depth_stamped_callback, qos_profile_sensor_data)
        else:
            self.create_subscription(Float32, "/depth", self.depth_callback, qos_profile_sensor_data)
        self.vel_pub = self.create_publisher(Float32, "/vertical_velocity", 10)
        self.vel_depth_pub = self.create_publisher(Float32, "/vertical_velocity/depth", 10)
        self.vel_imu_pub = self.create_publisher(Float32, "/vertical_velocity/imu", 10)
        self.vel_stamped_pub = None
        if self.use_header_stamps:
            self.vel_stamped_pub = self.create_publisher(TwistStamped, "/vertical_velocity/stamped", 10)

        self.get_logger().info("fused_data node started.")

    def imu_callback(self, msg):
        #we'll just store the latest IMU message and its arrival time. the sensor fusion happens in fuse().
        if not self.use_header_stamps:
            self.latest_imu = msg
            self.latest_imu_time = self.get_clock().now().nanoseconds * 1e-9
            return

        #in stamped mode we also buffer every sample by its stamp, already rotated into the world
        #frame with gravity removed, so fuse() can integrate all of them between depth samples.
        #a non-finite sample is dropped, so the sample before it is held over its slot instead
        a_z = self.world_z_acceleration(msg) - self.gravity
        if not math.isfinite(a_z):
            return
        bisect.insort(self.imu_samples, (stamp_to_seconds(msg.header.stamp), a_z))
        self.latest_imu = msg
        self.latest_imu_time = self.imu_samples[-1][0]

        #if depth stops arriving, fuse() never trims the buffer, so we bound it here. a valid depth
        #interval is at most max_dt long, so unless the IMU stamps run more than max_dt ahead of the
        #depth stamps, it never needs a sample older than 2 * max_dt before the newest one
        self.drop_imu_samples_before(self.latest_imu_time - 2.0 * self.max_dt)

    def depth_callback(self, msg):
        #std_msgs/Float32 has no header, so the sample is timed by its arrival on the node's clock
        self.fuse(msg.data, self.get_clock().now().nanoseconds * 1e-9)

    def depth_stamped_callback(self, msg):
        #the sample is timed by its header stamp. point.z is the depth, increasing downward like /depth
        self.fuse(msg.point.z, stamp_to_seconds(msg.header.stamp), msg.header.stamp)

    def fuse(self, current_depth, current_time, stamp=None):
        """
        run one filter step for a depth sample taken at current_time (seconds).

        current_time and latest_imu_time are both arrival times by default, or both header stamps
        in stamped mode, so dt and the IMU age below mean the same thing in either mode. stamp is
        the depth header stamp, only given in stamped mode, and goes on the TwistStamped output.
        """
        #we'll need an IMU reading before we can fuse anything
        if self.latest_imu is None:
            return

        if not math.isfinite(current_depth):
            return
        current_depth *= self.depth_scale

        #if the IMU has gone silent, reset rather than fusing with stale acceleration
        imu_age = current_time - self.latest_imu_time
        if imu_age > self.max_dt:
            self.get_logger().warning(f"IMU data stale ({imu_age:.3f}s). Resetting.")
            self.v_fused = 0.0
            self.prev_depth = None
            self.prev_time = None
            self.latest_imu = None
            self.latest_imu_time = None
            self.imu_samples.clear()
            return

        #the first message. we initialise the state and wait for the next one
        if self.prev_time is None:
            self.prev_depth = current_depth
            self.prev_time = current_time
            return

        dt = current_time - self.prev_time

        #in stamped mode, a depth stamp equal to the previous one is a repeat of that sample, so we
        #skip it and keep the filter running. an older (out-of-order) stamp still resets below
        if stamp is not None and dt == 0.0:
            self.get_logger().warning("Skipping depth sample with a duplicate stamp.")
            return

        #we'll skip readings if time gap is invalid or too large (eg. after a sensor dropout).
        #in stamped mode, dt < 0 here means an out-of-order stamp
        if dt <= 0.0 or dt > self.max_dt:
            self.get_logger().warning(f"Skipping: dt={dt:.3f}s out of range. Resetting.")
            self.prev_depth = current_depth
            self.prev_time = current_time
            self.v_fused = 0.0
            return

        #the depth derived velocity (noisy but drift free)
        #depth increases downward, so we negate its rate to get a z-up velocity (REP-103), the same
        #convention as the IMU term below. positive = ascending
        v_depth = -(current_depth - self.prev_depth) / dt

        #the IMU derived velocity (smooth but drifts if not corrected)
        #the accelerometer measures in the sensor frame, so we rotate the reading into the
        #world frame and take its vertical (z-up) component. we'll then subtract gravity because
        #a stationary IMU reads 9.81 m/s^2 upward in the world frame, whatever its tilt
        if stamp is None:
            a_z_world = self.world_z_acceleration(self.latest_imu)
            if not math.isfinite(a_z_world):
                return
            a_z = a_z_world - self.gravity
            v_imu = self.v_fused + a_z * dt
        else:
            #in stamped mode imu_callback has already done that for every sample, so rather than
            #holding the latest one over the whole interval we integrate all of them by their stamps
            v_imu = self.v_fused + self.integrate_imu(self.prev_time, current_time)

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

        if stamp is not None:
            #stamped with the depth sample's time, so the estimate lines up with its input on replay
            twist_out = TwistStamped()
            twist_out.header.stamp = stamp
            twist_out.header.frame_id = self.frame_id
            twist_out.twist.linear.z = self.v_fused
            self.vel_stamped_pub.publish(twist_out)

        self.get_logger().debug(
            f"v_depth={v_depth:.3f}  v_imu={v_imu:.3f}  v_fused={self.v_fused:.3f} m/s")

        self.prev_depth = current_depth
        self.prev_time = current_time
        if stamp is not None:
            #the samples up to this stamp are integrated. only the newest of them is still needed
            self.drop_imu_samples_before(current_time)

    def integrate_imu(self, t0, t1):
        """
        return the IMU velocity change from t0 to t1 in stamped mode, using every buffered sample.

        each sample's acceleration is held from its stamp until the next sample's stamp. the newest
        sample at or before t0 covers the start of the interval, and the last sample before t1 is
        held up to t1, so the partial intervals at both ends are covered. samples stamped after t1
        are left for the next interval. if no sample is at or before t0, the first one is held
        back to t0.
        """
        first = bisect.bisect_right(self.imu_samples, (t0, math.inf))
        last = bisect.bisect_right(self.imu_samples, (t1, math.inf))
        a_held = self.imu_samples[max(first - 1, 0)][1]
        t_held = t0
        dv = 0.0
        for t, a in self.imu_samples[first:last]:
            dv += a_held * (t - t_held)
            t_held, a_held = t, a
        return dv + a_held * (t1 - t_held)

    def drop_imu_samples_before(self, t):
        """
        drop the buffered IMU samples stamped at or before t, except the newest of them, which is
        still the acceleration held from t until the next sample.
        """
        n = bisect.bisect_right(self.imu_samples, (t, math.inf))
        del self.imu_samples[:max(n - 1, 0)]

    def world_z_acceleration(self, imu):
        """
        return the world frame vertical (z-up) component of the IMU's linear acceleration.

        imu.orientation is the quaternion (x, y, z, w) of the sensor frame relative to the world
        frame, so its rotation matrix R(q) takes a sensor frame vector into the world frame. we
        only need the world z component, which is the third row of R(q) dotted with the reading:

            a_z_world = 2(xz - wy) * a_x + 2(yz + wx) * a_y + (1 - 2(x^2 + y^2)) * a_z

        if the driver doesn't provide orientation (orientation_covariance[0] == -1, the
        sensor_msgs/Imu convention) or sends a zero quaternion, we fall back to the raw sensor z
        reading, which is only correct while the IMU is level.
        """
        a = imu.linear_acceleration
        q = imu.orientation
        norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)

        if imu.orientation_covariance[0] == -1.0 or norm == 0.0:
            if not self.warned_no_orientation:
                self.get_logger().warning(
                    "IMU orientation unavailable. Using raw z acceleration, "
                    "which assumes the IMU is level.")
                self.warned_no_orientation = True
            return a.z

        #normalise first so R(q) is a pure rotation
        x, y, z, w = q.x / norm, q.y / norm, q.z / norm, q.w / norm
        return (2.0 * (x * z - w * y) * a.x
                + 2.0 * (y * z + w * x) * a.y
                + (1.0 - 2.0 * (x * x + y * y)) * a.z)


def main(args=None):
    rclpy.init(args=args)
    node = FusedDataNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        #under ros2 launch a terminal ctrl-c reaches the node twice, straight from the terminal and
        #again when launch forwards it. ignore any further SIGINT so it can't interrupt the cleanup
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        #on ctrl-c rclpy's signal handler has usually shut the context down already, and calling
        #rclpy.shutdown() again raises an RCLError, so only shut down if it hasn't happened yet
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
