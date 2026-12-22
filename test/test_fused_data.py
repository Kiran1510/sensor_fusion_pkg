"""
Unit tests for FusedDataNode.

These tests test the filter logic directly without needing to
run a ROS2 system, real sensors, or any other simulation.

We initialise rclpy once for the whole module, create the node,
and call the callbacks manually with fake messages.
"""

import math

from geometry_msgs.msg import PointStamped
import pytest
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32

from sensor_fusion_pkg.fused_data_node import FusedDataNode, GRAVITY



#helpers                                                                


def make_imu(az):
    """Return a minimal imu message with linear_acceleration.z set to az."""
    msg = Imu()
    msg.linear_acceleration.z = az
    return msg


def make_tilted_imu(axis, angle_deg, f_up=GRAVITY):
    """
    Return an imu message rolled (axis "x") or pitched (axis "y") by angle_deg.

    orientation is the quaternion for that single axis rotation. the accelerometer reads
    the world frame specific force (0, 0, f_up) expressed in the tilted sensor frame,
    i.e. R^T (0, 0, f_up) with R the textbook R_x or R_y. a stationary IMU has f_up = GRAVITY.
    """
    angle = math.radians(angle_deg)
    msg = Imu()
    msg.orientation.w = math.cos(angle / 2.0)
    if axis == "x":
        msg.orientation.x = math.sin(angle / 2.0)
        msg.linear_acceleration.y = f_up * math.sin(angle)
    else:
        msg.orientation.y = math.sin(angle / 2.0)
        msg.linear_acceleration.x = -f_up * math.sin(angle)
    msg.linear_acceleration.z = f_up * math.cos(angle)
    return msg


def make_depth(value):
    """Return a Float32 depth message."""
    msg = Float32()
    msg.data = value
    return msg


def make_stamped_imu(az, sec, nanosec=0):
    """Return a make_imu message with header.stamp set to sec + nanosec."""
    msg = make_imu(az)
    msg.header.stamp.sec = sec
    msg.header.stamp.nanosec = nanosec
    return msg


def make_stamped_depth(value, sec, nanosec=0):
    """Return a PointStamped depth message (depth in point.z) with header.stamp set to sec + nanosec."""
    msg = PointStamped()
    msg.point.z = value
    msg.header.stamp.sec = sec
    msg.header.stamp.nanosec = nanosec
    return msg


class _MessageCapture:
    """Drop-in replacement for a publisher that records the last message."""
    def __init__(self):
        self.last_msg = None

    def publish(self, msg):
        self.last_msg = msg


class _LogCapture:
    """Drop-in replacement for the node's logger that records warning messages."""
    def __init__(self):
        self.warnings = []

    def warning(self, msg):
        self.warnings.append(msg)

    def debug(self, msg):
        pass



#fixtures


@pytest.fixture(scope="module")
def ros():
    """Initialise and shut down rclpy once for the entire test module."""
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def node(ros):
    """Create a fresh FusedDataNode for each test, destroy it after."""
    n = FusedDataNode()
    yield n
    n.destroy_node()


@pytest.fixture
def stamped_node(ros):
    """Create a fresh FusedDataNode with use_header_stamps enabled, destroy it after."""
    n = FusedDataNode(parameter_overrides=[Parameter("use_header_stamps", value=True)])
    yield n
    n.destroy_node()



#tests                                                                    


def test_node_initialises(node):
    """Node should start with zeroed filter state."""
    assert node.v_fused == 0.0
    assert node.prev_depth is None
    assert node.prev_time is None
    assert node.latest_imu is None


def test_imu_callback_stores_message(node):
    """imu_callback should store the message without triggering fusion."""
    msg = make_imu(GRAVITY)
    node.imu_callback(msg)
    assert node.latest_imu is not None
    assert node.latest_imu.linear_acceleration.z == GRAVITY


def test_depth_callback_ignored_without_imu(node):
    """depth_callback should do nothing if no IMU message has arrived yet."""
    node.depth_callback(make_depth(10.0))
    #state should remain uninitialised
    assert node.prev_depth is None


def test_first_depth_message_initialises_state(node):
    """first depth message after IMU arrives should set prev_depth and prev_time."""
    node.imu_callback(make_imu(GRAVITY))
    node.depth_callback(make_depth(5.0))
    assert node.prev_depth == 5.0
    assert node.prev_time is not None


def test_stationary_velocity_is_near_zero(node):
    """
    with no real motion, v_fused should stay close to zero.

    when the IMU reads exactly GRAVITY (stationary), a_z_compensated = 0.
    v_imu = v_prev + 0 * dt = 0.
    when depth doesn't change, v_depth = 0.
    so v_fused should stay at 0.
    """
    node.imu_callback(make_imu(GRAVITY))  # a_z = 9.81 ; compensated = 0

    #first depth message just initialises state
    node.depth_callback(make_depth(10.0))

    #manually advance time so dt is valid
    node.prev_time -= 0.1  # simulate 100ms passing

    #second depth message at same depth ; v_depth = 0
    node.depth_callback(make_depth(10.0))

    assert abs(node.v_fused) < 1e-6


def test_descending_gives_negative_velocity(node):
    """increasing depth should produce a negative (z-up, REP-103) velocity estimate."""
    node.imu_callback(make_imu(GRAVITY))
    node.depth_callback(make_depth(10.0))

    node.prev_time -= 0.5  #simulate 0.5 seconds passing

    node.depth_callback(make_depth(11.0))  #descended 1 meter

    assert node.v_fused < 0.0


def test_ascending_gives_positive_velocity(node):
    """decreasing depth should produce a positive (z-up, REP-103) velocity estimate."""
    node.imu_callback(make_imu(GRAVITY))
    node.depth_callback(make_depth(10.0))

    node.prev_time -= 0.5

    node.depth_callback(make_depth(9.0))  #ascended 1 meter

    assert node.v_fused > 0.0


def test_depth_and_imu_velocities_agree_in_sign(node):
    """
    descending and accelerating downward should give the same sign on all three outputs.

    depth increasing and a downward net acceleration both mean moving down. both sources
    are z-up (REP-103), so all three outputs should be negative.
    """
    depth_capture = _MessageCapture()
    imu_capture = _MessageCapture()
    node.vel_depth_pub = depth_capture
    node.vel_imu_pub = imu_capture

    node.imu_callback(make_imu(GRAVITY - 1.0))  #1 m/s^2 net downward acceleration
    node.depth_callback(make_depth(10.0))
    node.prev_time -= 0.1
    node.depth_callback(make_depth(10.1))  #descended 0.1 meter

    assert depth_capture.last_msg.data < 0.0
    assert imu_capture.last_msg.data < 0.0
    assert node.v_fused < 0.0


def test_stale_dt_resets_filter(node):
    """a dt larger than max_dt should reset v_fused to zero."""
    node.imu_callback(make_imu(GRAVITY))
    node.depth_callback(make_depth(10.0))

    #force a gap larger than max_dt to check stale values (default 1.0s)
    node.prev_time -= 5.0
    node.v_fused = 3.0  #pretend filter had built up a value

    node.depth_callback(make_depth(10.0))

    assert node.v_fused == 0.0


def test_negative_dt_resets_filter(node):
    """a dt of zero or less should reset v_fused to zero."""
    node.imu_callback(make_imu(GRAVITY))
    node.depth_callback(make_depth(10.0))

    #advance prev_time into the future so the computed dt is negative
    node.prev_time += 5.0
    node.v_fused = 3.0

    node.depth_callback(make_depth(10.0))

    assert node.v_fused == 0.0


def test_filter_blend_matches_equation(node):
    """v_fused should be exactly alpha * v_imu + (1 - alpha) * v_depth."""
    depth_1, depth_2 = 10.0, 11.0

    node.imu_callback(make_imu(GRAVITY))  #compensated a_z = 0
    node.depth_callback(make_depth(depth_1))
    node.prev_time -= 0.1

    #capture prev_time before the call so we can recover the exact dt the node used
    prev_time_before = node.prev_time
    node.depth_callback(make_depth(depth_2))
    #after the callback, node.prev_time == current_time used internally
    actual_dt = node.prev_time - prev_time_before

    v_depth = (depth_1 - depth_2) / actual_dt  #depth increases downward, velocity is z-up
    v_imu = 0.0  #a_z_compensated = 0, v_prev = 0
    expected = node.alpha * v_imu + (1.0 - node.alpha) * v_depth

    assert node.v_fused == pytest.approx(expected)


def test_stale_imu_resets_filter(node):
    """if the IMU has been silent for longer than max_dt, v_fused should reset."""
    node.imu_callback(make_imu(GRAVITY))
    node.depth_callback(make_depth(10.0))

    node.prev_time -= 0.1  #valid depth dt
    node.v_fused = 3.0

    #make the IMU timestamp look stale (beyond max_dt = 1.0)
    node.latest_imu_time -= 5.0

    node.depth_callback(make_depth(10.0))

    assert node.v_fused == 0.0
    assert node.latest_imu is None


def test_raw_depth_publisher_value(node):
    """vel_depth_pub should publish the depth-derived velocity."""
    capture = _MessageCapture()
    node.vel_depth_pub = capture

    node.imu_callback(make_imu(GRAVITY))
    node.depth_callback(make_depth(10.0))
    node.prev_time -= 0.1

    prev_time_before = node.prev_time
    node.depth_callback(make_depth(12.0))
    actual_dt = node.prev_time - prev_time_before

    expected_v_depth = (10.0 - 12.0) / actual_dt  #descending, so negative (z-up)
    assert capture.last_msg.data == pytest.approx(expected_v_depth)


def test_raw_imu_publisher_value(node):
    """vel_imu_pub should publish the IMU-integrated velocity."""
    capture = _MessageCapture()
    node.vel_imu_pub = capture

    a_z = GRAVITY + 1.0  #1 m/s^2 net upward acceleration
    node.imu_callback(make_imu(a_z))
    node.depth_callback(make_depth(10.0))
    node.prev_time -= 0.2

    prev_time_before = node.prev_time
    node.depth_callback(make_depth(10.0))
    actual_dt = node.prev_time - prev_time_before

    expected_v_imu = 0.0 + (a_z - GRAVITY) * actual_dt  #v_prev=0
    assert capture.last_msg.data == pytest.approx(expected_v_imu)


def test_nan_depth_is_ignored(node):
    """a NaN depth reading should leave filter state unchanged."""
    node.imu_callback(make_imu(GRAVITY))
    node.depth_callback(make_depth(10.0))
    node.prev_time -= 0.1
    node.v_fused = 1.5

    node.depth_callback(make_depth(float("nan")))

    assert node.v_fused == 1.5


def test_inf_depth_is_ignored(node):
    """an Inf depth reading should leave filter state unchanged."""
    node.imu_callback(make_imu(GRAVITY))
    node.depth_callback(make_depth(10.0))
    node.prev_time -= 0.1
    node.v_fused = 1.5

    node.depth_callback(make_depth(float("inf")))

    assert node.v_fused == 1.5


def test_nan_imu_acceleration_is_ignored(node):
    """a NaN IMU acceleration should leave filter state unchanged."""
    node.imu_callback(make_imu(GRAVITY))
    node.depth_callback(make_depth(10.0))
    node.prev_time -= 0.1
    node.v_fused = 1.5

    node.imu_callback(make_imu(float("nan")))
    node.depth_callback(make_depth(10.5))

    assert node.v_fused == 1.5


def test_depth_scale_applied(node):
    """depth readings should be multiplied by depth_scale before entering the filter."""
    node.depth_scale = 0.5  #treat sensor units as half-metres

    node.imu_callback(make_imu(GRAVITY))
    node.depth_callback(make_depth(20.0))  #effective depth = 10.0 m
    node.prev_time -= 0.1

    prev_time_before = node.prev_time
    node.depth_callback(make_depth(22.0))  #effective depth = 11.0 m
    actual_dt = node.prev_time - prev_time_before

    v_depth_expected = (10.0 - 11.0) / actual_dt  #descending, so negative (z-up)
    v_fused_expected = node.alpha * 0.0 + (1.0 - node.alpha) * v_depth_expected
    assert node.v_fused == pytest.approx(v_fused_expected)


def test_gravity_compensation_uses_parameter(node):
    """filter should use self.gravity for bias removal, not the hardcoded constant."""
    node.gravity = 9.78
    node.imu_callback(make_imu(9.78))  #a_z equals node.gravity, so compensated = 0
    node.depth_callback(make_depth(10.0))
    node.prev_time -= 0.1
    node.depth_callback(make_depth(10.0))  #no depth change, v_depth = 0

    assert abs(node.v_fused) < 1e-6  #both terms zero, so v_fused must be zero


def test_tilted_stationary_imu_gives_zero_velocity(node):
    """
    a stationary IMU rolled 30 deg reads g*cos(30) on its own z axis.

    subtracting gravity from that raw z would give a spurious -1.31 m/s^2. rotating the
    reading into the world frame first gives exactly gravity, so with constant depth both
    the fused and the IMU velocity should stay at zero.
    """
    capture = _MessageCapture()
    node.vel_imu_pub = capture

    node.imu_callback(make_tilted_imu("x", 30.0))
    node.depth_callback(make_depth(10.0))
    node.prev_time -= 0.1
    node.depth_callback(make_depth(10.0))  #no depth change, v_depth = 0

    assert abs(capture.last_msg.data) < 1e-6
    assert abs(node.v_fused) < 1e-6


def test_non_unit_quaternion_is_normalised(node):
    """a quaternion scaled by 2 is the same orientation, so it should still give zero velocity."""
    msg = make_tilted_imu("x", 30.0)
    msg.orientation.x *= 2.0
    msg.orientation.w *= 2.0
    node.imu_callback(msg)
    node.depth_callback(make_depth(10.0))
    node.prev_time -= 0.1
    node.depth_callback(make_depth(10.0))

    assert abs(node.v_fused) < 1e-6


def test_constant_vertical_acceleration_integrates_exactly(node):
    """
    a constant 0.5 m/s^2 upward acceleration should integrate to 0.5 * elapsed time.

    the acceleration is measured by an IMU pitched 30 deg. alpha = 1.0 makes v_fused equal
    v_imu, so the depth term drops out and the expected value is exact. we sum the actual dt
    the node used on each step.
    """
    node.alpha = 1.0
    capture = _MessageCapture()
    node.vel_imu_pub = capture

    node.imu_callback(make_tilted_imu("y", 30.0, f_up=GRAVITY + 0.5))
    node.depth_callback(make_depth(10.0))

    elapsed = 0.0
    for _ in range(3):
        node.prev_time -= 0.1
        prev_time_before = node.prev_time
        node.depth_callback(make_depth(10.0))
        elapsed += node.prev_time - prev_time_before

    assert node.v_fused == pytest.approx(0.5 * elapsed)
    assert capture.last_msg.data == pytest.approx(0.5 * elapsed)


def test_missing_orientation_falls_back_to_raw_z_and_warns_once(node, monkeypatch):
    """
    a missing orientation should fall back to raw z minus gravity and warn only once.

    orientation_covariance[0] == -1 means the driver has no orientation (sensor_msgs/Imu
    convention), so the node should ignore the quaternion even if one is set.
    """
    log = _LogCapture()
    monkeypatch.setattr(node, "get_logger", lambda: log)
    capture = _MessageCapture()
    node.vel_imu_pub = capture

    msg = make_imu(GRAVITY + 1.0)  #1 m/s^2 net upward acceleration on raw z
    msg.orientation.x = math.sin(math.radians(15.0))  #a 30 deg roll that must be ignored
    msg.orientation.w = math.cos(math.radians(15.0))
    msg.orientation_covariance[0] = -1.0
    node.imu_callback(msg)
    node.depth_callback(make_depth(10.0))

    for _ in range(2):
        node.prev_time -= 0.1
        prev_time_before = node.prev_time
        v_prev = node.v_fused
        node.depth_callback(make_depth(10.0))
        actual_dt = node.prev_time - prev_time_before
        assert capture.last_msg.data == pytest.approx(v_prev + 1.0 * actual_dt)

    orientation_warnings = [w for w in log.warnings if "orientation" in w]
    assert len(orientation_warnings) == 1
    assert node.warned_no_orientation


def test_zero_quaternion_falls_back_to_raw_z(node):
    """an all-zero quaternion carries no orientation, so it is treated like a missing one."""
    capture = _MessageCapture()
    node.vel_imu_pub = capture

    msg = make_imu(GRAVITY + 1.0)
    msg.orientation.w = 0.0  #x = y = z = 0 by default
    node.imu_callback(msg)
    node.depth_callback(make_depth(10.0))
    node.prev_time -= 0.1

    prev_time_before = node.prev_time
    node.depth_callback(make_depth(10.0))
    actual_dt = node.prev_time - prev_time_before

    assert capture.last_msg.data == pytest.approx(1.0 * actual_dt)
    assert node.warned_no_orientation


def test_alpha_parameter_default(node):
    """alpha should default to 0.98."""
    assert node.alpha == 0.98


def test_max_dt_parameter_default(node):
    """max_dt should default to 1.0."""
    assert node.max_dt == 1.0


def test_gravity_parameter_default(node):
    """gravity should default to 9.81."""
    assert node.gravity == GRAVITY


def test_depth_scale_parameter_default(node):
    """depth_scale should default to 1.0."""
    assert node.depth_scale == 1.0


def test_use_header_stamps_parameter_default(node):
    """use_header_stamps should default to False."""
    assert node.use_header_stamps is False


def test_frame_id_parameter_default(node):
    """frame_id should default to "odom"."""
    assert node.frame_id == "odom"


def test_default_mode_has_no_stamped_topics(node):
    """by default the node should subscribe to /depth only, and not create the stamped publisher."""
    sub_topics = [s.topic_name for s in node.subscriptions]
    pub_topics = [p.topic_name for p in node.publishers]

    assert "/depth" in sub_topics
    assert "/depth/stamped" not in sub_topics
    assert "/vertical_velocity/stamped" not in pub_topics
    assert node.vel_stamped_pub is None


def test_stamped_mode_swaps_depth_topic(stamped_node):
    """with use_header_stamps, /depth/stamped replaces /depth and the stamped publisher is added."""
    sub_topics = [s.topic_name for s in stamped_node.subscriptions]
    pub_topics = [p.topic_name for p in stamped_node.publishers]

    assert "/depth/stamped" in sub_topics
    assert "/depth" not in sub_topics
    for topic in ("/vertical_velocity", "/vertical_velocity/depth",
                  "/vertical_velocity/imu", "/vertical_velocity/stamped"):
        assert topic in pub_topics


def test_stamped_dt_comes_from_header_stamps(stamped_node):
    """
    in stamped mode, dt is the difference between depth header stamps, not wall clock time.

    the two depth messages are handled microseconds apart but stamped exactly 0.5 s apart, so
    the expected velocities use dt = 0.5 with no prev_time manipulation. a wall clock dt would
    give velocities thousands of times larger.
    """
    depth_capture = _MessageCapture()
    imu_capture = _MessageCapture()
    stamped_node.vel_depth_pub = depth_capture
    stamped_node.vel_imu_pub = imu_capture

    stamped_node.imu_callback(make_stamped_imu(GRAVITY + 1.0, 100))  #1 m/s^2 net upward acceleration
    stamped_node.depth_stamped_callback(make_stamped_depth(10.0, 100))
    stamped_node.depth_stamped_callback(make_stamped_depth(11.0, 100, 500_000_000))  #descended 1 m

    dt = 0.5
    v_depth = -(11.0 - 10.0) / dt  #-2.0 m/s, z-up
    v_imu = 0.0 + 1.0 * dt  #0.5 m/s
    expected = stamped_node.alpha * v_imu + (1.0 - stamped_node.alpha) * v_depth

    assert stamped_node.v_fused == pytest.approx(expected, rel=1e-12)
    assert depth_capture.last_msg.data == pytest.approx(v_depth)
    assert imu_capture.last_msg.data == pytest.approx(v_imu)


def test_stamped_duplicate_stamp_is_skipped_without_reset(stamped_node):
    """
    a depth stamp equal to the previous one is skipped: nothing is published and the filter keeps
    its state, so the next sample is fused against the last good one.
    """
    capture = _MessageCapture()
    stamped_capture = _MessageCapture()
    depth_capture = _MessageCapture()
    stamped_node.vel_pub = capture
    stamped_node.vel_stamped_pub = stamped_capture
    stamped_node.vel_depth_pub = depth_capture

    stamped_node.imu_callback(make_stamped_imu(GRAVITY, 100))
    stamped_node.depth_stamped_callback(make_stamped_depth(10.0, 100))
    stamped_node.depth_stamped_callback(make_stamped_depth(11.0, 100, 500_000_000))
    v_before = stamped_node.v_fused
    assert v_before != 0.0
    capture.last_msg = None
    stamped_capture.last_msg = None

    stamped_node.imu_callback(make_stamped_imu(GRAVITY, 100, 500_000_000))
    stamped_node.depth_stamped_callback(make_stamped_depth(12.0, 100, 500_000_000))  #same stamp again

    assert stamped_node.v_fused == v_before
    assert stamped_node.prev_depth == 11.0
    assert capture.last_msg is None
    assert stamped_capture.last_msg is None

    #the next sample is 0.5 s and 0.5 m deeper than the last good one, so v_depth = -1.0 m/s
    stamped_node.depth_stamped_callback(make_stamped_depth(11.5, 101))
    assert depth_capture.last_msg.data == pytest.approx(-1.0)


def test_stamped_out_of_order_stamp_is_rejected(stamped_node):
    """a depth stamp older than the previous one gives dt < 0, so the filter resets and publishes nothing."""
    capture = _MessageCapture()
    stamped_capture = _MessageCapture()
    stamped_node.vel_pub = capture
    stamped_node.vel_stamped_pub = stamped_capture

    stamped_node.imu_callback(make_stamped_imu(GRAVITY, 100))
    stamped_node.depth_stamped_callback(make_stamped_depth(10.0, 100))
    stamped_node.depth_stamped_callback(make_stamped_depth(11.0, 100, 500_000_000))
    assert stamped_node.v_fused != 0.0
    capture.last_msg = None
    stamped_capture.last_msg = None

    stamped_node.depth_stamped_callback(make_stamped_depth(10.5, 100, 250_000_000))  #older than the last one

    assert stamped_node.v_fused == 0.0
    assert capture.last_msg is None
    assert stamped_capture.last_msg is None


def test_stamped_stale_imu_resets_filter(stamped_node):
    """
    an IMU stamp more than max_dt older than the depth stamp should reset the filter.

    the IMU message was handled just now by the wall clock, so only its stamp makes it stale.
    """
    capture = _MessageCapture()
    stamped_node.vel_pub = capture

    stamped_node.imu_callback(make_stamped_imu(GRAVITY, 100))
    stamped_node.depth_stamped_callback(make_stamped_depth(10.0, 100, 500_000_000))  #IMU is 0.5 s old
    stamped_node.v_fused = 3.0

    #dt = 0.7 s is valid, but the IMU stamp is now 1.2 s old (beyond max_dt = 1.0)
    stamped_node.depth_stamped_callback(make_stamped_depth(10.0, 101, 200_000_000))

    assert stamped_node.v_fused == 0.0
    assert stamped_node.latest_imu is None
    assert capture.last_msg is None


def test_stamped_output_carries_depth_stamp_and_frame_id(stamped_node):
    """/vertical_velocity/stamped should carry v_fused in twist.linear.z, the depth stamp and frame_id."""
    capture = _MessageCapture()
    stamped_node.vel_stamped_pub = capture
    stamped_node.frame_id = "map"

    stamped_node.imu_callback(make_stamped_imu(GRAVITY, 100))
    stamped_node.depth_stamped_callback(make_stamped_depth(10.0, 100))
    stamped_node.depth_stamped_callback(make_stamped_depth(9.0, 100, 250_000_000))  #ascended 1 m

    msg = capture.last_msg
    assert msg.header.stamp.sec == 100
    assert msg.header.stamp.nanosec == 250_000_000
    assert msg.header.frame_id == "map"
    assert msg.twist.linear.z == stamped_node.v_fused
    assert msg.twist.linear.z > 0.0  #ascending is positive (z-up)
