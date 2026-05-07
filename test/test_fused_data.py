"""
Unit tests for FusedDataNode.

These tests test the filter logic directly without needing to
run a ROS2 system, real sensors, or any other simulation.

We initialise rclpy once for the whole module, create the node,
and call the callbacks manually with fake messages.
"""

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


def make_depth(value):
    """Return a Float32 depth message."""
    msg = Float32()
    msg.data = value
    return msg


def make_imu_full(ax=0.0, ay=0.0, az=GRAVITY,
                  qx=0.0, qy=0.0, qz=0.0, qw=1.0,
                  orientation_known=True):
    """Return an Imu message with acceleration, orientation, and covariance set."""
    msg = Imu()
    msg.linear_acceleration.x = ax
    msg.linear_acceleration.y = ay
    msg.linear_acceleration.z = az
    msg.orientation.x = qx
    msg.orientation.y = qy
    msg.orientation.z = qz
    msg.orientation.w = qw
    if not orientation_known:
        msg.orientation_covariance[0] = -1.0
    return msg


class _MessageCapture:
    """Drop-in replacement for a publisher that records the last message."""
    def __init__(self):
        self.last_msg = None

    def publish(self, msg):
        self.last_msg = msg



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


def test_descending_gives_positive_velocity(node):
    """increasing depth should produce a positive velocity estimate."""
    node.imu_callback(make_imu(GRAVITY))
    node.depth_callback(make_depth(10.0))

    node.prev_time -= 0.5  #simulate 0.5 seconds passing

    node.depth_callback(make_depth(11.0))  #descended 1 meter

    assert node.v_fused > 0.0


def test_ascending_gives_negative_velocity(node):
    """decreasing depth should produce a negative velocity estimate."""
    node.imu_callback(make_imu(GRAVITY))
    node.depth_callback(make_depth(10.0))

    node.prev_time -= 0.5

    node.depth_callback(make_depth(9.0))  #ascended 1 meter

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

    v_depth = (depth_2 - depth_1) / actual_dt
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

    expected_v_depth = (12.0 - 10.0) / actual_dt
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

    v_depth_expected = (11.0 - 10.0) / actual_dt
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


#dynamic parameter reconfiguration


def test_alpha_updated_dynamically(node):
    """_on_set_parameters should apply a valid alpha update immediately."""
    result = node._on_set_parameters([Parameter("alpha", Parameter.Type.DOUBLE, 0.5)])
    assert result.successful
    assert node.alpha == 0.5


def test_invalid_alpha_rejected_dynamically(node):
    """_on_set_parameters should reject alpha outside [0, 1] and leave it unchanged."""
    result = node._on_set_parameters([Parameter("alpha", Parameter.Type.DOUBLE, 1.5)])
    assert not result.successful
    assert node.alpha == 0.98


def test_gravity_updated_dynamically(node):
    """_on_set_parameters should apply a valid gravity update immediately."""
    result = node._on_set_parameters([Parameter("gravity", Parameter.Type.DOUBLE, 9.78)])
    assert result.successful
    assert node.gravity == 9.78


def test_depth_scale_updated_dynamically(node):
    """_on_set_parameters should apply a valid depth_scale update immediately."""
    result = node._on_set_parameters([Parameter("depth_scale", Parameter.Type.DOUBLE, 0.001)])
    assert result.successful
    assert node.depth_scale == 0.001


def test_invalid_depth_scale_rejected_dynamically(node):
    """_on_set_parameters should reject a non-positive depth_scale."""
    result = node._on_set_parameters([Parameter("depth_scale", Parameter.Type.DOUBLE, -1.0)])
    assert not result.successful
    assert node.depth_scale == 1.0


#orientation compensation


def test_identity_orientation_gives_same_result_as_raw_z(node):
    """Identity quaternion (level IMU) should give the same v_fused as no orientation."""
    node.imu_callback(make_imu_full(az=GRAVITY, qw=1.0))  #level, stationary
    node.depth_callback(make_depth(10.0))
    node.prev_time -= 0.1
    node.depth_callback(make_depth(10.0))  #no depth change

    assert abs(node.v_fused) < 1e-6


def test_orientation_compensation_180_roll(node):
    """Upside-down (180 roll): raw z reads -gravity, but world-frame z should still give gravity."""
    #180-degree rotation around x-axis: q = (1, 0, 0, 0)
    #body z-axis points down; gravity reaction appears as -9.81 on body z
    node.imu_callback(make_imu_full(az=-GRAVITY, qx=1.0, qy=0.0, qz=0.0, qw=0.0))
    node.depth_callback(make_depth(10.0))
    node.prev_time -= 0.1
    node.depth_callback(make_depth(10.0))  #no depth change

    assert abs(node.v_fused) < 1e-6  #correctly reads as stationary after compensation


def test_zero_quaternion_falls_back_to_raw_z(node):
    """All-zero quaternion (uninitialized) should fall back to raw linear_acceleration.z."""
    node.imu_callback(make_imu_full(az=GRAVITY, qx=0.0, qy=0.0, qz=0.0, qw=0.0))
    node.depth_callback(make_depth(10.0))
    node.prev_time -= 0.1
    node.depth_callback(make_depth(10.0))

    assert abs(node.v_fused) < 1e-6


def test_unknown_orientation_covariance_falls_back_to_raw_z(node):
    """orientation_covariance[0] == -1 should fall back to raw z regardless of quaternion."""
    node.imu_callback(make_imu_full(az=GRAVITY, qx=0.5, qy=0.5, qz=0.5, qw=0.5,
                                    orientation_known=False))
    node.depth_callback(make_depth(10.0))
    node.prev_time -= 0.1
    node.depth_callback(make_depth(10.0))

    assert abs(node.v_fused) < 1e-6
