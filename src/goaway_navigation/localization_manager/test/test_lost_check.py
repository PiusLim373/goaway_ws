"""The lost check rides out a big turn, but still catches a robot that is really lost."""

import pytest
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from htxgrrt_msgs.msg import RobotMainStatus
from localization_manager.localization_manager_node import LocalizationManagerNode


@pytest.fixture
def node():
    # Own domain: must never reach a robot on the network
    rclpy.init(domain_id=77)
    n = LocalizationManagerNode()
    n._publish_status(RobotMainStatus.LOCALIZED)
    yield n
    n.destroy_node()
    rclpy.shutdown()


def feed(node, xy_std, yaw_std, count):
    msg = PoseWithCovarianceStamped()
    msg.pose.covariance[0] = msg.pose.covariance[7] = xy_std ** 2 / 2
    msg.pose.covariance[35] = yaw_std ** 2
    for _ in range(count):
        node._amcl_pose_cb(msg)


@pytest.mark.parametrize('xy_std, yaw_std', [(0.75, 0.2), (0.3, 0.5)])
def test_spread_of_a_big_turn_is_not_lost(node, xy_std, yaw_std):
    feed(node, xy_std, yaw_std, 200)
    assert node._status == RobotMainStatus.LOCALIZED


@pytest.mark.parametrize('xy_std, yaw_std', [(1.5, 0.1), (0.1, 0.9)])
def test_wide_spread_is_lost_after_the_debounce(node, xy_std, yaw_std):
    count = node.get_parameter('lost_debounce_count').value
    feed(node, xy_std, yaw_std, count - 1)
    assert node._status == RobotMainStatus.LOCALIZED
    feed(node, xy_std, yaw_std, 1)
    assert node._status == RobotMainStatus.LOCALIZATION_LOST


def test_one_good_update_restarts_the_count(node):
    count = node.get_parameter('lost_debounce_count').value
    feed(node, 1.5, 0.1, count - 1)
    feed(node, 0.2, 0.1, 1)
    feed(node, 1.5, 0.1, count - 1)
    assert node._status == RobotMainStatus.LOCALIZED


def test_acquiring_a_fix_stays_strict(node):
    cov = [0.0] * 36
    cov[0] = cov[7] = 0.3 ** 2 / 2
    assert node._confidence_from(cov) == pytest.approx(0.4)
