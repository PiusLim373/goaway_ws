from htxgrrt_msgs.msg import RobotMainStatus
from localization_manager.localization_manager_node import ALLOWED_STATES


def test_relocalize_allowed_while_stopped_after_a_route():
    for state in (RobotMainStatus.WAITING, RobotMainStatus.STATION, RobotMainStatus.CHARGING):
        assert state in ALLOWED_STATES


def test_relocalize_refused_while_driving():
    assert RobotMainStatus.NAVIGATING not in ALLOWED_STATES
