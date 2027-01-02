import math

from goaway_yasmin.goaway_yasmin_node import (already_there, docking_refusal, end_outcome,
                                              yaw_of)
from geometry_msgs.msg import Pose
from htxgrrt_msgs.msg import DockingStatus, Route, RouteSegment, Waypoint


def pose(x, y, yaw):
    p = Pose()
    p.position.x, p.position.y = x, y
    p.orientation.z, p.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return p


def route(*end_actions):
    return Route(route_segments=[RouteSegment(waypoints=[Waypoint()], end_action=a)
                                 for a in end_actions])


def test_end_outcome_follows_last_segment():
    assert end_outcome(route(RouteSegment.MAP_SWITCHING, RouteSegment.STATION)) == 'station'
    assert end_outcome(route(RouteSegment.WAIT)) == 'wait'
    assert end_outcome(route(RouteSegment.CHARGE)) == 'charge'
    assert end_outcome(route(RouteSegment.IDLE)) == 'idle'


def test_end_outcome_defaults_to_idle():
    # A bare navgoal has no route; an unknown action never strands the robot
    assert end_outcome(None) == 'idle'
    assert end_outcome(route('')) == 'idle'


def test_yaw_of():
    assert abs(yaw_of(pose(0, 0, 1.2)) - 1.2) < 1e-9


def test_already_there():
    goal = pose(1.0, 2.0, 0.5)
    assert already_there((1.1, 2.1, 0.6), goal, 0.25, 0.25)
    assert not already_there((1.4, 2.0, 0.5), goal, 0.25, 0.25)
    assert not already_there((1.0, 2.0, 1.0), goal, 0.25, 0.25)
    # Yaw wraps at +-pi
    back = pose(0, 0, math.pi - 0.05)
    assert already_there((0, 0, -math.pi + 0.05), back, 0.25, 0.25)
    assert not already_there(None, goal, 0.25, 0.25)


def test_nothing_is_driven_while_docking():
    def refusal(status):
        return docking_refusal(DockingStatus(docking_id=7, status=status))
    assert 'docking 7' in refusal(DockingStatus.EXECUTING)
    for status in (DockingStatus.IDLE, DockingStatus.COMPLETED, DockingStatus.FAILED):
        assert refusal(status) is None
    assert docking_refusal(None) is None
