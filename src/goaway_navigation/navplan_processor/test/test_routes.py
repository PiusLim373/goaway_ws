from htxgrrt_msgs.msg import (DockingStatus, NavigationPlan, RobotMainStatus, RouteSegment,
                              Waypoint)
from navplan_processor.navplan_processor_node import (build_route, check_end_action,
                                                      check_waypoints, docking_refusal,
                                                      state_refusal)

A = '11111111-1111-4111-8111-111111111111'
B = '22222222-2222-4222-8222-222222222222'


def wp(i, map_id, kind=Waypoint.SIMPLE, new_map_id='', x=1.0):
    w = Waypoint(id=i, map_id=map_id, type=kind, new_map_id=new_map_id)
    w.pose.position.x = x
    w.pose.orientation.w = 1.0
    if new_map_id:
        w.new_map_pose.position.x = 5.0
        w.new_map_pose.orientation.w = 1.0
    return w


def exists(map_id):
    return map_id in (A, B)


def test_two_map_route():
    plan = [wp(1, A), wp(2, A, Waypoint.MAP_SWITCH, B), wp(3, B)]
    assert check_waypoints(plan, A, exists) is None
    route = build_route(plan)
    assert [s.end_action for s in route.route_segments] == [
        RouteSegment.MAP_SWITCHING, RouteSegment.IDLE]
    arrival = route.route_segments[1].waypoints[0]
    assert arrival.map_id == B and arrival.pose.position.x == 5.0


def test_rejects():
    assert 'localized on' in check_waypoints([wp(1, B)], A, exists)
    assert 'not a map_id' in check_waypoints([wp(1, 'lvl1')], A, exists)
    missing = '33333333-3333-4333-8333-333333333333'
    assert 'does not exist' in check_waypoints([wp(1, missing)], missing, exists)
    assert 'map_switch waypoint' in check_waypoints([wp(1, A), wp(2, B)], A, exists)


def test_label_in_messages():
    reason = check_waypoints([wp(1, B)], A, exists, label=lambda m: f'name-{m[:4]}')
    assert 'name-2222' in reason and 'name-1111' in reason


def test_last_segment_carries_end_action():
    plan = [wp(1, A), wp(2, A, Waypoint.MAP_SWITCH, B), wp(3, B)]
    route = build_route(plan, NavigationPlan.STATION)
    assert [s.end_action for s in route.route_segments] == [
        RouteSegment.MAP_SWITCHING, RouteSegment.STATION]
    assert build_route([wp(1, A)], NavigationPlan.WAIT).route_segments[0].end_action == \
        RouteSegment.WAIT


def test_end_action_checks():
    plan = [wp(1, A), wp(2, A)]
    for ok in (NavigationPlan.IDLE, NavigationPlan.WAIT, NavigationPlan.STATION):
        assert check_end_action(ok, plan) is None
    assert 'end_action' in check_end_action('', plan)
    assert 'dance' in check_end_action('dance', plan)
    assert 'charger' in check_end_action(NavigationPlan.CHARGE, plan)
    assert check_end_action(NavigationPlan.CHARGE, [wp(1, A), wp(2, A, Waypoint.CHARGER)]) is None


def test_state_refusal():
    for ok in (RobotMainStatus.IDLE, RobotMainStatus.CANCELED, RobotMainStatus.NAVIGATION_FAILED,
               RobotMainStatus.WAITING, RobotMainStatus.CHARGING):
        assert state_refusal(ok) is None
    assert 'station' in state_refusal(RobotMainStatus.STATION)
    assert 'release' in state_refusal(RobotMainStatus.STATION)
    assert 'cancel' in state_refusal(RobotMainStatus.NAVIGATING)


def test_no_plan_while_docking():
    def refusal(status):
        return docking_refusal(DockingStatus(docking_id=7, status=status))
    assert 'docking 7' in refusal(DockingStatus.EXECUTING)
    for status in (DockingStatus.IDLE, DockingStatus.COMPLETED, DockingStatus.FAILED):
        assert refusal(status) is None
    assert docking_refusal(None) is None
