"""The node against a fake robot, in ROS."""

from contextlib import contextmanager
import math
import threading
import time

from geometry_msgs.msg import PoseStamped, Twist
from goaway_docking.goaway_docking_node import DockingNode, LATCHED
from htxgrrt_msgs.msg import DockingStatus, RobotMainStatus
from htxgrrt_msgs.srv import DockingTrigger
from nav2_msgs.msg import Costmap
from nav_msgs.msg import Odometry
import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger


class FakeRobot(Node):
    """Walks by the speeds it gets while unpaused, and says what the real stack would say."""

    def __init__(self):
        super().__init__('fake_robot')
        self.pose, self.vel, self.vel_at = [1.0, 2.0, 0.5], (0.0, 0.0, 0.0), 0.0
        self.status = RobotMainStatus(walking_enabled=True)
        self.obstacles, self.costmap_on = [], True
        self.got = {'/cmd_vel_nav': [], '/cmd_vel': []}
        self.docking, self.goal = [], None
        self._odom = self.create_publisher(Odometry, '/odom', 1)
        self._main = self.create_publisher(RobotMainStatus, '/robot_main_status', 10)
        self._nav = self.create_publisher(String, '/yasmin_state', LATCHED)
        self._active = self.create_publisher(Bool, '/mission_executor/active', LATCHED)
        self._costmap = self.create_publisher(Costmap, '/local_costmap/costmap_raw', 1)
        for topic in self.got:
            self.create_subscription(Twist, topic, lambda m, t=topic: self._on_vel(t, m), 10)
        self.create_subscription(DockingStatus, '/docking_status', self.docking.append, LATCHED)
        self.create_subscription(PoseStamped, '/docking_goal',
                                 lambda m: setattr(self, 'goal', m), LATCHED)
        self.dock_cli = self.create_client(DockingTrigger, '/docking')
        self.cancel_cli = self.create_client(Trigger, '/cancel_docking')
        self.navigation('idle')
        self.mission(False)
        self.create_timer(0.02, self._walk)
        self.create_timer(0.1, self._say)

    def navigation(self, state):
        self._nav.publish(String(data=state))

    def mission(self, active):
        self._active.publish(Bool(data=active))

    def _on_vel(self, topic, m):
        self.got[topic].append((m.linear.x, m.linear.y, m.angular.z))
        self.vel, self.vel_at = self.got[topic][-1], time.monotonic()

    def _walk(self):
        if not self.status.is_paused and time.monotonic() - self.vel_at < 0.3:
            vx, vy, wz = self.vel
            x, y, yaw = self.pose
            self.pose = [x + (vx * math.cos(yaw) - vy * math.sin(yaw)) * 0.02,
                         y + (vx * math.sin(yaw) + vy * math.cos(yaw)) * 0.02, yaw + wz * 0.02]
        msg = Odometry()
        msg.header.frame_id = 'odom'
        msg.pose.pose.position.x, msg.pose.pose.position.y = self.pose[:2]
        msg.pose.pose.orientation.z = math.sin(self.pose[2] / 2)
        msg.pose.pose.orientation.w = math.cos(self.pose[2] / 2)
        self._odom.publish(msg)

    def _say(self):
        self._main.publish(self.status)
        if not self.costmap_on:
            return
        msg = Costmap()
        msg.metadata.size_x = msg.metadata.size_y = 100
        msg.metadata.resolution = 0.05
        ox, oy = self.pose[0] - 2.5, self.pose[1] - 2.5
        msg.metadata.origin.position.x, msg.metadata.origin.position.y = ox, oy
        data = bytearray(10000)
        for x, y in self.obstacles:
            data[int((y - oy) / 0.05) * 100 + int((x - ox) / 0.05)] = 254
        msg.data = bytes(data)
        self._costmap.publish(msg)

    def dock(self, x=0.0, y=0.0, yaw=0.0, **more):
        return self.ask(self.dock_cli, DockingTrigger.Request(
            offset_x=float(x), offset_y=float(y), offset_yaw=float(yaw), **more))

    def cancel(self):
        return self.ask(self.cancel_cli, Trigger.Request())

    def ask(self, client, request):
        assert client.wait_for_service(10)
        future = client.call_async(request)
        assert until(future.done)
        return future.result()

    def now(self):
        return self.docking[-1] if self.docking else DockingStatus()


def until(cond, timeout=20.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.02)
    return False


def spin(executor):
    try:
        executor.spin()
    except (ExternalShutdownException, RCLError):
        pass


@contextmanager
def docking(*params):
    rclpy.init(args=['--ros-args', *(a for p in params for a in ('-p', p))])
    robot, node = FakeRobot(), DockingNode()
    executors, threads = [], []
    for n in (robot, node):   # one thread each, as in separate processes
        executors.append(SingleThreadedExecutor())
        executors[-1].add_node(n)
        threads.append(threading.Thread(target=spin, args=(executors[-1],), daemon=True))
        threads[-1].start()
    try:
        assert until(lambda: node._mission is not None and node._costmap and node._status
                     and node._navigation and node._pose)
        yield robot
    finally:
        for executor, thread in zip(executors, threads):
            executor.shutdown()
            thread.join(5)
        # Gone before the next test, or their latched messages would reach it
        robot.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()


def ends(robot, status, docking_id, timeout=30.0):
    return until(lambda: (robot.now().status, robot.now().docking_id) == (status, docking_id),
                 timeout)


def test_completes_with_its_id():
    with docking() as robot:
        assert until(lambda: robot.docking)
        assert (robot.now().docking_id, robot.now().status) == (0, 'idle')
        x, y, yaw = robot.pose
        res = robot.dock(0.3, -0.2, 10)
        assert res.success and res.docking_id > 0, res.message
        assert ends(robot, 'completed', res.docking_id), robot.now()
        gx = x + 0.3 * math.cos(yaw) + 0.2 * math.sin(yaw)
        gy = y + 0.3 * math.sin(yaw) - 0.2 * math.cos(yaw)
        assert math.hypot(robot.pose[0] - gx, robot.pose[1] - gy) < 0.05
        assert abs(robot.pose[2] - yaw - math.radians(10)) < math.radians(3)
        assert abs(robot.goal.pose.position.x - gx) < 0.02 and robot.goal.header.frame_id == 'odom'
        assert robot.got['/cmd_vel_nav'] and not robot.got['/cmd_vel']
        assert robot.now().speed == 'mid' and robot.now().safety
        # Silent afterwards, so a route has the topic for itself
        time.sleep(0.8)
        count = len(robot.got['/cmd_vel_nav'])
        time.sleep(0.5)
        assert len(robot.got['/cmd_vel_nav']) == count
        again = robot.dock(0.1)
        assert again.docking_id > res.docking_id
        assert ends(robot, 'completed', again.docking_id)


def test_second_request_and_cancel():
    with docking() as robot:
        first = robot.dock(2.0)
        second = robot.dock(0.5)
        assert not second.success and 'still running' in second.message
        assert second.docking_id == 0
        assert (robot.now().status, robot.now().docking_id) == ('executing', first.docking_id)
        assert robot.cancel().success
        assert ends(robot, 'idle', first.docking_id)
        assert robot.now().message == 'cancelled'
        assert robot.got['/cmd_vel_nav'][-1] == (0.0, 0.0, 0.0)
        assert not robot.cancel().success


def test_pause_ends_it_for_good():
    with docking() as robot:
        res = robot.dock(2.0)
        assert until(lambda: robot.vel[0] > 0.1)
        robot.status.is_paused = True
        assert ends(robot, 'failed', res.docking_id)
        assert 'paused' in robot.now().message
        refused = robot.dock(0.5)
        assert not refused.success and 'paused' in refused.message
        time.sleep(0.7)
        before = list(robot.pose)
        robot.status.is_paused = False
        time.sleep(1.0)
        assert robot.pose == before


def test_route_and_mission():
    with docking() as robot:
        robot.mission(True)
        assert until(lambda: 'mission' in robot.dock(0.5).message)
        robot.mission(False)
        assert until(lambda: robot.dock(2.0).success)
        robot.navigation('navigating')
        assert until(lambda: robot.now().status == 'failed')
        assert 'navigating' in robot.now().message
        assert 'navigating' in robot.dock(0.5).message


def test_obstacle():
    with docking('obstacle_timeout:=1.5') as robot:
        robot.pose = [0.0, 0.0, 0.0]
        time.sleep(0.3)
        robot.obstacles = [(0.9, 0.0)]
        res = robot.dock(1.0)
        assert until(lambda: 'obstacle' in robot.now().message)
        assert robot.now().status == 'executing'
        assert ends(robot, 'failed', res.docking_id)
        assert 'obstacle ahead' in robot.now().message and robot.pose[0] < 0.5
        # Gone: the next one gets through
        robot.obstacles = []
        time.sleep(0.3)
        res = robot.dock(0.5)
        assert ends(robot, 'completed', res.docking_id)


def test_safety_off():
    with docking() as robot:
        robot.costmap_on = False
        time.sleep(1.8)
        assert 'costmap' in robot.dock(0.5).message
        res = robot.dock(0.5, safety=False)
        assert res.success, res.message
        assert ends(robot, 'completed', res.docking_id)
        assert robot.got['/cmd_vel'] and not robot.got['/cmd_vel_nav']
        steps = [b[0] - a[0] for a, b in zip(robot.got['/cmd_vel'], robot.got['/cmd_vel'][1:])]
        assert max(steps) < 0.02


def test_bad_request():
    with docking() as robot:
        assert 'backward' in robot.dock(-0.5).message
        assert 'not available' in robot.dock(0.5, docking_type='feature').message
        assert robot.now().status == 'idle' and robot.now().docking_id == 0
