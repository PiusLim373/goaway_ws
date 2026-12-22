"""The agent as a real rclpy node: it must spin (no clash with rclpy's own Node fields)."""

import threading

from htxgrrt_msgs.msg import RobotMainStatus
from htxgrrt_robot_agent.commands import Command
from htxgrrt_robot_agent.robot_agent import RobotAgent
import rclpy
from rclpy.executors import MultiThreadedExecutor
from std_srvs.srv import SetBool, Trigger


def test_node_spins():
    rclpy.init(args=['--ros-args', '-p', 'c2_bypass:=true'])
    node = RobotAgent()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        for _ in range(3):
            executor.spin_once(timeout_sec=0.05)
        assert len(list(node.clients)) >= 5
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


def test_every_command_answers_after_a_failed_one():
    # Unique service names: never the running stack's
    rclpy.init(args=['--ros-args', '-p', 'c2_bypass:=true',
                     '-p', 'pause_service:=/test_agent_node/pause',
                     '-p', 'cancel_service:=/test_agent_node/cancel',
                     '-p', 'station_release_service:=/test_agent_node/release'])
    node = RobotAgent()
    fake = rclpy.create_node('test_agent_node_fake')

    def paused(_req, res):
        res.success, res.message = True, 'paused'
        return res

    def nothing(_req, res):
        res.success, res.message = False, 'nothing to cancel'
        return res

    def released(_req, res):
        res.success, res.message = True, 'released from station'
        return res
    fake.create_service(SetBool, '/test_agent_node/pause', paused)
    fake.create_service(Trigger, '/test_agent_node/cancel', nothing)
    fake.create_service(Trigger, '/test_agent_node/release', released)
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    executor.add_node(fake)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    replies = []
    node._status = RobotMainStatus.C2_CONNECTED
    node._reply = lambda rid, ok, message, **_kw: replies.append((rid, ok, message))
    try:
        node._run_command(Command(kind='cancel', request_id='r1', args={}))
        node._run_command(Command(kind='pause', request_id='r2', args={'paused': True}))
        node._run_command(Command(kind='cancel', request_id='r3', args={}))
        node._run_command(Command(kind='station_release', request_id='r4', args={}))
        assert replies == [('r1', False, 'nothing to cancel'), ('r2', True, 'paused'),
                           ('r3', False, 'nothing to cancel'),
                           ('r4', True, 'released from station')]
    finally:
        executor.shutdown()
        node.shutdown()
        node.destroy_node()
        fake.destroy_node()
        rclpy.try_shutdown()
