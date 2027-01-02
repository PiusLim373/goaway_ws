"""The node against a publisher sending what the Go2 sends."""

import threading
import time
from urllib.request import urlopen

from clip import clip, message
import cv2
from goaway_camera.goaway_camera_node import GoawayCamera
import numpy as np
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from unitree_go.msg import Go2FrontVideoData

NS = '/test_goaway_camera'


class Go2(Node):
    """Sends both sizes, as the robot does, whether anyone listens or not."""

    def __init__(self):
        super().__init__('test_go2_video')
        self._pub = self.create_publisher(Go2FrontVideoData, f'{NS}/video', 1)
        self._big, self._small = clip(150), clip(150, 160, 90)
        self._i = 0
        self.create_timer(1 / 14.3, self._tick)

    def listeners(self):
        return self._pub.get_subscription_count()

    def _tick(self):
        i, self._i = self._i, (self._i + 1) % 150
        self._pub.publish(message(self._small[i], 360))
        self._pub.publish(message(self._big[i], 720))


def until(cond, timeout=15.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.05)
    return False


@pytest.fixture
def nodes():
    rclpy.init(args=['--ros-args', '-p', f'input_topic:={NS}/video', '-p',
                     f'topic:={NS}/compressed', '-p', 'http_port:=0', '-p', 'fps:=10.0'])
    made = [Go2(), GoawayCamera(), Node('test_viewer')]
    executors = []
    for n in made:
        executors.append(SingleThreadedExecutor())
        executors[-1].add_node(n)
        threading.Thread(target=executors[-1].spin, daemon=True).start()
    yield made
    for e in executors:
        e.shutdown()
    made[1].shutdown()
    for n in made:
        n.destroy_node()
    rclpy.try_shutdown()


def test_streams_only_while_subscribed(nodes):
    go2, _camera, viewer = nodes
    time.sleep(1.5)
    assert go2.listeners() == 0
    got = []
    sub = viewer.create_subscription(CompressedImage, f'{NS}/compressed',
                                     lambda m: got.append((time.monotonic(), m)),
                                     qos_profile_sensor_data)
    assert until(lambda: len(got) >= 30)
    fps = 29 / (got[29][0] - got[0][0])
    assert 8.0 < fps < 12.0
    msg = got[-1][1]
    img = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
    assert img.shape == (180, 320, 3)       # the 720 stream, not the 360 one
    assert (msg.format, msg.header.frame_id) == ('jpeg', 'front_cam')
    viewer.destroy_subscription(sub)
    assert until(lambda: go2.listeners() == 0)


def test_a_web_request_starts_it_too(nodes):
    go2, camera, _viewer = nodes
    jpeg = urlopen(f'http://127.0.0.1:{camera.http_port}/front.jpg', timeout=10).read()
    assert jpeg[:2] == b'\xff\xd8'
    assert go2.listeners() == 1
    assert until(lambda: go2.listeners() == 0)
