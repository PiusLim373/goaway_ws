"""One frame from each of the robot's cameras (C2_CAMERAS), for POI and mission photos."""

import threading
import time

from htxgrrt_robot_agent.commands import frame_file_ext
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage


class Cameras:
    """
    Subscribes only while taking a photo.

    Its own node, spun by whoever takes the photo: a subscription destroyed while another thread
    spins its node stops that thread (rclpy InvalidHandle).
    """

    def __init__(self, topics):
        """topics: {camera key: CompressedImage topic}."""
        self.topics = topics
        self._lock = threading.Lock()
        # The launch file's __node:= would give it the agent's name
        self._node = Node('robot_agent_cameras', use_global_arguments=False,
                          start_parameter_services=False)

    def close(self):
        with self._lock:
            self._node.destroy_node()

    def _grab(self, wait_sec):
        """Grab the next CompressedImage of every camera within wait_sec: {key: msg}."""
        got = {}
        with self._lock:
            subs = [self._node.create_subscription(
                CompressedImage, topic, lambda msg, k=key: got.setdefault(k, msg),
                qos_profile_sensor_data) for key, topic in self.topics.items()]
            executor = SingleThreadedExecutor()
            executor.add_node(self._node)
            end = time.monotonic() + wait_sec
            try:
                while len(got) < len(subs) and (left := end - time.monotonic()) > 0:
                    executor.spin_once(timeout_sec=left)
            except ExternalShutdownException:
                pass
            finally:
                executor.remove_node(self._node)
                executor.shutdown()
                for sub in subs:
                    self._node.destroy_subscription(sub)
        return got

    def take(self, wait_sec):
        """([(camera key, format, bytes)], what is wrong or '')."""
        if not self.topics:
            return [], 'this robot has no cameras'
        got = self._grab(wait_sec)
        frames = [(key, m.format, bytes(m.data)) for key, m in sorted(got.items()) if m.data]
        missing = sorted(set(self.topics) - {key for key, _f, _d in frames})
        return frames, f'no frame from {", ".join(missing)}' if missing else ''


def save_frames(frames, folder):
    folder.mkdir(parents=True, exist_ok=True)
    for key, fmt, data in frames:
        (folder / f'{key}.{frame_file_ext(fmt)}').write_bytes(data)


def read_frames(folder):
    """Read what save_frames wrote, or an incident picture: [(name, format, bytes)]."""
    return [(p.stem, 'png' if p.suffix == '.png' else 'jpeg', p.read_bytes())
            for p in sorted(folder.iterdir()) if p.suffix in ('.jpg', '.jpeg', '.png')]
