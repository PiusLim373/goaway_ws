#!/usr/bin/env python3
"""
Video analytics (VA) for missions: turns the VA container's HTTP answers into ROS messages.

    /va_manager/set       htxgrrt_msgs/StringTrigger, {"on": true, "detect": ["intrusion", "fire"]}
    /va_manager/anomaly   std_msgs/String, {"id", "kind", "score", "at", "image": file or ""}
    /va_manager/status    std_msgs/String, latched, {"on", "detect"}

On and off are ours: off means the VA is not asked. The VA is never told, so set works without it.
A VA that does not answer is only logged, once per outage: C2 can't tell it from "nothing found".

Reads VA_URL from the environment (bootup.env).
"""

from collections import deque
import json
import os
from pathlib import Path
import tempfile
import threading
import time
import uuid

from htxgrrt_msgs.srv import StringTrigger
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile
from std_msgs.msg import String
from va_manager.va_api import VaApi
from va_manager.watcher import Watcher

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     history=HistoryPolicy.KEEP_LAST)
PICTURES_KEPT = 20      # the mission executor takes those it needs at once


class VaManager(Node):

    def __init__(self):
        super().__init__('va_manager')
        param = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        url = str(param('va_url', os.environ.get('VA_URL') or 'http://127.0.0.1:8090'))
        self._api = VaApi(url, float(param('timeout_sec', 2.0)))
        self._poll_sec = float(param('poll_sec', 2.0))
        self._watcher = Watcher(float(param('clear_sec', 10.0)))
        self._dir = Path(str(param('incident_dir',
                                   os.path.join(tempfile.gettempdir(), 'va_manager'))))
        self._pictures = deque()
        self._lock = threading.Lock()       # the watcher, and what is published about it
        self._changes = 0
        self._wake = threading.Event()
        self._closing = False
        self._down = False

        self._anomaly_pub = self.create_publisher(
            String, str(param('anomaly_topic', '/va_manager/anomaly')), 10)
        self._status_pub = self.create_publisher(
            String, str(param('status_topic', '/va_manager/status')), LATCHED)
        self.create_service(StringTrigger, str(param('set_service', '/va_manager/set')),
                            self._set_cb)
        self._publish_status()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        self.get_logger().info(f'video analytics at {url}')

    def _publish_status(self):
        w = self._watcher
        self._status_pub.publish(String(data=json.dumps({'on': w.on, 'detect': list(w.detect)})))

    def _set_cb(self, request, response):
        try:
            data = json.loads(request.data)
            on, detect = data['on'], data.get('detect', [])
            if not isinstance(on, bool) or not isinstance(detect, list) \
                    or not all(isinstance(k, str) for k in detect):
                raise ValueError('want {"on": true or false, "detect": [kinds]}')
        except (ValueError, KeyError, TypeError, AttributeError) as exc:
            response.success, response.message = False, f'bad request: {exc!r}'
            return response
        with self._lock:
            self._watcher.switch(on, detect)
            self._changes += 1
            self._publish_status()
        self._wake.set()
        response.success = True
        response.message = f'looking for {" and ".join(detect)}' if on else 'off'
        self.get_logger().info(f'video analytics: {response.message}')
        return response

    # -- asking the VA, on its own thread -------------------------------------------------

    def _run(self):
        while not self._closing:
            self._wake.wait(self._poll_sec if self._watcher.on else None)
            self._wake.clear()
            if self._watcher.on and not self._closing:
                self._poll()

    def _poll(self):
        before = self._changes
        try:
            found = self._api.poll()
        except (OSError, ValueError) as exc:
            if not self._down:
                self.get_logger().warn(f'video analytics does not answer: {exc}')
            self._down, found = True, None
        else:
            if self._down:
                self.get_logger().info('video analytics answers again')
            self._down = False
        with self._lock:
            new = self._watcher.seen(found, time.monotonic()) if before == self._changes else []
        for d in new:
            event = {'id': uuid.uuid4().hex, 'kind': d.kind, 'score': d.score,
                     'at': time.time() if d.at is None else d.at}
            event['image'] = self._picture(event['id'], d.image_url)
            with self._lock:
                if self._watcher.on and not self._closing:
                    self._anomaly_pub.publish(String(data=json.dumps(event)))
            self.get_logger().warn(f'{d.kind} detected')

    def _picture(self, name, url):
        """Save the incident's picture: its file, or '' without one."""
        if not url:
            return ''
        try:
            data = self._api.fetch_image(url)
            self._dir.mkdir(parents=True, exist_ok=True)
            path = self._dir / f'{name}{".png" if url.lower().endswith(".png") else ".jpg"}'
            path.write_bytes(data)
        except (OSError, ValueError) as exc:
            self.get_logger().error(f'no picture of the incident: {exc}')
            return ''
        self._pictures.append(path)
        while len(self._pictures) > PICTURES_KEPT:
            self._pictures.popleft().unlink(missing_ok=True)
        return str(path)

    def shutdown(self):
        self._closing = True
        self._wake.set()
        self._thread.join(5.0)


def main():
    rclpy.init()
    node = VaManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
