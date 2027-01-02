#!/usr/bin/env python3
"""
The Go2's front camera as a normal camera: Unitree's H.264 in, JPEG out.

    /frontvideostream                    unitree_go/Go2FrontVideoData, read raw (see stream.parse)
    /front_cam/compressed                sensor_msgs/CompressedImage, for C2 photos, VA, Lichtblick
    http://127.0.0.1:8091/front.jpg      the newest picture, for the C2's live view

Works only while someone subscribes or asks for a picture; the first one takes up to about 2 s
(the video can only be read from a key frame on).
"""

import array
import threading
import time

from goaway_camera.live import Live, make_server
from goaway_camera.stream import Decoder, Pacer, parse, to_jpeg
import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile
from sensor_msgs.msg import CompressedImage
from unitree_go.msg import Go2FrontVideoData

CHECK_SEC = 0.25
SILENT_SEC = 5.0        # watched, but no picture for this long: say so


class GoawayCamera(Node):

    def __init__(self):
        super().__init__('goaway_camera')
        param = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        name = str(param('camera_name', 'front'))
        self._input = str(param('input_topic', '/frontvideostream'))
        topic = str(param('topic', f'/{name}_cam/compressed'))
        self._frame_id = f'{name}_cam'
        self._height = int(param('height', 720))        # or 360, all the Go2 sends
        self._fps = float(param('fps', 10.0))           # the Go2 sends about 14
        self._quality = int(param('jpeg_quality', 50))
        if self._fps <= 0 or not 1 <= self._quality <= 100:
            raise ValueError('fps must be above 0 and jpeg_quality 1 to 100')

        self._sub = None
        self._decoder = self._pacer = None
        self._last = 0.0        # when the last picture came, or watching began
        self._silent = False
        self._pub = self.create_publisher(CompressedImage, topic, 1)
        self._live = Live(name)
        self._server = make_server(self._live, int(param('http_port', 8091)))
        self.http_port = self._server.server_address[1]
        threading.Thread(target=self._server.serve_forever, daemon=True).start()
        self.create_timer(CHECK_SEC, self._check)
        self.get_logger().info(
            f'{self._input} {self._height}p -> {topic}, up to {self._fps:g} fps, '
            f'quality {self._quality}')

    def _check(self):
        """Listen to the robot's video only while someone wants it."""
        wanted = self._pub.get_subscription_count() > 0 or self._live.wanted()
        now = time.monotonic()
        if wanted and self._sub is None:
            self._decoder, self._pacer = Decoder(), Pacer(self._fps)
            self._last = now
            self._sub = self.create_subscription(
                Go2FrontVideoData, self._input, self._on_video, QoSProfile(depth=10), raw=True)
            self.get_logger().info('streaming')
        elif not wanted and self._sub is not None:
            self.destroy_subscription(self._sub)
            self._sub = None
            self._silent = False
            self.get_logger().info('nobody is watching: stopped')
        elif wanted and not self._silent and now - self._last > SILENT_SEC:
            self._silent = True
            self.get_logger().warning(f'no pictures from {self._input}')

    def _on_video(self, raw):
        try:
            height, data = parse(raw)
        except ValueError as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=10.0)
            return
        if height != self._height:
            return
        frame = self._decoder.feed(data)
        now = time.monotonic()
        if frame is None:
            return
        self._last = now
        if self._silent:
            self._silent = False
            self.get_logger().info('pictures are back')
        if not self._pacer.due(now):
            return
        jpeg = to_jpeg(frame, self._quality)
        self._live.put(jpeg)
        if self._pub.get_subscription_count() > 0:
            msg = CompressedImage()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self._frame_id
            msg.format = 'jpeg'
            msg.data = array.array('B', jpeg)       # bytes would be checked one by one
            self._pub.publish(msg)

    def shutdown(self):
        self._server.shutdown()
        self._server.server_close()


def main():
    rclpy.init()
    node = GoawayCamera()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RCLError:
        if rclpy.ok():      # else stopped in the middle of a picture
            raise
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
