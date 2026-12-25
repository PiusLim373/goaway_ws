#!/usr/bin/env python3
"""
Stand-in for the video analytics container, until the real one arrives.

Listens to a camera topic, as we assume the real one does, but detects nothing: the page on its
port has the buttons (see server.py).
"""

import threading

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from va_mock.server import Incidents, make_server


class VaMock(Node):

    def __init__(self):
        super().__init__('va_mock')
        topic = str(self.declare_parameter('camera_topic', '/mock_cam/compressed').value)
        port = int(self.declare_parameter('port', 8090).value)
        self._incidents = Incidents()
        self.create_subscription(CompressedImage, topic, self._on_frame, qos_profile_sensor_data)
        self._server = make_server(self._incidents, port)
        threading.Thread(target=self._server.serve_forever, daemon=True).start()
        self.get_logger().info(f'stand-in video analytics on port {port}, camera {topic}')

    def _on_frame(self, msg):
        if msg.data and 'png' not in msg.format:
            self._incidents.frame = bytes(msg.data)

    def shutdown(self):
        self._server.shutdown()
        self._server.server_close()


def main():
    rclpy.init()
    node = VaMock()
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
