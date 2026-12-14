#!/usr/bin/env python3
"""A stand-in camera for the mock robot: one fixed JPEG as CompressedImage, to test C2 photos."""

import base64

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage

FRAME_JPEG = base64.b64decode(
    '/9j/4AAQSkZJRgABAQAAAQABAAD/2wBDAAoHBwgHBgoICAgLCgoLDhgQDg0NDh0VFhEYIx8lJCIfIiEmKzcvJik0'
    'KSEiMEExNDk7Pj4+JS5ESUM8SDc9Pjv/2wBDAQoLCw4NDhwQEBw7KCIoOzs7Ozs7Ozs7Ozs7Ozs7Ozs7Ozs7Ozs7'
    'Ozs7Ozs7Ozs7Ozs7Ozs7Ozs7Ozs7Ozs7Ozv/wAARCAB4AKADASIAAhEBAxEB/8QAHwAAAQUBAQEBAQEAAAAAAAAA'
    'AAECAwQFBgcICQoL/8QAtRAAAgEDAwIEAwUFBAQAAAF9AQIDAAQRBRIhMUEGE1FhByJxFDKBkaEII0KxwRVS0fAk'
    'M2JyggkKFhcYGRolJicoKSo0NTY3ODk6Q0RFRkdISUpTVFVWV1hZWmNkZWZnaGlqc3R1dnd4eXqDhIWGh4iJipKT'
    'lJWWl5iZmqKjpKWmp6ipqrKztLW2t7i5usLDxMXGx8jJytLT1NXW19jZ2uHi4+Tl5ufo6erx8vP09fb3+Pn6/8QA'
    'HwEAAwEBAQEBAQEBAQAAAAAAAAECAwQFBgcICQoL/8QAtREAAgECBAQDBAcFBAQAAQJ3AAECAxEEBSExBhJBUQdh'
    'cRMiMoEIFEKRobHBCSMzUvAVYnLRChYkNOEl8RcYGRomJygpKjU2Nzg5OkNERUZHSElKU1RVVldYWVpjZGVmZ2hp'
    'anN0dXZ3eHl6goOEhYaHiImKkpOUlZaXmJmaoqOkpaanqKmqsrO0tba3uLm6wsPExcbHyMnK0tPU1dbX2Nna4uPk'
    '5ebn6Onq8vP09fb3+Pn6/9oADAMBAAIRAxEAPwDzmiiuwsbHw9Z+E7PVNUsJZ3mkaMmJ2yTubHG4DotehGPMc05q'
    'CRx9FdV/aHgf/oDXv/fZ/wDjlH9oeB/+gNe/99n/AOOU+TzRPtX/ACs5Wiuq/tDwP/0Br3/vs/8Axyj+0PA//QGv'
    'f++z/wDHKOTzQe1f8rOVorqv7Q8D/wDQGvf++z/8co/tDwP/ANAa9/77P/xyjk80HtX/ACs5Wiuq/tDwP/0Br3/v'
    's/8Axyj+0PA//QGvf++z/wDHKOTzQe1f8rOVorqv7Q8D/wDQGvf++z/8co/tDwP/ANAa9/77P/xyjk80HtX/ACs5'
    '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')


class FakeCamera(Node):

    def __init__(self):
        super().__init__('fake_camera')
        self.declare_parameter('topic', '/mock_cam/compressed')
        self.declare_parameter('rate_hz', 2.0)
        topic = str(self.get_parameter('topic').value)
        self._pub = self.create_publisher(CompressedImage, topic, 10)
        self.create_timer(1.0 / float(self.get_parameter('rate_hz').value), self._tick)
        self.get_logger().info(f'fake camera on {topic}')

    def _tick(self):
        msg = CompressedImage()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'mock_cam'
        msg.format = 'jpeg'
        msg.data = FRAME_JPEG
        self._pub.publish(msg)


def main():
    rclpy.init()
    node = FakeCamera()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
