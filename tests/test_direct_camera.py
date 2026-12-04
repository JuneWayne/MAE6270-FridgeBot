import sys
import unittest
from unittest.mock import MagicMock, patch

import cv2
import numpy as np
from builtin_interfaces.msg import Time
from sensor_msgs.msg import CompressedImage, Image

from fridgebot.sensors import direct_camera


# Test capture settings, publication rate and JPEG output without opening a USB device
class DirectCameraTests(unittest.TestCase):
    def capture(self, transport, fail=False, use_defaults=False):
        camera = MagicMock()
        camera.isOpened.return_value = True
        camera.set.return_value = True
        node = MagicMock()
        publisher = node.create_publisher.return_value
        publisher.topic_name = '/image_raw/compressed' if transport == 'compressed' else '/image_raw'
        node.get_clock.return_value.now.return_value.to_msg.return_value = Time()
        frame = np.zeros((480, 640, 3), dtype=np.uint8)
        frame[:] = [0, 0, 255]
        clock = [0.0]
        reads = [0]

        # Each read represents one frame from a camera running at 30 FPS
        def read_frame():
            reads[0] += 1
            if reads[0] > 30:
                raise KeyboardInterrupt
            clock[0] += 1 / 30
            return (False, None) if fail else (True, frame)

        camera.read.side_effect = read_frame
        args = ['direct_camera.py', '--device', '/dev/video6', '--transport', transport,
                '--fps', '10', '--fourcc', 'YUYV']
        if use_defaults:
            args = ['direct_camera.py']
        with patch.object(sys, 'argv', args), \
                patch.object(direct_camera.rclpy, 'init'), \
                patch.object(direct_camera.rclpy, 'create_node', return_value=node), \
                patch.object(direct_camera.rclpy, 'ok', return_value=True), \
                patch.object(direct_camera.rclpy, 'try_shutdown') as shutdown, \
                patch.object(direct_camera.cv2, 'VideoCapture', return_value=camera) as opened, \
                patch.object(direct_camera.time, 'monotonic', side_effect=lambda: clock[0]):
            if fail:
                with self.assertRaises(SystemExit) as error:
                    direct_camera.main()
                self.assertEqual(error.exception.code, 1)
            else:
                direct_camera.main()
            opened.assert_called_once_with('/dev/video6', cv2.CAP_V4L2)
            shutdown.assert_called_once()
        camera.release.assert_called_once()
        node.destroy_node.assert_called_once()
        camera.set.assert_any_call(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'YUYV'))
        return node, publisher

    def test_raw_messages_and_rate_limit(self):
        node, publisher = self.capture('raw')
        self.assertEqual(node.create_publisher.call_args.args[:2], (Image, '/image_raw'))
        self.assertGreaterEqual(publisher.publish.call_count, 7)
        self.assertLessEqual(publisher.publish.call_count, 10)
        message = publisher.publish.call_args.args[0]
        self.assertEqual((message.width, message.height, message.encoding), (320, 240, 'bgr8'))

    def test_jpeg_messages_and_rate_limit(self):
        node, publisher = self.capture('compressed', use_defaults=True)
        self.assertEqual(node.create_publisher.call_args.args[:2],
                         (CompressedImage, '/image_raw/compressed'))
        self.assertLessEqual(publisher.publish.call_count, 10)
        self.assertGreaterEqual(publisher.publish.call_count, 7)
        message = publisher.publish.call_args.args[0]
        decoded = cv2.imdecode(np.frombuffer(message.data, dtype=np.uint8), cv2.IMREAD_COLOR)
        self.assertEqual(decoded.shape, (240, 320, 3))
        np.testing.assert_allclose(decoded[0, 0], [0, 0, 255], atol=3)
        self.assertLess(len(message.data), decoded.nbytes)

    def test_capture_failure_still_releases_device(self):
        node, publisher = self.capture('compressed', fail=True)
        publisher.publish.assert_not_called()
        self.assertIn('Camera frame read failed', node.get_logger.return_value.error.call_args.args[0])


if __name__ == '__main__':
    unittest.main()
