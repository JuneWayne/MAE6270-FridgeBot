import time
import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np
import cv2
from cv_bridge import CvBridge
from sensor_msgs.msg import CompressedImage, Image

from fridgebot.sensors.dashboard_camera_node import DashboardCameraNode


# Test camera conversion and connection messages without robot hardware
class DashboardCameraTests(unittest.TestCase):
    def setUp(self):
        self.node = SimpleNamespace(
            bridge=CvBridge(), pending_frame=None, last_frame_time=None,
            camera_error=None, received_images=0, publisher_count=0,
            last_discovery_check=None, camera_topic='/image_raw',
            count_publishers=MagicMock(return_value=1), get_logger=MagicMock(),
        )

    def test_bgr_and_mono_images_convert_to_rgb(self):
        for frame, encoding, expected in (
            (np.array([[[0, 0, 255]]], dtype=np.uint8), 'bgr8', [255, 0, 0]),
            (np.array([[123]], dtype=np.uint8), 'mono8', [123, 123, 123]),
        ):
            message = self.node.bridge.cv2_to_imgmsg(frame, encoding=encoding)
            DashboardCameraNode.receive_image(self.node, message)
            np.testing.assert_array_equal(self.node.pending_frame[0, 0], expected)
            self.assertEqual(DashboardCameraNode.camera_status(self.node), 'Camera images received')

    def test_missing_publisher_and_missing_delivery_are_distinct(self):
        self.node.count_publishers.return_value = 0
        self.assertIn('No camera publisher', DashboardCameraNode.camera_status(self.node))
        self.node.last_discovery_check = None
        self.node.count_publishers.return_value = 1
        self.assertIn('but no image received', DashboardCameraNode.camera_status(self.node))
        self.node.last_frame_time = time.monotonic() - 3
        self.assertIn('No camera image for 2 seconds', DashboardCameraNode.camera_status(self.node))

    def test_conversion_error_and_recovery(self):
        message = Image(encoding='invalid')
        DashboardCameraNode.receive_image(self.node, message)
        self.assertIn('Cannot read camera image', DashboardCameraNode.camera_status(self.node))
        self.assertIsNone(self.node.pending_frame)
        frame = np.zeros((2, 2, 3), dtype=np.uint8)
        DashboardCameraNode.receive_image(self.node, self.node.bridge.cv2_to_imgmsg(frame, 'rgb8'))
        self.assertIsNone(self.node.camera_error)
        self.assertEqual(DashboardCameraNode.camera_status(self.node), 'Camera images received')

    def test_compressed_color_image_and_corrupt_data(self):
        frame = np.zeros((240, 320, 3), dtype=np.uint8)
        frame[:] = [0, 0, 255]
        ok, encoded = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
        self.assertTrue(ok)
        message = CompressedImage(format='bgr8; jpeg compressed bgr8', data=encoded.tobytes())
        DashboardCameraNode.receive_image(self.node, message)
        np.testing.assert_allclose(self.node.pending_frame[0, 0], [255, 0, 0], atol=3)
        self.assertLess(len(message.data), frame.nbytes)
        message.data = b'invalid JPEG'
        DashboardCameraNode.receive_image(self.node, message)
        self.assertIsNone(self.node.pending_frame)
        self.assertIn('cannot be decoded', self.node.camera_error)


if __name__ == '__main__':
    unittest.main()
