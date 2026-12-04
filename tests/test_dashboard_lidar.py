import struct
import time
import unittest
from unittest.mock import MagicMock

import numpy as np
from PyQt5.QtWidgets import QApplication, QGraphicsView, QGroupBox, QVBoxLayout
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header

from fridgebot.sensors.dashboard_lidar_panel import DashboardLidarPanel
from fridgebot.sensors.read_cloud_xyz import read_cloud_xyz


# Check point cloud decoding and display without a physical LiDAR
class DashboardLidarTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.node = MagicMock()
        self.node.get_parameter.return_value.value = 5.0
        self.group = QGroupBox()
        self.view = QGraphicsView(self.group)
        QVBoxLayout(self.group).addWidget(self.view)
        self.panel = DashboardLidarPanel(self.node, self.view, self.group)

    def tearDown(self):
        self.group.close()
        self.group.deleteLater()
        self.app.processEvents()

    def cloud(self, points):
        return create_cloud_xyz32(Header(frame_id='velodyne'), points)

    def test_xyz_coordinates_and_heights_are_preserved(self):
        points = [(1, 0, 0), (0, 1, 0), (1, 0, 2), (0, -1, -3)]
        message = self.cloud(points)
        self.panel.receive_cloud(message)
        self.panel.update()
        np.testing.assert_allclose(self.panel.points_item.pos, points)
        self.assertEqual(self.panel.point_count, 4)
        self.assertIn('velodyne', self.group.title())
        self.assertEqual(self.node.create_subscription.call_args.args[:2],
                         (PointCloud2, '/velodyne_points'))

    def test_invalid_coordinates_removed_and_distant_points_retained(self):
        message = self.cloud([(float('nan'), 0, 0), (0, float('inf'), 0),
                              (0, 0, float('nan')), (6, 0, 0), (0, -6, 0), (1, 1, 10)])
        message.is_dense = True
        self.panel.draw_cloud(message)
        self.assertEqual(self.panel.point_count, 3)
        np.testing.assert_allclose(self.panel.points_item.pos, [(6, 0, 0), (0, -6, 0), (1, 1, 10)])

    def test_cloud_replacement_and_empty_cloud(self):
        self.panel.draw_cloud(self.cloud([(1, 0, 0)]))
        self.panel.draw_cloud(self.cloud([(2, 0, 0)]))
        np.testing.assert_allclose(self.panel.points_item.pos, [(2, 0, 0)])
        self.panel.draw_cloud(PointCloud2())
        self.assertEqual(self.panel.point_count, 0)
        self.assertEqual(self.panel.points_item.pos.shape, (0, 3))
        self.assertIn('No valid points', self.panel.message_label.text())

    def test_timeout_and_recovery(self):
        message = self.cloud([(1, 0, 0)])
        self.panel.receive_cloud(message)
        self.panel.update()
        self.panel.last_cloud_time = time.monotonic() - 3.0
        self.assertEqual(self.panel.update(), 'No LiDAR point cloud for 2 seconds')
        self.assertEqual(self.panel.points_item.pos.shape, (0, 3))
        self.panel.receive_cloud(message)
        self.panel.update()
        self.assertEqual(self.panel.point_count, 1)
        self.assertIn('1 points', self.panel.message_label.text())

    def test_missing_xyz_and_truncated_data(self):
        self.panel.draw_cloud(self.cloud([(1, 0, 0)]))
        message = self.cloud([(1, 0, 0)])
        message.fields = message.fields[:2]
        self.panel.draw_cloud(message)
        self.assertIn('Invalid LiDAR point cloud', self.panel.status)
        self.assertEqual(self.panel.points_item.pos.shape, (0, 3))
        message = self.cloud([(1, 0, 0)])
        message.data = message.data[:-1]
        with self.assertRaises(ValueError):
            read_cloud_xyz(message)

    def test_organized_cloud_with_padding_extra_fields_and_byte_order(self):
        expected = np.array([(1, 2, 3), (4, 5, 6), (7, 8, 9), (-1, -2, -3)])
        for big_endian in (False, True):
            message = PointCloud2(height=2, width=2, point_step=20, row_step=48,
                                  is_bigendian=big_endian)
            message.fields = [
                PointField(name='z', offset=0, datatype=PointField.FLOAT32, count=1),
                PointField(name='x', offset=4, datatype=PointField.FLOAT32, count=1),
                PointField(name='ring', offset=8, datatype=PointField.UINT16, count=1),
                PointField(name='y', offset=12, datatype=PointField.FLOAT32, count=1),
            ]
            payload = bytearray(96)
            byte_order = '>' if big_endian else '<'
            for index, (x, y, z) in enumerate(expected):
                offset = (index // 2) * 48 + (index % 2) * 20
                struct.pack_into(byte_order + 'ffH', payload, offset, z, x, index)
                struct.pack_into(byte_order + 'f', payload, offset + 12, y)
            message.data = bytes(payload)
            original = bytes(message.data)
            np.testing.assert_allclose(read_cloud_xyz(message), expected)
            self.assertEqual(bytes(message.data), original)

    def test_large_cloud(self):
        points = np.zeros((100000, 3), dtype=np.float32)
        points[:4] = [(5, 0, 0), (-5, 0, 0), (0, 5, 0), (0, -5, 0)]
        self.panel.draw_cloud(self.cloud(points))
        self.assertEqual(self.panel.point_count, 100000)
        np.testing.assert_allclose(self.panel.points_item.pos, points)

    def test_orbit_and_reset_keep_the_point_cloud(self):
        self.panel.draw_cloud(self.cloud([(1, 2, 3)]))
        self.panel.view.orbit(20, 10)
        self.assertNotEqual(self.panel.view.opts['azimuth'], 45)
        self.panel.reset_button.click()
        self.assertEqual(self.panel.view.opts['azimuth'], 45)
        self.assertEqual(self.panel.view.opts['elevation'], 25)
        np.testing.assert_allclose(self.panel.points_item.pos, [(1, 2, 3)])

    def test_invalid_view_radius_is_rejected(self):
        for radius in (0.0, -1.0, float('nan'), float('inf')):
            self.node.get_parameter.return_value.value = radius
            with self.assertRaises(ValueError):
                DashboardLidarPanel(self.node, self.view, self.group)


if __name__ == '__main__':
    unittest.main()
