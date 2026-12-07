import math
from time import monotonic

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage


class TfDelayProbe(Node):
    def __init__(self, params, scan_rate, trial, name='tf_delay_probe'):
        super().__init__(name)
        self.edges = [(params['map_frame'], params['odom_frame']),
                      (params['odom_frame'], params['base_frame'])]
        self.stamps = {}
        self.map_size = None
        self.scan_rate = scan_rate
        self.next_scan = 0.0
        self.scan_topic = params['scan_topic']
        self.create_subscription(TFMessage, '/tf', self.record_tf, qos_profile_sensor_data)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, params.get('map_name', '/map'),
                                 self.record_map, map_qos)

        # Pass the original sensor timestamp through to the test mapper
        if scan_rate:
            self.scan_topic = f'/tf_delay_trial_{trial}/scan'
            self.relay = self.create_publisher(LaserScan, self.scan_topic, qos_profile_sensor_data)
            self.create_subscription(LaserScan, params['scan_topic'], self.forward_scan,
                                     qos_profile_sensor_data)

    def forward_scan(self, scan):
        now = monotonic()
        if now >= self.next_scan:
            self.relay.publish(scan)
            self.next_scan = now + 1 / self.scan_rate

    def record_map(self, grid):
        self.map_size = (grid.info.width, grid.info.height)

    def readiness(self, seen):
        size = 'no message' if self.map_size is None else '%d x %d' % self.map_size
        parts = [f'map: {size}']
        for (parent, child), stamps in zip(self.edges, seen):
            parts.append(f'{parent} -> {child}: {len(stamps)} distinct stamps')
        return '; '.join(parts)

    def record_tf(self, message):
        for transform in message.transforms:
            edge = (transform.header.frame_id, transform.child_frame_id)
            if edge in self.edges:
                stamp = transform.header.stamp
                self.stamps[edge] = stamp.sec * 10**9 + stamp.nanosec

    def measure(self, processes, seconds, warmup):
        deadline = monotonic() + warmup
        while monotonic() < deadline:
            for name, process in processes.items():
                if process.poll() is not None:
                    raise RuntimeError(f'{name} exited during startup')
            rclpy.spin_once(self, timeout_sec=0.05)

        # Sample by elapsed time so repeated or stalled timestamps count in the result
        ages = []
        seen = [set(), set()]
        start = monotonic()
        next_sample = start
        while monotonic() - start < seconds:
            for name, process in processes.items():
                if process.poll() is not None:
                    raise RuntimeError(f'{name} exited during measurement')
            rclpy.spin_once(self, timeout_sec=max(0.0, min(0.05, next_sample - monotonic())))
            now = monotonic()
            if now < next_sample:
                continue
            next_sample = now + 0.05
            for parent, child in self.edges:
                if (parent, child) not in self.stamps:
                    raise RuntimeError(f'Missing {parent} -> {child} after warmup')
            stamps = [self.stamps[edge] for edge in self.edges]
            clock_ns = self.get_clock().now().nanoseconds
            ages.append([(clock_ns - stamp) / 10**6 for stamp in stamps])
            for history, stamp in zip(seen, stamps):
                history.add(stamp)

        if not self.map_size or min(self.map_size) == 0 or min(map(len, seen)) < 2:
            raise RuntimeError(self.readiness(seen))
        if len(ages) < seconds * 10:
            raise RuntimeError('Probe collected fewer than 10 samples per second')

        return ages

    @staticmethod
    def summarize(ages, stamp_offset_ms):
        map_ages, odom_ages = zip(*ages)
        worst_edge = sorted(max(abs(m), abs(o)) for m, o in ages)
        scan_ages = sorted(m + stamp_offset_ms for m in map_ages)
        p95 = math.ceil(len(ages) * 0.95) - 1
        return {
            'samples': len(ages),
            'map_mean_ms': sum(map_ages) / len(ages),
            'map_max_age_ms': max(map_ages),
            'odom_mean_ms': sum(odom_ages) / len(ages),
            'odom_max_age_ms': max(odom_ages),
            'scan_age_p95_ms': scan_ages[p95],
            'input_abs_p95_ms': sorted(max(abs(m + stamp_offset_ms), abs(o))
                                       for m, o in ages)[p95],
            'tf_abs_p95_ms': worst_edge[p95],
            'tf_abs_max_ms': worst_edge[-1],
        }
