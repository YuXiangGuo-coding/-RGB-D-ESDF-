"""Measure published ESDF slices using bounded wall-time sampling."""
import argparse
import json
from pathlib import Path
import sys
import time

import rclpy
from nvblox_msgs.msg import DistanceMapSlice
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args

from .metrics import samples, slice_stats


class Monitor(Node):
    def __init__(self, topic):
        super().__init__('esdf_monitor')
        self.create_subscription(DistanceMapSlice, topic, self.record, qos_profile_sensor_data)
        self.arrivals = []
        self.ages = []
        self.known_area = []
        self.invalid = 0
        self.last = None
        self.frames = set()

    def record(self, msg):
        try:
            stats = slice_stats(msg.data, msg.width, msg.height, msg.resolution, msg.unknown_value)
        except ValueError:
            self.invalid += 1
            return
        self.last = stats
        self.frames.add(msg.header.frame_id)
        self.arrivals.append(time.monotonic())
        self.known_area.append(stats['known_area_m2'])
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        age = (self.get_clock().now().nanoseconds - stamp) / 1e6
        if stamp > 0 and age >= 0:
            self.ages.append(age)

    def report(self):
        periods = [1000 * (b - a) for a, b in zip(self.arrivals, self.arrivals[1:])]
        return {
            'valid_slices': len(self.arrivals), 'invalid_slices': self.invalid,
            'frames': sorted(self.frames), 'last_slice': self.last,
            'known_area_m2': samples(self.known_area),
            'arrival_period_ms_wall': samples(periods),
            'header_age_ms_ros_clock': samples(self.ages),
        }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--topic', default='/nvblox_node/static_map_slice')
    parser.add_argument('--seconds', type=float, default=30.)
    parser.add_argument('--min-slices', type=int, default=2)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    if not (0 < args.seconds <= 3600) or args.min_slices < 1:
        parser.error('seconds must be in (0, 3600] and min-slices must be positive')
    rclpy.init()
    node = Monitor(args.topic)
    try:
        stop = time.monotonic() + args.seconds
        while rclpy.ok() and time.monotonic() < stop:
            rclpy.spin_once(node, timeout_sec=min(.1, max(0., stop - time.monotonic())))
        report = node.report()
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
        print(json.dumps(report, indent=2))
        return int(report['valid_slices'] < args.min_slices or report['known_area_m2']['max'] == 0)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
