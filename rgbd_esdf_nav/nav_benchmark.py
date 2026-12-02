"""Execute a goal manifest with Nav2 and export per-goal results."""
import argparse
import csv
import json
import math
from pathlib import Path
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from std_msgs.msg import UInt64

from .metrics import OdometryMetrics


def wait(node, seconds, done):
    end = time.monotonic() + seconds
    while rclpy.ok() and not done() and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=min(.1, max(0., end - time.monotonic())))
    return done()


def load_goals(path):
    goals = json.loads(path.read_text(encoding='utf-8'))
    if not isinstance(goals, list) or not goals:
        raise ValueError('goal file must contain a nonempty list')
    for goal in goals:
        if not isinstance(goal, dict) or not {'x', 'y'} <= goal.keys():
            raise ValueError('each goal must supply x and y')
        for key in ('x', 'y', 'yaw'):
            if not math.isfinite(float(goal.get(key, 0))):
                raise ValueError('goal coordinates and yaw must be finite')
    return goals


class Benchmark(Node):
    def __init__(self, args):
        super().__init__('nav_benchmark')
        self.args = args
        self.client = ActionClient(self, NavigateToPose, args.action)
        self.contact_count = None
        self.trace = None
        self.latest_odom = None
        self.create_subscription(Odometry, args.odom, self.observe_odom, qos_profile_sensor_data)
        if args.contact_topic:
            self.create_subscription(UInt64, args.contact_topic, self.observe_contact, 10)

    def observe_odom(self, msg):
        p = msg.pose.pose.position
        self.latest_odom = p.x, p.y, msg.header.frame_id
        if self.trace is not None:
            self.trace.add(*self.latest_odom)

    def observe_contact(self, msg):
        self.contact_count = msg.data

    def run_goal(self, number, item):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = item.get('frame', self.args.frame)
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        x, y = float(item['x']), float(item['y'])
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        yaw = float(item.get('yaw', 0))
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)
        now = time.monotonic()
        self.trace = OdometryMetrics()
        if self.latest_odom:
            self.trace.add(*self.latest_odom)
        contacts_before = self.contact_count
        pending = self.client.send_goal_async(goal)
        terminal = True
        if not wait(self, 10, pending.done):
            status, terminal = 'acceptance_timeout', False
        elif not (handle := pending.result()).accepted:
            status = 'rejected'
        else:
            result = handle.get_result_async()
            if wait(self, self.args.timeout, result.done):
                code = result.result().status
                status = {GoalStatus.STATUS_SUCCEEDED: 'succeeded',
                          GoalStatus.STATUS_CANCELED: 'canceled',
                          GoalStatus.STATUS_ABORTED: 'aborted'}.get(code, str(code))
            else:
                cancel = handle.cancel_goal_async()
                wait(self, 5, lambda: cancel.done() or result.done())
                terminal = wait(self, 5, result.done)
                status = 'timeout' if terminal else 'timeout_unconfirmed_stop'
        row = dict(goal=number, name=item.get('name', f'goal_{number}'), x=x, y=y,
                   frame=goal.pose.header.frame_id, status=status, wall_s=time.monotonic() - now,
                   path_m=self.trace.distance if self.trace.count >= 2 else None,
                   odom_samples=self.trace.count, excluded_odom_jumps=self.trace.jumps,
                   contact_events=None if contacts_before is None or self.contact_count is None
                   else max(0, self.contact_count - contacts_before))
        self.trace = None
        return row, terminal


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--goals', type=Path, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--timeout', type=float, default=90.)
    parser.add_argument('--frame', default='map')
    parser.add_argument('--action', default='/navigate_to_pose')
    parser.add_argument('--odom', default='/odom')
    parser.add_argument('--contact-topic', default='')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    if not (0 < args.timeout <= 3600):
        parser.error('timeout must be in (0, 3600]')
    try:
        goals = load_goals(args.goals)
    except (ValueError, TypeError, OSError) as error:
        parser.error(str(error))
    rclpy.init()
    node = Benchmark(args)
    rows = []
    try:
        if not node.client.wait_for_server(timeout_sec=30.):
            node.get_logger().error('NavigateToPose action server unavailable')
            return 2
        if not wait(node, 5, lambda: node.latest_odom is not None and
                    (not args.contact_topic or node.contact_count is not None)):
            node.get_logger().error('Odometry or requested contact topic unavailable')
            return 2
        for i, goal in enumerate(goals, 1):
            row, terminal = node.run_goal(i, goal)
            rows.append(row)
            node.get_logger().info(f"Goal {i}: {row['status']}")
            if not terminal:
                break
        successes = sum(row['status'] == 'succeeded' for row in rows)
        summary = dict(planned=len(goals), attempted=len(rows), succeeded=successes,
                       success_rate=successes / len(goals), goals=rows)
        args.output_dir.mkdir(parents=True, exist_ok=True)
        (args.output_dir / 'navigation.json').write_text(
            json.dumps(summary, indent=2) + '\n', encoding='utf-8')
        with (args.output_dir / 'navigation.csv').open('w', newline='', encoding='utf-8') as out:
            writer = csv.DictWriter(out, fieldnames=rows[0].keys())
            writer.writeheader()
            writer.writerows(rows)
        return int(successes != len(goals))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
