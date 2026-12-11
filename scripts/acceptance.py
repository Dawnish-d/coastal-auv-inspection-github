#!/usr/bin/env python3
"""Exercise the public settings, goal and command interfaces used by the GUI."""
import json
import math
import time
import sys
from pathlib import Path
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float64MultiArray
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as NavPath
from coastal_auv.common import quaternion


class Acceptance(Node):
    def __init__(self):
        super().__init__('coastal_acceptance')
        self.settings = self.create_publisher(Float64MultiArray, '/auv/goal_settings', 10)
        self.goals = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.commands = self.create_publisher(String, '/auv/task_command', 10)
        self.latest = {}
        self.route = []
        self.camera_ready = False
        self.results = []
        self.output = Path(__file__).resolve().parents[1] / 'results/acceptance.json'
        self.create_subscription(String, '/auv/mission_status', self.status, 10)
        self.create_subscription(String, '/auv/camera_metrics', self.camera, 10)
        self.create_subscription(NavPath, '/plan', self.plan, 10)

    def status(self, msg):
        self.latest = json.loads(msg.data)

    def camera(self, msg):
        self.camera_ready = True

    def plan(self, msg):
        self.route.append([[p.pose.position.x, p.pose.position.y] for p in msg.poses])

    def wait(self, predicate, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=.1)
            if predicate():
                return
        raise TimeoutError(str(self.latest))

    def pause(self, seconds):
        end = time.monotonic() + seconds
        self.wait(lambda: time.monotonic() >= end, seconds + 2)

    def send(self, x, y, depth, roll, pitch, yaw):
        self.settings.publish(Float64MultiArray(data=[float(depth), float(roll), float(pitch)]))
        self.pause(1.)
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.pose.position.x, goal.pose.position.y = float(x), float(y)
        q = quaternion(0., 0., math.radians(yaw))
        goal.pose.orientation.x, goal.pose.orientation.y, goal.pose.orientation.z, goal.pose.orientation.w = q
        self.goals.publish(goal)

    def save(self, name, passed, start, plans=False):
        result = {'case': name, 'passed': passed, 'wall_seconds': time.monotonic() - start, 'status': dict(self.latest)}
        if plans:
            result['plans'] = list(self.route)
        self.results.append(result)
        self.output.write_text(json.dumps(self.results, indent=2))
        print(json.dumps({k: v for k, v in result.items() if k != 'plans'}), flush=True)

    def run(self):
        self.wait(lambda: self.latest.get('sim_time', 0) > 5 and self.camera_ready, 240)
        self.commands.publish(String(data='cancel'))
        self.wait(lambda: self.latest.get('state') == 'CANCELED', 15)
        rejection_cases = [('reject_shore', (-10, 0, 4, 0, 0, 0)), ('reject_unreachable_attitude', (10, 0, 4, 0, 25, 0))]
        if '--extended' in sys.argv:
            rejection_cases += [('reject_hanging_net', (15, 6, 4, 0, 0, 0)), ('reject_deep_reef', (3.5, -9, 6.5, 0, 0, 0))]
        for name, values in rejection_cases:
            start = time.monotonic()
            old_time = self.latest['sim_time']
            self.send(*values)
            self.wait(lambda: self.latest.get('state') == 'REJECTED' and self.latest['sim_time'] > old_time, 15)
            self.save(name, 'clearance' in self.latest['detail'], start)
        cases = [('goal_1_detour', (10, 0, 4.5, 8, -6, 90)), ('goal_2_depth_pose', (10, 9, 5, -7, 5, -90))]
        if '--extended' in sys.argv:
            cases += [('ice_underpass', (3, 7, 4.5, 4, -3, 180)), ('custom_shallow_depth', (-1, 8, 2.4, -4, 3, 0))]
        for name, values in cases:
            self.route.clear()
            start = time.monotonic()
            self.send(*values)
            self.wait(lambda: self.latest.get('state') in ['DEPTH', 'NAVIGATING', 'SETTLING'], 20)
            self.wait(lambda: self.latest.get('state') in ['SUCCEEDED', 'FAILED', 'REJECTED'], 1000)
            self.save(name, self.latest['state'] == 'SUCCEEDED', start, plans=True)
            if self.latest['state'] != 'SUCCEEDED':
                return
            if name == 'ice_underpass':
                old_time = self.latest['sim_time']
                start = time.monotonic()
                self.send(3, 7, 1.5, 0, 0, 0)
                self.wait(lambda: self.latest.get('state') == 'REJECTED' and self.latest['sim_time'] > old_time, 15)
                self.save('reject_ice_ascent', True, start)
        start = time.monotonic()
        self.route.clear()
        self.commands.publish(String(data='home'))
        self.wait(lambda: self.latest.get('state') in ['DEPTH', 'NAVIGATING'], 20)
        self.wait(lambda: self.latest.get('state') in ['SUCCEEDED', 'FAILED', 'REJECTED'], 1000)
        self.save('return_home', self.latest['state'] == 'SUCCEEDED', start, plans=True)


def main():
    rclpy.init()
    node = Acceptance()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
