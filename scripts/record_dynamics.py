#!/usr/bin/env python3
"""Record synchronized controller, odometry and navigation evidence."""
import json, sys, time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, OccupancyGrid
import hashlib
rclpy.init()
node = Node('inspection_dynamics_recorder')
latest = {}
output = open(sys.argv[1], 'a', buffering=1)
for topic in ['/cmd_vel', '/cmd_vel_nav']:
    node.create_subscription(Twist, topic, lambda m, t=topic: latest.update({t: [m.linear.x, m.linear.y, m.angular.z]}), 10)
node.create_subscription(String, '/auv/mission_status', lambda m: latest.update(mission=json.loads(m.data)), 10)
node.create_subscription(Odometry, '/odom', lambda m: latest.update(odom={'stamp': m.header.stamp.sec + m.header.stamp.nanosec / 1000000000.0, 'velocity': [m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.linear.z], 'omega': [m.twist.twist.angular.x, m.twist.twist.angular.y, m.twist.twist.angular.z]}), 10)
node.create_subscription(OccupancyGrid, '/map', lambda m: latest.update(slam={'stamp': m.header.stamp.sec + m.header.stamp.nanosec / 1000000000.0, 'observed_cells': sum((v >= 0 for v in m.data)), 'digest': hashlib.sha256(bytes(((v + 1) % 256 for v in m.data))).hexdigest()}), 10)
node.create_subscription(String, '/auv/controller_status', lambda m: output.write(json.dumps({'wall': time.time(), 'controller': json.loads(m.data), **latest}) + '\n'), 10)
try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
finally:
    output.close()
    node.destroy_node()
    rclpy.try_shutdown()
