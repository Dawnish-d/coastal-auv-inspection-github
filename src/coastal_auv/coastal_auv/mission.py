"""Inspection sequencing and combined position/depth/attitude completion."""
import json
import math
import os
import time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry, Path as RosPath
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float64MultiArray, String
from visualization_msgs.msg import Marker
from ros_gz_interfaces.msg import Contacts
from .common import safe_point, rpy, quaternion, wrap


class Mission(Node):
    def __init__(self):
        super().__init__('inspection_mission')
        self.xy_tolerance = self.declare_parameter('xy_tolerance', .25).value
        self.depth_tolerance = self.declare_parameter('depth_tolerance', .12).value
        self.attitude_tolerance = math.radians(self.declare_parameter('attitude_tolerance_deg', 3.).value)
        self.stable_seconds = self.declare_parameter('stable_seconds', 3.).value
        self.odom = None
        self.feedback_time = 0.
        self.settings = [4., 0., 0.]
        self.goal = None
        self.goal_handle = None
        self.state = 'WAITING'
        self.detail = 'Set depth and attitude, then select 2D Goal Pose in RViz'
        self.hold = [0., 0., 4., 0., 0., 0., 0.]
        self.stable_since = None
        self.stage_since = 0.
        self.cancel_requested = False
        self.request_id = ''
        self.sensor_time = 0.
        self.scan_time = 0.
        self.generation = 0
        self.collision_count = 0
        self.in_contact = False
        self.path = RosPath()
        self.path.header.frame_id = 'map'
        self.output = Path(os.environ.get('COASTAL_RESULTS', str(Path.home()/'experiment/coastal_auv_ws/results')))
        self.output.mkdir(parents=True, exist_ok=True)
        self.log = open(self.output/'mission_events.jsonl', 'a', buffering=1)
        self.trace = open(self.output/'trajectory.csv', 'a', buffering=1)
        self.trace.write('sim_time,x,y,z,roll,pitch,yaw,state\n')
        self.client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.target_pub = self.create_publisher(Float64MultiArray, '/auv/control_target', 10)
        self.slab_pub = self.create_publisher(Float64MultiArray, '/auv/depth_slab', 10)
        self.state_pub = self.create_publisher(String, '/auv/mission_status', 10)
        self.photo_pub = self.create_publisher(String, '/auv/save_photo', 10)
        self.path_pub = self.create_publisher(RosPath, '/auv/actual_path', 10)
        self.body_pub = self.create_publisher(Marker, '/auv/body_marker', 10)
        self.marker_pub = self.create_publisher(Marker, '/auv/goal_marker', 10)
        self.create_subscription(Contacts, '/auv/contacts', self.contacts, 10)
        self.create_subscription(Odometry, '/odom', self.feedback, 10)
        self.create_subscription(Float64MultiArray, '/auv/goal_settings', self.configure, 10)
        self.create_subscription(PoseStamped, '/goal_pose', self.select_goal, 10)
        self.create_subscription(String, '/auv/task_command', self.command, 10)
        self.create_subscription(String, '/auv/photo_saved', self.photo_saved, 10)
        self.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 'scan_time', time.monotonic()), qos_profile_sensor_data)
        self.create_subscription(String, '/auv/camera_metrics', lambda m: setattr(self, 'sensor_time', time.monotonic()), 10)
        self.create_timer(.1, self.tick)
        self.create_timer(.5, self.record)

    def contacts(self, msg):
        contact = bool(msg.contacts)
        if contact and not self.in_contact:
            self.collision_count += 1
        self.in_contact = contact

    def sim_time(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def feedback(self, msg):
        initial = self.odom is None
        self.odom = msg
        if initial:
            self.capture_hold()
        self.feedback_time = time.monotonic()

    def configure(self, msg):
        if len(msg.data) == 3 and np.all(np.isfinite(msg.data)):
            self.settings = list(msg.data)

    def change(self, state, detail):
        self.state, self.detail = state, detail
        self.stage_since = self.sim_time()
        self.stable_since = None
        event = {'sim_time':self.stage_since,'state':state,'detail':detail,'goal':self.goal}
        self.log.write(json.dumps(event)+'\n')
        self.get_logger().info(state+' '+detail)

    def select_goal(self, msg):
        if msg.header.frame_id != 'map':
            self.change('REJECTED', 'Goal must use map frame')
            return
        if self.state in ['DEPTH', 'NAVIGATING', 'SETTLING', 'PHOTOGRAPH']:
            self.detail = 'Mission active. Cancel before selecting another target.'
            return
        depth, roll_deg, pitch_deg = self.settings
        yaw = float(rpy(msg.pose.orientation)[2])
        x, y = msg.pose.position.x, msg.pose.position.y
        roll, pitch = math.radians(roll_deg), math.radians(pitch_deg)
        if not np.all(np.isfinite([x, y, depth, roll, pitch, yaw])) or not safe_point(x, y, depth, roll, pitch):
            self.change('REJECTED', 'Target outside depth/attitude limits or insufficient obstacle/seabed clearance')
            return
        if self.odom is None:
            self.change('REJECTED', 'Waiting for position feedback')
            return
        current_depth = -self.odom.pose.pose.position.z
        transit_depth = max(4., depth, current_depth)
        position = self.odom.pose.pose.position
        if not safe_point(position.x, position.y, transit_depth) or not safe_point(x, y, transit_depth):
            self.change('REJECTED', 'No safe transition at selected travel depth')
            return
        if not all(safe_point(position.x, position.y, float(d)) for d in np.linspace(current_depth, transit_depth, 12)):
            self.change('REJECTED', 'Initial depth transition crosses an obstacle')
            return
        # Check the whole vertical terminal segment, including suspended obstacles.
        if not all(safe_point(x, y, float(d), roll, pitch) for d in np.linspace(depth, transit_depth, 12)):
            self.change('REJECTED', 'Terminal depth transition crosses an obstacle')
            return
        self.generation += 1
        self.goal = [float(x), float(y), float(depth), roll, pitch, yaw]
        self.cancel_requested = False
        self.slab_pub.publish(Float64MultiArray(data=[float(transit_depth),float(transit_depth)]))
        self.hold = [position.x, position.y, float(transit_depth), 0., 0., float(rpy(self.odom.pose.pose.orientation)[2]), 0.]
        self.change('DEPTH', 'Holding position and selecting safe travel depth')

    def command(self, msg):
        if msg.data in ['cancel', 'hold']:
            self.generation += 1
            self.cancel_requested = True
            if self.goal_handle:
                self.goal_handle.cancel_goal_async()
            self.capture_hold()
            self.change('CANCELED', 'Position, depth and attitude hold requested')
        elif msg.data == 'manual':
            self.generation += 1
            self.cancel_requested = True
            if self.goal_handle:
                self.goal_handle.cancel_goal_async()
            self.capture_hold()
            self.hold[6] = 2.
            self.change('MANUAL', 'Exclusive manual velocity mode')
        elif msg.data == 'home':
            goal = PoseStamped()
            goal.header.frame_id = 'map'
            goal.pose.orientation.w = 1.
            old_settings = self.settings
            self.settings = [4., 0., 0.]
            self.select_goal(goal)
            self.settings = old_settings

    def capture_hold(self):
        if self.odom:
            p = self.odom.pose.pose.position
            angles = rpy(self.odom.pose.pose.orientation)
            self.hold = [p.x, p.y, -p.z, *angles.tolist(), 0.]

    def begin_navigation(self):
        if not self.client.server_is_ready():
            self.detail = 'Waiting for Nav2 action server'
            return
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = self.goal[:2]
        q = quaternion(0., 0., self.goal[5])
        goal.pose.pose.orientation.x, goal.pose.pose.orientation.y, goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = q
        self.hold[6] = 1.
        self.change('NAVIGATING', 'Nav2 horizontal planning and tracking')
        generation = self.generation
        self.client.send_goal_async(goal).add_done_callback(lambda future: self.accepted(future, generation))

    def accepted(self, future, generation):
        try:
            handle = future.result()
            if generation != self.generation:
                if handle.accepted:
                    handle.cancel_goal_async()
                return
            self.goal_handle = handle
            if not self.goal_handle.accepted:
                self.fail('Nav2 rejected navigation goal')
                return
            if self.cancel_requested:
                self.goal_handle.cancel_goal_async()
            self.goal_handle.get_result_async().add_done_callback(lambda future: self.navigation_done(future, generation))
        except Exception as exc:
            self.fail(str(exc))

    def navigation_done(self, future, generation):
        if self.cancel_requested or generation != self.generation:
            return
        try:
            result = future.result()
            if result.status != 4:
                self.fail('Nav2 terminal status '+str(result.status))
                return
            self.hold = [*self.goal, 0.]
            self.change('SETTLING', 'Adjusting final depth and three-axis attitude')
        except Exception as exc:
            self.fail(str(exc))

    def fail(self, reason):
        self.generation += 1
        if self.goal_handle:
            self.goal_handle.cancel_goal_async()
        self.capture_hold()
        self.change('FAILED', reason)

    def photo_saved(self, msg):
        result = json.loads(msg.data)
        if self.state == 'PHOTOGRAPH' and result.get('request') == self.request_id:
            if result.get('success'):
                self.change('SUCCEEDED', 'Stable pose achieved, photograph '+result['file'])
            else:
                self.fail(result.get('reason', 'Photo failed'))

    def errors(self):
        if self.goal is None or self.odom is None:
            return {}
        pose = self.odom.pose.pose
        angles = rpy(pose.orientation)
        return {'xy':math.hypot(pose.position.x-self.goal[0],pose.position.y-self.goal[1]),'depth':abs(-pose.position.z-self.goal[2]),'attitude':[abs(wrap(a-b)) for a,b in zip(angles,self.goal[3:])]}

    def tick(self):
        now = self.sim_time()
        if self.odom is None:
            return
        if time.monotonic() - self.feedback_time > 2.:
            if self.state not in ['FAILED', 'WAITING']:
                self.fail('Position feedback timeout, actuator watchdog will stop thrust')
            return
        if self.state in ['DEPTH','NAVIGATING','SETTLING','PHOTOGRAPH'] and (time.monotonic()-self.scan_time > 5. or time.monotonic()-self.sensor_time > 5.):
            self.fail('Range or processed camera feedback timeout, holding current pose')
        if self.state in ['DEPTH','NAVIGATING','SETTLING','PHOTOGRAPH'] and now-self.stage_since > 300.:
            self.fail('Task stage timeout')
        if self.state == 'DEPTH' and abs(-self.odom.pose.pose.position.z-self.hold[2]) < .12 and max(abs(rpy(self.odom.pose.pose.orientation)[:2])) < math.radians(2) and np.linalg.norm([self.odom.twist.twist.linear.x,self.odom.twist.twist.linear.y,self.odom.twist.twist.linear.z]) < .08:
            self.begin_navigation()
        if self.state == 'SETTLING':
            error = self.errors()
            velocity = self.odom.twist.twist
            speed = math.sqrt(sum(v*v for v in [velocity.linear.x,velocity.linear.y,velocity.linear.z]))
            stable = error['xy'] < self.xy_tolerance and error['depth'] < self.depth_tolerance and max(error['attitude']) < self.attitude_tolerance and speed < .08
            self.stable_since = (self.stable_since or now) if stable else None
            if self.stable_since and now-self.stable_since >= self.stable_seconds:
                if time.monotonic()-self.sensor_time > 3.:
                    self.fail('Processed camera timeout')
                else:
                    self.request_id = 'inspection_'+str(time.time_ns())
                    self.change('PHOTOGRAPH', 'Saving attenuated camera photograph')
                    self.photo_pub.publish(String(data=self.request_id))
        self.target_pub.publish(Float64MultiArray(data=[float(v) for v in self.hold]))
        status = {'state':self.state,'detail':self.detail,'target':self.goal,'errors':self.errors(),'sim_time':now,'collision_count':self.collision_count}
        self.state_pub.publish(String(data=json.dumps(status)))
        if self.goal:
            marker = Marker()
            marker.header.frame_id = 'map'
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.type = Marker.ARROW
            marker.action = Marker.ADD
            marker.pose.position.x, marker.pose.position.y, depth = self.goal[:3]
            marker.pose.position.z = -depth
            q = quaternion(*self.goal[3:])
            marker.pose.orientation.x, marker.pose.orientation.y, marker.pose.orientation.z, marker.pose.orientation.w = q
            marker.scale.x, marker.scale.y, marker.scale.z = 1.8, .18, .18
            marker.color.r, marker.color.b, marker.color.a = 1., .8, 1.
            self.marker_pub.publish(marker)

    def record(self):
        if self.odom is None:
            return
        pose = self.odom.pose.pose
        marker = Marker()
        marker.header.frame_id = 'map'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.type = Marker.ARROW
        marker.pose = pose
        marker.scale.x, marker.scale.y, marker.scale.z = 1.8, .35, .35
        marker.color.r, marker.color.g, marker.color.a = 1., .8, 1.
        self.body_pub.publish(marker)
        angles = rpy(pose.orientation)
        self.trace.write(','.join(map(str,[self.sim_time(),pose.position.x,pose.position.y,pose.position.z,*angles,self.state]))+'\n')
        stamped = PoseStamped()
        stamped.header.frame_id = 'map'
        stamped.header.stamp = self.get_clock().now().to_msg()
        stamped.pose = pose
        self.path.poses.append(stamped)
        self.path.poses = self.path.poses[-10000:]
        self.path.header.stamp = stamped.header.stamp
        self.path_pub.publish(self.path)


def main():
    rclpy.init()
    node = Mission()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.log.close()
        node.trace.close()
        node.destroy_node()
        rclpy.shutdown()
