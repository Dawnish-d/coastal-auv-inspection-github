"""Feedback control and force allocation. All actuator outputs are physical thrust."""
import json
import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64, Float64MultiArray, String
from .common import ALLOCATOR, rpy, rotation, wrap


class Controller(Node):
    def __init__(self):
        super().__init__('auv_controller')
        self.odom = None
        self.received = 0.
        self.command = Twist()
        self.command_time = 0.
        self.manual_command = Twist()
        self.manual_time = 0.
        self.setpoint = [0., 0., 4., 0., 0., 0., 0.]
        self.yaw_target = 0.
        self.last_time = None
        self.attitude_integral = np.zeros(3)
        self.reference = None
        self.filtered_velocity = np.zeros(3)
        self.last_scale = 1.
        self.create_subscription(Odometry, '/odom', self.feedback, 10)
        self.create_subscription(Twist, '/cmd_vel', self.velocity, 10)
        self.create_subscription(Twist, '/auv/manual_cmd', self.manual, 10)
        self.create_subscription(Float64MultiArray, '/auv/control_target', self.target, 10)
        self.pubs = [self.create_publisher(Float64, f'/auv/thruster/t{i}', 10) for i in range(8)]
        self.status = self.create_publisher(String, '/auv/controller_status', 10)
        self.create_timer(.05, self.control)

    def feedback(self, msg):
        self.odom = msg
        self.received = time.monotonic()

    def velocity(self, msg):
        self.command = msg
        self.command_time = time.monotonic()

    def manual(self, msg):
        self.manual_command = msg
        self.manual_time = time.monotonic()

    def target(self, msg):
        if len(msg.data) == 7 and np.all(np.isfinite(msg.data)):
            old_mode = self.setpoint[6]
            self.setpoint = list(msg.data)
            if self.setpoint[6] in [1, 2] and old_mode != self.setpoint[6] and self.odom:
                self.yaw_target = rpy(self.odom.pose.pose.orientation)[2]

    def control(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.last_time is None:
            self.last_time = now
            return
        dt = now - self.last_time
        self.last_time = now
        if dt <= 0 or dt > .5:
            return
        if self.odom is None or time.monotonic() - self.received > 2.:
            for pub in self.pubs:
                pub.publish(Float64(data=0.))
            return
        pose = self.odom.pose.pose
        twist = self.odom.twist.twist
        rot = rotation(pose.orientation)
        angles = rpy(pose.orientation)
        xyz = np.array([pose.position.x, pose.position.y, pose.position.z])
        body_velocity = np.array([twist.linear.x, twist.linear.y, twist.linear.z])
        # OdometryPublisher expresses twist in the child frame.
        world_velocity = rot @ body_velocity
        omega = np.array([twist.angular.x, twist.angular.y, twist.angular.z])
        x, y, depth, roll, pitch, yaw, mode = self.setpoint
        if self.reference is None:
            self.reference = np.array([-xyz[2], *angles])
        requested = np.array([depth, roll, pitch, yaw])
        delta = requested - self.reference
        delta[3] = wrap(delta[3])
        self.reference += np.clip(delta, -np.array([.18,.035,.035,.3])*dt, np.array([.18,.035,.035,.3])*dt)
        self.reference[3] = wrap(self.reference[3])
        depth, roll, pitch, yaw = self.reference
        desired_yaw_rate = 0.
        command = self.manual_command if mode == 2 else self.command
        command_time = self.manual_time if mode == 2 else self.command_time
        if mode in [1, 2] and time.monotonic() - command_time < 1.5:
            requested_velocity = np.array([command.linear.x, command.linear.y, command.angular.z])
            self.filtered_velocity += np.clip(requested_velocity-self.filtered_velocity, -np.array([.12,.12,.2])*dt, np.array([.12,.12,.2])*dt)
            desired_yaw_rate = float(np.clip(self.filtered_velocity[2], -.3, .3))
            desired_velocity = np.r_[self.filtered_velocity[:2], 0.]
            desired_velocity[:2] /= 1. + 1.5*abs(desired_yaw_rate)
            self.yaw_target = wrap(self.yaw_target + desired_yaw_rate * dt)
            self.yaw_target = wrap(angles[2] + np.clip(wrap(self.yaw_target-angles[2]), -.16, .16))
            yaw = self.yaw_target
            self.reference[3] = yaw
            horizontal_force = 85. * (desired_velocity[:2] - body_velocity[:2])
        elif mode in [1, 2]:
            # A missing velocity stream produces braking at the current heading.
            yaw = self.yaw_target
            horizontal_force = -85. * body_velocity[:2]
        else:
            self.filtered_velocity[:] = 0.
            error_body = rot.T @ (np.array([x, y, -depth]) - xyz)
            desired_velocity = np.clip(error_body[:2] * .55, -.35, .35)
            horizontal_force = 85. * (desired_velocity - body_velocity[:2])
        vertical_world = np.clip(85. * (-depth - xyz[2]) - 65. * world_velocity[2], -100., 100.)
        world_force = rot @ np.r_[horizontal_force, 0.]
        world_force[2] = vertical_world
        force = rot.T @ world_force
        attitude_error = np.array([wrap(roll - angles[0]), wrap(pitch - angles[1]), wrap(yaw - angles[2])])
        integral_gain = np.array([2.,4.,2. if mode == 0 else 0.])
        if self.last_scale <= 1.:
            self.attitude_integral = np.clip(self.attitude_integral + attitude_error * dt * integral_gain, [-6.,-8.,-4.], [6.,8.,4.])
        if mode != 0:
            self.attitude_integral[2] *= math.exp(-dt)
        torque = self.attitude_integral + np.array([32., 65., 45.]) * attitude_error - np.array([7., 22., 22.]) * omega
        torque[2] += 22. * desired_yaw_rate
        wrench = np.r_[force, torque]
        thrust = ALLOCATOR @ wrench
        scale = max(1., np.max(np.abs(thrust)) / 45.)
        self.last_scale = scale
        thrust /= scale
        for pub, value in zip(self.pubs, thrust):
            pub.publish(Float64(data=float(value)))
        self.status.publish(String(data=json.dumps({'xyz':xyz.tolist(), 'rpy':angles.tolist(), 'body_velocity':body_velocity.tolist(), 'target':self.setpoint, 'reference':self.reference.tolist(), 'filtered_velocity':self.filtered_velocity.tolist(), 'thrust':thrust.tolist(), 'saturated':scale > 1.})))


def main():
    rclpy.init()
    node = Controller()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        for pub in node.pubs:
            pub.publish(Float64(data=0.))
        node.destroy_node()
        rclpy.shutdown()
