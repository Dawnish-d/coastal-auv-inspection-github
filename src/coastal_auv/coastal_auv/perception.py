"""Registered RGBD direct-light attenuation and inspection photographs."""
import json
import math
import os
import time
from pathlib import Path
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray, String
from .common import rotation


class Perception(Node):
    def __init__(self):
        super().__init__('underwater_camera')
        self.coefficients = np.array([.45, .20, .12])
        self.depth = None
        self.odom = None
        self.last_image = None
        self.last_time = 0.
        self.output = Path(os.environ.get('COASTAL_RESULTS', str(Path.home()/'experiment/coastal_auv_ws/results')))
        self.output.mkdir(parents=True, exist_ok=True)
        self.pub = self.create_publisher(Image, '/auv/camera/attenuated', 5)
        self.saved = self.create_publisher(String, '/auv/photo_saved', 10)
        self.metrics = self.create_publisher(String, '/auv/camera_metrics', 10)
        self.create_subscription(Image, '/auv/rgbd/depth_image', self.depth_cb, qos_profile_sensor_data)
        self.create_subscription(Image, '/auv/rgbd/image', self.rgb_cb, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', lambda m: setattr(self, 'odom', m), 10)
        self.create_subscription(Float64MultiArray, '/auv/attenuation', self.water, 10)
        self.create_subscription(String, '/auv/save_photo', self.save, 10)

    def water(self, msg):
        if len(msg.data) == 3 and np.all(np.isfinite(msg.data)) and min(msg.data) >= 0:
            self.coefficients = np.array(msg.data)

    def depth_cb(self, msg):
        if msg.encoding not in ['32FC1', '16UC1']:
            return
        dtype = np.dtype('>f4' if msg.is_bigendian else '<f4') if msg.encoding == '32FC1' else np.dtype('>u2' if msg.is_bigendian else '<u2')
        depth = np.ndarray((msg.height, msg.width), dtype=dtype, buffer=bytes(msg.data), strides=(msg.step, dtype.itemsize)).astype(np.float32)
        if msg.encoding == '16UC1':
            depth *= .001
        self.depth = (msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9, depth)

    def rgb_cb(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        if self.depth is None or abs(self.depth[0] - stamp) > .25 or self.odom is None:
            return
        if msg.encoding not in ['rgb8', 'bgr8']:
            return
        rgb = np.ndarray((msg.height, msg.width, 3), dtype=np.uint8, buffer=bytes(msg.data), strides=(msg.step, 3, 1)).copy()
        if msg.encoding == 'bgr8':
            rgb = rgb[:, :, ::-1]
        depth = self.depth[1]
        if depth.shape != rgb.shape[:2]:
            return
        height, width = depth.shape
        focal = width / (2*math.tan(1.05/2))
        u, v = np.meshgrid(np.arange(width) - (width-1)/2, np.arange(height) - (height-1)/2)
        rays = np.stack([np.ones_like(u), -u/focal, -v/focal], axis=-1)
        norms = np.linalg.norm(rays, axis=-1)
        ranges = np.nan_to_num(depth, nan=30., posinf=30., neginf=0.) * norms
        rot = rotation(self.odom.pose.pose.orientation)
        vertical_ray = (rays @ rot.T)[:, :, 2] / norms
        camera_z = self.odom.pose.pose.position.z + (rot @ np.array([.95, 0., .05]))[2]
        surface_distance = np.where(vertical_ray > 1e-5, max(0., -camera_z) / np.maximum(vertical_ray, 1e-5), 1e6)
        water_range = np.minimum(ranges, surface_distance) if camera_z < 0 else np.zeros_like(ranges)
        srgb = rgb.astype(np.float32) / 255.
        linear = np.where(srgb <= .04045, srgb/12.92, ((srgb+.055)/1.055)**2.4)
        attenuated = linear * np.exp(-water_range[:, :, None]*self.coefficients)
        encoded = np.where(attenuated <= .0031308, attenuated*12.92, 1.055*np.maximum(attenuated, 0.)**(1/2.4)-.055)
        image = np.rint(np.clip(encoded*255., 0, 255)).astype(np.uint8)
        output = Image()
        output.header = msg.header
        output.height, output.width = height, width
        output.encoding = 'rgb8'
        output.step = width*3
        output.data = image.tobytes()
        self.pub.publish(output)
        metadata = {'stamp':stamp, 'coefficients_m_inverse':self.coefficients.tolist(), 'mean_water_range_m':float(np.mean(water_range)), 'mean_raw_rgb':rgb.mean(axis=(0,1)).tolist(), 'mean_processed_rgb':image.mean(axis=(0,1)).tolist(), 'camera_z':float(camera_z), 'hfov':1.05, 'width':width, 'height':height}
        self.metrics.publish(String(data=json.dumps(metadata)))
        self.last_image = (image, rgb, water_range, metadata)
        self.last_time = time.monotonic()

    def save(self, msg):
        if self.last_image is None or time.monotonic() - self.last_time > 3.:
            self.saved.publish(String(data=json.dumps({'request':msg.data, 'success':False, 'reason':'camera data timeout'})))
            return
        name = ''.join(c for c in msg.data if c.isalnum() or c in '-_')[:80] or 'inspection'
        image, rgb, distance, metadata = self.last_image
        cv2.imwrite(str(self.output/(name+'.png')), cv2.cvtColor(image, cv2.COLOR_RGB2BGR))
        cv2.imwrite(str(self.output/(name+'_raw.png')), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
        np.save(self.output/(name+'_water_distance.npy'), distance)
        (self.output/(name+'.json')).write_text(json.dumps(metadata, indent=2))
        self.saved.publish(String(data=json.dumps({'request':msg.data, 'success':True, 'file':str(self.output/(name+'.png'))})))


def main():
    rclpy.init()
    node = Perception()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
