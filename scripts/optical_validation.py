#!/usr/bin/env python3
"""Measure registered camera attenuation at two physical viewing distances."""
import json
import math
import time
from pathlib import Path
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float64MultiArray, String


class OpticalValidation(Node):
    def __init__(self):
        super().__init__('optical_validation')
        self.status = {}
        self.saved = {}
        self.metrics = {}
        self.settings = self.create_publisher(Float64MultiArray, '/auv/goal_settings', 10)
        self.goals = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.water = self.create_publisher(Float64MultiArray, '/auv/attenuation', 10)
        self.photos = self.create_publisher(String, '/auv/save_photo', 10)
        self.create_subscription(String, '/auv/mission_status', lambda m: self.status.update(json.loads(m.data)), 10)
        self.create_subscription(String, '/auv/photo_saved', lambda m: self.saved.update(json.loads(m.data)), 10)
        self.create_subscription(String, '/auv/camera_metrics', lambda m: self.metrics.update(json.loads(m.data)), 10)
        self.results = []
        self.output = Path(__file__).resolve().parents[1] / 'results/optical_validation.json'

    def wait(self, predicate, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=.1)
            if predicate():
                return
        raise TimeoutError(str(self.status))

    def pause(self, seconds):
        end = time.monotonic() + seconds
        self.wait(lambda: time.monotonic() >= end, seconds + 2)

    def navigate(self, x):
        self.settings.publish(Float64MultiArray(data=[4., 0., 0.]))
        self.pause(1.)
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.pose.position.x = x
        goal.pose.orientation.w = 1.
        self.goals.publish(goal)
        self.wait(lambda: self.status.get('state') in ['DEPTH', 'NAVIGATING', 'SETTLING'], 10)
        self.wait(lambda: self.status.get('state') in ['SUCCEEDED', 'FAILED', 'REJECTED'], 1000)
        if self.status['state'] != 'SUCCEEDED':
            raise RuntimeError(str(self.status))

    def capture(self, label, coefficients):
        self.water.publish(Float64MultiArray(data=coefficients))
        self.wait(lambda: self.metrics.get('coefficients_m_inverse') == coefficients, 15)
        self.pause(1.)
        name = 'optical_' + label + '_' + str(time.time_ns())
        self.photos.publish(String(data=name))
        self.wait(lambda: self.saved.get('request') == name, 15)
        if not self.saved.get('success'):
            raise RuntimeError(str(self.saved))
        image_path = Path(self.saved['file'])
        rgb = cv2.cvtColor(cv2.imread(str(image_path.with_name(name + '_raw.png'))), cv2.COLOR_BGR2RGB)
        image = cv2.cvtColor(cv2.imread(str(image_path)), cv2.COLOR_BGR2RGB)
        distance = np.load(image_path.with_name(name + '_water_distance.npy'))
        # Both views point at the centre of the fixed green inspection panel.
        region = np.s_[85:95, 115:125]
        raw = rgb[region].astype(float) / 255.
        processed = image[region].astype(float) / 255.
        linear_raw = np.where(raw <= .04045, raw / 12.92, ((raw + .055) / 1.055)**2.4)
        linear_processed = np.where(processed <= .04045, processed / 12.92, ((processed + .055) / 1.055)**2.4)
        measured = linear_processed.mean(axis=(0, 1)) / np.maximum(linear_raw.mean(axis=(0, 1)), 1e-6)
        expected = np.exp(-distance[region][..., None] * np.array(coefficients)).mean(axis=(0, 1))
        result = {'case': label, 'file': str(image_path), 'coefficients_m_inverse': coefficients,
                  'centre_water_distance_m': float(distance[region].mean()),
                  'centre_raw_rgb': rgb[region].mean(axis=(0, 1)).tolist(),
                  'centre_processed_rgb': image[region].mean(axis=(0, 1)).tolist(),
                  'measured_linear_transmission': measured.tolist(), 'expected_transmission': expected.tolist(),
                  'max_transmission_error': float(np.max(np.abs(measured - expected)))}
        self.results.append(result)
        self.output.write_text(json.dumps(self.results, indent=2))
        print(json.dumps(result), flush=True)


def main():
    rclpy.init()
    node = OpticalValidation()
    try:
        node.wait(lambda: bool(node.status) and bool(node.metrics), 180)
        for label, x in [('far', 9.2), ('near', 10.7)]:
            node.navigate(x)
            for water, coefficients in [('clear', [0., 0., 0.]), ('standard', [.22, .10, .065]), ('turbid', [.45, .20, .12])]:
                node.capture(label + '_' + water, coefficients)
        node.water.publish(Float64MultiArray(data=[.45, .20, .12]))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
