"""Shared geometry, allocation and quaternion conventions."""
import math
import json
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
import numpy as np

THRUSTERS = [
    ((0.65, 0.3, 0), (0, 0, 1)), ((0.65, -0.3, 0), (0, 0, 1)),
    ((-0.65, 0.3, 0), (0, 0, 1)), ((-0.65, -0.3, 0), (0, 0, 1)),
    ((0, 0.3, 0), (1, 0, 0)), ((0, -0.3, 0), (1, 0, 0)),
    ((0.65, 0, 0), (0, 1, 0)), ((-0.65, 0, 0), (0, 1, 0)),
]
ALLOCATION = np.column_stack([np.r_[axis, np.cross(pos, axis)] for pos, axis in THRUSTERS])
ALLOCATOR = np.linalg.pinv(ALLOCATION)
ROCKS = [(5., 0., -5., 1.5), (9., 5., -6., 2.2), (14., -8., -7., 1.5)]
BOXES = [(8., -5., -3.2, 3., 2., 2.), (13., 0., -4., .12, 2.05, 1.5)]
OBSTACLES = json.loads((Path(get_package_share_directory('coastal_auv'))/'config/obstacles.json').read_text()) if os.environ.get('COASTAL_SCENE') != 'baseline' else []
if OBSTACLES:
    ROCKS = []
    for obstacle in OBSTACLES:
        if obstacle['kind'] == 'cylinder' and not obstacle.get('horizontal'):
            obstacle['size'] = [2*obstacle['radius'],2*obstacle['radius'],obstacle['height']]
        elif obstacle['kind'] == 'cylinder':
            obstacle['size'] = [obstacle['height'],2*obstacle['radius'],2*obstacle['radius']]
        BOXES.append((obstacle['x'],obstacle['y'],obstacle['z'],*obstacle['size']))
MAP_ORIGIN = (-14., -14.)
MAP_SIZE = (170, 140)
RESOLUTION = .2


def seabed(x, y):
    base = np.interp(x, [-14, -11, -9, -6, -3, 3, 12, 20], [3, 2, 0, -2, -6, -8, -10, -9])
    waves = .35 * np.sin(np.asarray(y) * .45) * np.clip((np.asarray(x) + 8) / 6, 0, 1)
    ridge = .9 * np.exp(-((np.asarray(x) - 13) ** 2 / 5 + (np.asarray(y) - 8) ** 2 / 18))
    pit = -.9 * np.exp(-((np.asarray(x) - 2) ** 2 / 6 + (np.asarray(y) + 8) ** 2 / 10))
    return base + waves + ridge + pit


def safe_point(x, y, depth, roll=0., pitch=0., margin=1.15):
    if not (-12 + margin < x < 20 - margin and -14 + margin < y < 14 - margin):
        return False
    if not 1.2 <= depth <= 7.0 or abs(roll) > math.radians(12) or abs(pitch) > math.radians(12):
        return False
    vertical = .4 + .95 * abs(math.sin(pitch)) + .25 * abs(math.sin(roll))
    for dx, dy in [(0, 0), (margin, 0), (-margin, 0), (0, margin), (0, -margin)]:
        if seabed(x + dx, y + dy) > -depth - vertical - .35:
            return False
    for ox, oy, oz, radius in ROCKS:
        if abs(-depth - oz) < radius + vertical and math.hypot(x - ox, y - oy) < radius + margin:
            return False
    for ox, oy, oz, sx, sy, sz in BOXES:
        if abs(-depth - oz) < sz / 2 + vertical and abs(x - ox) < sx / 2 + margin and abs(y - oy) < sy / 2 + margin:
            return False
    return True


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def rpy(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y)), math.asin(np.clip(2*(w*y-z*x), -1, 1)), math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))])


def quaternion(roll, pitch, yaw):
    cr, sr = math.cos(roll/2), math.sin(roll/2)
    cp, sp = math.cos(pitch/2), math.sin(pitch/2)
    cy, sy = math.cos(yaw/2), math.sin(yaw/2)
    return [sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy, cr*cp*sy-sr*sp*cy, cr*cp*cy+sr*sp*sy]


def rotation(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
