#!/usr/bin/env python3
"""Verify a completed acceptance.py --extended report without ROS."""
import argparse
import json
import math
from pathlib import Path

SUCCESS = {'goal_1_detour', 'goal_2_depth_pose', 'ice_underpass',
           'custom_shallow_depth', 'return_home'}
REJECTIONS = {'reject_shore', 'reject_unreachable_attitude', 'reject_hanging_net',
              'reject_deep_reef', 'reject_ice_ascent'}


def check(rows):
    names = [row['case'] for row in rows]
    if len(names) != 10 or set(names) != SUCCESS | REJECTIONS:
        raise ValueError('Expected each of the ten extended cases exactly once')
    maxima = [0., 0., 0.]
    for row in rows:
        name, status = row['case'], row['status']
        expected = 'SUCCEEDED' if name in SUCCESS else 'REJECTED'
        if row['passed'] is not True or status['state'] != expected or status['collision_count'] != 0:
            raise ValueError(f'{name}: unexpected outcome or collision')
        if name in SUCCESS:
            errors = status['errors']
            angles = errors['attitude']
            if len(angles) != 3 or not all(0 <= a < math.radians(3) for a in angles):
                raise ValueError(f'{name}: invalid attitude errors')
            if not (0 <= errors['xy'] < .25 and 0 <= errors['depth'] < .12):
                raise ValueError(f'{name}: invalid position or depth error')
            values = [errors['xy'], errors['depth'], math.degrees(max(angles))]
            maxima = [max(a, b) for a, b in zip(maxima, values)]
    return maxima


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('report', type=Path)
    args = parser.parse_args()
    try:
        xy, depth, angle = check(json.loads(args.report.read_text(encoding='utf-8')))
    except (OSError, KeyError, ValueError, TypeError) as exc:
        parser.error(str(exc))
    print('PASS: 5 completed, 5 rejected, 0 collisions')
    print(f'Max errors: xy {xy:.5f} m, depth {depth:.5f} m, attitude {angle:.3f} deg')
