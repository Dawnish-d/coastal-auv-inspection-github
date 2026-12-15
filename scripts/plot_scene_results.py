#!/usr/bin/env python3
"""Export measured routes, final-depth points and camera comparisons."""
import argparse
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
workspace = Path(__file__).resolve().parents[1]
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--archive', action='store_true', help='Plot the included reference run.')
args = parser.parse_args()
output = workspace/'results'/('archive_plots' if args.archive else 'v2_scene')
source = workspace/'docs/data' if args.archive else output
prefix = 'v2_scene_' if args.archive else ''
cases = json.loads((source/(prefix+'acceptance.json')).read_text())
output.mkdir(parents=True, exist_ok=True)
end_time = next(row['status']['sim_time'] for row in cases if row['case'] == 'return_home')
trace = np.genfromtxt(source/'trajectory.csv', delimiter=',', names=True, dtype=None, encoding='utf8')
trace = trace[trace['sim_time'] <= end_time]
figure, axes = plt.subplots(1, 2, figsize=(13, 6))
for obstacle in json.loads((workspace/'src/coastal_auv/config/obstacles.json').read_text()):
    if obstacle['kind'] == 'cylinder':
        size = [obstacle['height'], 2*obstacle['radius']] if obstacle.get('horizontal') else [2*obstacle['radius']]*2
    else:
        size = obstacle['size'][:2]
    ice = obstacle.get('ice', False)
    axes[0].add_patch(Rectangle((obstacle['x']-size[0]/2, obstacle['y']-size[1]/2), *size, facecolor='lightblue' if ice else 'gray', alpha=.5, edgecolor='navy' if ice else 'black', linestyle='--' if ice else '-'))
planned_label = 'Planned route'
for row in cases:
    target = row['status'].get('target')
    if not row['passed'] or not row.get('plans') or row['case'].startswith('reject'):
        continue
    plans = [route for route in row['plans'] if route and np.linalg.norm(np.array(route[-1])-target[:2]) < .6]
    if plans:
        route = np.array(max(plans, key=len))
        axes[0].plot(route[:,0], route[:,1], color='goldenrod', alpha=.65, linewidth=1, label=planned_label)
        planned_label = None
axes[0].plot(trace['x'], trace['y'], color='teal', label='Actual trajectory')
for x,y,label in [(0,0,'Home'),(10,0,'Goal 1'),(10,9,'Goal 2'),(3,7,'Below ice'),(-1,8,'Depth 2.4 m')]:
    axes[0].scatter(x,y,s=25,color='black')
    axes[0].annotate(label,(x,y),xytext=(4,5),textcoords='offset points')
axes[0].set(xlim=(-5,20),ylim=(-14,14),xlabel='Map x [m]',ylabel='Map y [m]',title='Navigation with depth clearance')
axes[0].set_aspect('equal')
axes[0].grid(alpha=.2)
axes[0].legend()
axes[1].plot(trace['sim_time'], -trace['z'], label='Measured depth', color='teal')
for row in cases:
    if row['passed'] and row['status']['state']=='SUCCEEDED':
        status=row['status']
        axes[1].scatter(status['sim_time'],status['target'][2],color='black',s=20)
axes[1].set(xlabel='Simulation time [s]',ylabel='Depth, positive down [m]',title='Cruise depth and final-depth targets')
axes[1].invert_yaxis()
axes[1].grid(alpha=.2)
axes[1].legend()
figure.tight_layout()
figure.savefig(output/'routes_and_depth.png',dpi=150)
plt.close(figure)
optical_file=source/(prefix+'optical_validation.json')
if optical_file.exists():
    figure,axes=plt.subplots(2,3,figsize=(12,6))
    for axis,row in zip(axes.flat,json.loads(optical_file.read_text())):
        image = Path(row['file'])
        axis.imshow(plt.imread(image if image.is_absolute() else source/image))
        axis.set_title(f"{row['case']} | {row['centre_water_distance_m']:.2f} m")
        axis.axis('off')
    figure.tight_layout()
    figure.savefig(output/'optical_comparison.png',dpi=150)
