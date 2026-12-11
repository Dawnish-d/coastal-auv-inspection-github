#!/usr/bin/env python3
"""Plot measured return-flight behavior for matched-world validation."""
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
workspace = Path(__file__).resolve().parents[1]
figure, axes = plt.subplots(4, 1, figsize=(10, 10), sharex=True)
for name, label, color in [('v2_baseline', 'Baseline', 'tab:orange'), ('v2_optimized', 'Smoothed', 'tab:blue')]:
    rows = [json.loads(line) for line in (workspace/'results'/name/'dynamics.jsonl').read_text().splitlines()]
    rows = [row for row in rows if row.get('mission', {}).get('state') == 'NAVIGATING' and row['mission'].get('target', [1,1])[:2] == [0.,0.] and row.get('odom')]
    time = np.array([row['odom']['stamp'] for row in rows])
    time -= time[0]
    angles = np.degrees(np.array([row['controller']['rpy'] for row in rows]))
    axes[0].plot(time, angles[:,0], color=color, label=label+' roll')
    axes[0].plot(time, angles[:,1], color=color, linestyle='--', label=label+' pitch')
    axes[1].plot(time, np.degrees([row['odom']['omega'][2] for row in rows]), color=color, label=label)
    axes[2].plot(time, [row['controller']['body_velocity'][1] for row in rows], color=color)
    axes[3].plot(time, [max(abs(value) for value in row['controller']['thrust']) for row in rows], color=color)
for axis, title in zip(axes, ['Roll / pitch [deg]', 'Yaw rate [deg/s]', 'Lateral velocity [m/s]', 'Largest thruster magnitude [N]']):
    axis.set_ylabel(title)
    axis.grid(alpha=.2)
axes[0].legend(ncol=2)
axes[1].legend()
axes[3].set_xlabel('Simulation seconds after return navigation begins')
figure.tight_layout()
figure.savefig(workspace/'results/v2_control_comparison.png', dpi=150)
