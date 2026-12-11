#!/usr/bin/env python3
"""Compare matched-scene runs using recorded simulation-time feedback."""
import json, math
from pathlib import Path
import numpy as np
w = Path(__file__).resolve().parents[1]
summary = {}
for name in ['v2_baseline', 'v2_optimized']:
    directory = w / 'results' / name
    rows = [json.loads(line) for line in (directory / 'dynamics.jsonl').read_text().splitlines()]
    groups = {}
    for row in rows:
        mission = row.get('mission', {})
        if mission.get('state') != 'NAVIGATING' or not row.get('odom'):
            continue
        key = str(mission.get('target'))
        groups.setdefault(key, []).append(row)
    metrics = []
    for (target, samples) in groups.items():
        pose = np.array([r['controller']['rpy'] for r in samples])
        omega = np.array([r['odom']['omega'] for r in samples])
        times = np.array([r['odom']['stamp'] for r in samples])
        velocity = np.array([r['controller']['body_velocity'] for r in samples])
        cmd = np.array([r.get('/cmd_vel', [0.0, 0.0, 0.0]) for r in samples])
        delta = np.diff(times)
        valid = delta > 1e-05
        acceleration = np.diff(cmd, axis=0)[valid] / delta[valid, None]
        metrics.append({'target': target, 'navigation_seconds': float(times[-1] - times[0]), 'max_roll_pitch_deg': np.degrees(np.max(np.abs(pose[:, :2]), axis=0)).tolist(), 'rms_roll_pitch_deg': np.degrees(np.sqrt(np.mean(pose[:, :2] ** 2, axis=0))).tolist(), 'yaw_rate_rms_deg_s': float(np.degrees(np.sqrt(np.mean(omega[:, 2] ** 2)))), 'lateral_velocity_rms_m_s': float(np.sqrt(np.mean(velocity[:, 1] ** 2))), 'command_slew_p95': np.percentile(np.abs(acceleration), 95, axis=0).tolist() if len(acceleration) else [], 'filtered_slew_p95': np.percentile(np.abs(np.diff(np.array([r['controller'].get('filtered_velocity',[0.,0.,0.]) for r in samples]),axis=0)[valid]/delta[valid,None]),95,axis=0).tolist() if name != 'v2_baseline' and len(acceleration) else [], 'saturated_fraction': float(np.mean([r['controller']['saturated'] for r in samples]))})
    events = [json.loads(line) for line in (directory / 'mission_events.jsonl').read_text().splitlines()]
    terminal = []
    start = None
    for event in events:
        if event['state'] == 'SETTLING':
            start = event
        if event['state'] == 'SUCCEEDED' and start:
            terminal.append({'target': event['goal'], 'settling_seconds': event['sim_time'] - start['sim_time']})
            start = None
    terminal_samples = {}
    for row in rows:
        mission = row.get('mission', {})
        if mission.get('state') == 'SETTLING' and mission.get('errors'):
            terminal_samples.setdefault(str(mission['target']), []).append(row)
    for item in terminal:
        samples = terminal_samples.get(str(item['target']), [])
        if samples:
            errors = [row['mission']['errors']['xy'] for row in samples]
            target = np.array(item['target'])
            angles = np.array([row['controller']['rpy'] for row in samples])
            residual = np.arctan2(np.sin(angles-target[3:]), np.cos(angles-target[3:]))
            direction = np.sign(-residual[0])
            item['entry_xy_m'] = errors[0]
            item['peak_xy_m'] = max(errors)
            item['extra_xy_excursion_m'] = max(0., max(errors)-errors[0])
            item['attitude_overshoot_deg'] = np.degrees(np.maximum(0., np.max(residual*direction,axis=0))).tolist()
    summary[name] = {'navigation': metrics, 'terminal': terminal, 'all_tasks_passed': all((r['passed'] for r in json.loads((directory / 'acceptance.json').read_text()))) if (directory / 'acceptance.json').exists() else None}
(w / 'results/v2_comparison.json').write_text(json.dumps(summary, indent=2))
print(json.dumps(summary, indent=2))
