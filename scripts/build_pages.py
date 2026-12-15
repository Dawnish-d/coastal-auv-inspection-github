#!/usr/bin/env python3
"""Build the Pages site, including the inspection gallery, from tracked inputs."""
import csv
import json
import shutil
import subprocess
import sys
from pathlib import Path

from check_run import check, check_events

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'results/pages'
SOURCE = ROOT / 'docs/inspection'
RUN = ROOT / 'docs/data/run-20261215'
LABELS = {
    'goal_1_detour': '绕柱巡检', 'goal_2_depth_pose': '第二巡检点',
    'ice_underpass': '冰下通行', 'custom_shallow_depth': '浅水上浮',
    'return_home': '返航',
}


def build_inspection():
    output = OUT / 'inspection'
    output.mkdir(exist_ok=True, parents=True)
    report = json.loads((RUN / 'acceptance.json').read_bytes())
    events = [json.loads(line) for line in (RUN / 'mission_events.jsonl').read_bytes().splitlines()]
    check(report)
    check_events(report, events)
    successes = [event for event in events if event['state'] == 'SUCCEEDED']
    cases = [row for row in report if row['status']['state'] == 'SUCCEEDED']
    stops = []
    for event, row in zip(successes, cases):
        base = Path(event['detail'].split()[-1]).stem
        camera = json.loads((RUN / (base + '.json')).read_bytes())
        for suffix in ('_raw.png', '.png'):
            shutil.copyfile(RUN / (base + suffix), output / (base + suffix))
        stops.append(dict(name=LABELS[row['case']], file=base, goal=event['goal'][:3],
                          time=round(event['sim_time'], 3), errors=row['status']['errors'],
                          distance=camera['mean_water_range_m']))
    with (RUN / 'trajectory.csv').open(encoding='utf-8') as stream:
        track = [[round(float(row[key]), 4) for key in ('sim_time', 'x', 'y', 'z')]
                 for row in csv.DictReader(stream)]
    payload = json.dumps(dict(stops=stops, track=track), ensure_ascii=False, separators=(',', ':'))
    template = (SOURCE / 'index.html').read_text(encoding='utf-8')
    html = template.replace('<!-- RUN_DATA -->', payload.replace('<', r'\u003c'))
    (output / 'index.html').write_text(html, encoding='utf-8')
    for asset in SOURCE.iterdir():
        if asset.suffix in ('.mp4', '.png', '.js', '.css'):
            shutil.copyfile(asset, output / asset.name)


if __name__ == '__main__':
    subprocess.run([sys.executable, str(ROOT / 'scripts/export_viewer.py'),
                    '--output', str(OUT / 'index.html')], check=True)
    (OUT / '.nojekyll').touch()
    build_inspection()
    print(OUT / 'inspection/index.html')
