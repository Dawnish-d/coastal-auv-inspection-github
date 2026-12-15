#!/usr/bin/env python3
"""Pack the local 3D viewer and its inputs in one HTML file, with no server."""
import argparse
import json
from html import escape
from pathlib import Path
from xml.etree import ElementTree

ROOT = Path(__file__).resolve().parents[1]
VIEW = ROOT / 'docs/model'
PACKAGE = ROOT / 'src/coastal_auv'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=ROOT / 'results/coastal-auv.html')
    output = parser.parse_args().output
    world = PACKAGE / 'worlds/coastal.sdf'
    uri = ElementTree.parse(world).findtext(".//model[@name='auv']//visual[@name='hull']/geometry/mesh/uri")
    base = '../../src/coastal_auv/'
    files = {
        base + 'worlds/coastal.sdf': world,
        base + 'worlds/' + uri: world.parent / uri,
        base + 'config/allocation.json': PACKAGE / 'config/allocation.json',
        '../data/thrust.csv': ROOT / 'docs/data/thrust.csv',
    }
    data = {key: path.read_text(encoding='utf-8') for key, path in files.items()}
    template = (VIEW / 'index.html').read_text(encoding='utf-8')
    code = (VIEW / 'viewer.js').read_text(encoding='utf-8')
    payload = json.dumps(data, ensure_ascii=False).replace('<', r'\u003c')
    credits = (ROOT / 'LICENSES/submarine-MIT.txt').read_text(encoding='utf-8')
    license_text = (ROOT / 'LICENSE').read_text(encoding='utf-8')
    notice = ('<details><summary>许可与来源</summary><pre style="white-space:pre-wrap">'
              + escape('Tethys · labgps/gazebo_ws · ros2_ws9/src/submarine\n' + credits
                       + '\nCoastal AUV\n' + license_text) + '</pre></details>')
    inline = f'<script type="application/json" id="inputs">{payload}</script>\n<script>{code}</script>'
    html = template.replace('</main>', notice + '</main>').replace('<script src="viewer.js"></script>', inline)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(html, encoding='utf-8')
    print(output)


if __name__ == '__main__':
    main()
