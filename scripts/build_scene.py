#!/usr/bin/env python3
from pathlib import Path
import xml.etree.ElementTree as E
import math, json
import numpy as np
p = Path(__file__).resolve().parents[1] / 'src/coastal_auv'
objects = json.loads((p / 'config/obstacles.json').read_text())
r = E.parse(p / 'worlds/coastal.sdf')
world = r.find('world')
for model in list(world.findall('model')):
    if model.attrib['name'].startswith('rock_') or model.attrib['name'] in {o['name'] for o in objects}:
        world.remove(model)

def text(parent, name, value):
    E.SubElement(parent, name).text = str(value)

def material(v, color):
    m = E.SubElement(v, 'material')
    text(m, 'ambient', color)
    text(m, 'diffuse', color)

def mesh(path, size, ice):
    (sx, sy, sz) = size
    shape = [(-0.9, -0.55), (-0.35, -1), (0.5, -0.88), (1, -0.25), (0.78, 0.65), (0.1, 1), (-0.8, 0.6)]
    rings = []
    for (z, scale) in [(-sz / 2, 0.8), (sz / 2 - 0.32, 1), (sz / 2, 0.65)] if ice else [(-sz / 2, 1), (sz / 2 * 0.35, 0.8), (sz / 2, 0.4)]:
        rings.append([(x * sx / 2 * scale, y * sy / 2 * scale, z) for (x, y) in shape])
    tris = []
    n = len(shape)
    for (ring, reverse) in [(rings[0], True), (rings[-1], False)]:
        for i in range(1, n - 1):
            tris.append((ring[0], ring[i + 1], ring[i]) if reverse else (ring[0], ring[i], ring[i + 1]))
    for (a, b) in zip(rings, rings[1:]):
        for i in range(n):
            j = (i + 1) % n
            tris.extend([(a[i], a[j], b[j]), (a[i], b[j], b[i])])
    lines = ['solid obstacle']
    for tri in tris:
        normal = np.cross(np.subtract(tri[1],tri[0]),np.subtract(tri[2],tri[0]))
        normal /= np.linalg.norm(normal)
        lines += ['facet normal '+' '.join(map(str,normal)), 'outer loop'] + ['vertex ' + ' '.join(map(str, v)) for v in tri] + ['endloop', 'endfacet']
    lines += ['endsolid obstacle']
    path.write_text('\n'.join(lines))
for o in objects:
    model = E.SubElement(world, 'model', name=o['name'])
    text(model, 'static', 'true')
    text(model, 'pose', f"{o['x']} {o['y']} {o['z']} 0 0 0")
    link = E.SubElement(model, 'link', name='link')
    col = E.SubElement(link, 'collision', name='envelope')
    g = E.SubElement(col, 'geometry')
    if o['kind'] == 'cylinder':
        c = E.SubElement(g, 'cylinder')
        text(c, 'radius', o['radius'])
        text(c, 'length', o['height'])
        if o.get('horizontal'):
            text(col, 'pose', '0 0 0 0 1.57079632679 0')
    else:
        text(E.SubElement(g, 'box'), 'size', ' '.join(map(str, o['size'])))
    v = E.SubElement(link, 'visual', name='visual')
    material(v, o['color'])
    if o.get('ice') or o.get('irregular'):
        mesh(p / 'models' / (o['name'] + '.stl'), o['size'], o.get('ice', False))
        text(E.SubElement(E.SubElement(v, 'geometry'), 'mesh'), 'uri', '../models/' + o['name'] + '.stl')
    elif o.get('net'):
        link.remove(v)
        (sx, sy, sz) = o['size']
        for i in range(7):
            v = E.SubElement(link, 'visual', name='strand_' + str(i))
            text(v, 'pose', f'0 {(i / 6 - 0.5) * sy} 0 0 0 0')
            text(E.SubElement(E.SubElement(v, 'geometry'), 'box'), 'size', f'{max(0.07, sx * 0.1)} .07 {sz}')
            material(v, o['color'])
        for i in range(8):
            v = E.SubElement(link, 'visual', name='cross_' + str(i))
            text(v, 'pose', f'0 0 {(i / 7 - 0.5) * sz} 0 0 0')
            text(E.SubElement(E.SubElement(v, 'geometry'), 'box'), 'size', f'{sx} {sy} .045')
            material(v, o['color'])
    else:
        v.append(E.fromstring(E.tostring(g)))
        if o.get('horizontal'):
            text(v, 'pose', '0 0 0 0 1.57079632679 0')
for model in world.findall('model'):
    if model.attrib['name'].startswith(('ice_', 'reef_')):
        collision = model.find('./link/collision')
        collision.remove(collision.find('geometry'))
        collision.append(E.fromstring(E.tostring(model.find('./link/visual/geometry'))))
r.write(p / 'worlds/coastal.sdf', encoding='unicode')
