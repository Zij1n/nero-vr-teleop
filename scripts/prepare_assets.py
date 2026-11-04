#!/usr/bin/env python3
"""Fetch pinned official model/renderer files and derive browser model metadata."""
import hashlib
import json
from pathlib import Path
import urllib.request
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1] / 'web'
REV = '680fa925cd00db7e2628563d2edc5540963045de'
THREE = '0.186.1'
BASE = f'https://raw.githubusercontent.com/agilexrobotics/agx_arm_urdf/{REV}'
manifest = {}


def fetch(url, dest):
    path = ROOT / dest
    path.parent.mkdir(parents=True, exist_ok=True)
    data = urllib.request.urlopen(url, timeout=60).read()
    path.write_bytes(data)
    manifest[str(dest)] = {'url': url, 'sha256': hashlib.sha256(data).hexdigest()}
    return path


for name in ('three.module.js', 'three.core.js'):
    fetch(f'https://unpkg.com/three@{THREE}/build/{name}', f'vendor/{name}')
for name, folder in [('OrbitControls', 'controls'), ('TransformControls', 'controls'), ('STLLoader', 'loaders')]:
    fetch(f'https://unpkg.com/three@{THREE}/examples/jsm/{folder}/{name}.js', f'vendor/{name}.js')
fetch(f'https://unpkg.com/three@{THREE}/LICENSE', 'assets/licenses/three-LICENSE')
fetch(f'{BASE}/LICENSE', 'assets/licenses/agx_arm_urdf-LICENSE')
files = ['nero/urdf/nero_description.urdf', 'nero/urdf/nero_with_flange_description.xacro',
         'nero/urdf/nero_with_gripper_description.xacro']
roots = [ET.parse(fetch(f'{BASE}/{f}', f'assets/nero/{Path(f).name}')).getroot() for f in files]


def vec(element, attr, default='0 0 0'):
    return [float(v) for v in (element.get(attr, default) if element is not None else default).split()]


def origin(element):
    return {'xyz': vec(element, 'xyz'), 'rpy': vec(element, 'rpy')}


links, joints = [], []
for root in roots:
    for link in root.findall('link'):
        data = {'name': link.get('name'), 'visuals': []}
        for visual in link.findall('visual'):
            # Official collision STLs use the same CAD link coordinates as visual DAEs.
            mesh = visual.find('geometry/mesh').get('filename').split('/agx_arm_urdf/')[1]
            mesh = mesh.replace('/meshes/dae/', '/meshes/').replace('.dae', '.stl')
            dest = f'assets/nero/{Path(mesh).name}'
            if dest not in manifest:
                fetch(f'{BASE}/{mesh}', dest)
            data['visuals'].append({**origin(visual.find('origin')), 'mesh': dest})
        links.append(data)
    for j in root.findall('joint'):
        data = {'name': j.get('name'), 'type': j.get('type'),
                'parent': j.find('parent').get('link'), 'child': j.find('child').get('link'),
                **origin(j.find('origin')), 'axis': vec(j.find('axis'), 'xyz', '1 0 0')}
        lim = j.find('limit')
        if lim is not None:
            data['limit'] = {k: float(v) for k, v in lim.attrib.items()}
        mimic = j.find('mimic')
        if mimic is not None:
            data['mimic'] = {'joint': mimic.get('joint'), 'multiplier': float(mimic.get('multiplier', 1)),
                             'offset': float(mimic.get('offset', 0))}
        joints.append(data)
model = {'name': 'AgileX NERO', 'revision': REV, 'links': links, 'joints': joints,
         'armJoints': [f'joint{i}' for i in range(1, 8)],
         'home': [0, 0, 0, 0, 0, 0, 0],
         'tcp': {'parent': 'gripper_base', 'xyz': [0, 0, 0.18], 'rpy': [0, 0, 0]},
         'tcpNote': 'Virtual tool center: 180 mm along gripper-base +Z; verify against actual tool before hardware use.'}
(ROOT / 'assets/nero/model.json').write_text(json.dumps(model, indent=2) + '\n')
(ROOT / 'assets/manifest.json').write_text(json.dumps({'agilexRevision': REV, 'threeVersion': THREE, 'files': manifest}, indent=2) + '\n')
print(f'Prepared {len(manifest)} pinned assets in {ROOT}')
