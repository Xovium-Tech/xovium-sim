"""Compile Xovium's stock RC Cessna v1. Link and inertial poses are in FLU metres."""
import argparse
import json
import math
from pathlib import Path
import zipfile


def transpose(a):
    return list(zip(*a))


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def rotate(r, v):
    return [dot(row, v) for row in r]


def matmul(a, b):
    return [[dot(row, column) for column in transpose(b)] for row in a]


def rotation(pose):
    r, p, y = pose[3:]
    a, b, c = map(math.cos, (r, p, y))
    d, e, f = map(math.sin, (r, p, y))
    return [[b*c, c*e*d-f*a, c*e*a+f*d],
            [b*f, f*e*d+c*a, f*e*a-c*d],
            [-e, b*d, b*a]]


def transform(link, local, point=(0, 0, 0)):
    v = [x+y for x, y in zip(local, rotate(rotation(local), point))]
    return [x+y for x, y in zip(link, rotate(rotation(link), v))]


def properties(model):
    # Freeze all links at their neutral poses and apply the parallel-axis theorem.
    frd = [[1, 0, 0], [0, -1, 0], [0, 0, -1]]
    parts = []
    links = {l['name']: l for l in model['links']}
    for link in links.values():
        pose, local = link['pose'], link['inertial_pose']
        r = matmul(frd, matmul(rotation(pose), rotation(local)))
        x, y, z, xy, xz, yz = link['inertia']
        tensor = [[x, xy, xz], [xy, y, yz], [xz, yz, z]]
        parts.append((link['mass'], rotate(frd, transform(pose, local)),
                      matmul(matmul(r, tensor), transpose(r))))
    mass = sum(m for m, _, _ in parts)
    center = [sum(m*p[i] for m, p, _ in parts)/mass for i in range(3)]
    inertia = [[0.0]*3 for _ in range(3)]
    for m, p, tensor in parts:
        d = [x-y for x, y in zip(p, center)]
        for i in range(3):
            for j in range(3):
                inertia[i][j] += tensor[i][j] + m*(dot(d, d)*(i == j)-d[i]*d[j])
    wheels = []
    for name in ('LeftWheel', 'RightWheel', 'CenterWheel'):
        v = next(v for v in model['visuals'] if v['link'] == name)
        point = rotate(frd, transform(links[name]['pose'], v['pose']))
        point[2] += v['geometry']['radius']
        wheels.append([a-b for a, b in zip(point, center)])
    return mass, center, inertia, wheels


def header(model):
    mass, center, inertia, wheels = properties(model)
    def values(row):
        return ', '.join(format(n, '.16g') for n in row)
    def rows(m):
        return ', '.join('{' + values(row) + '}' for row in m)
    return f"""// Generated from {model['name']} in FRD, SI units.
#pragma once
namespace xovium::cessna {{
inline constexpr double mass = {mass:.16g};
inline constexpr double center[3] = {{{values(center)}}};
inline constexpr double inertia[3][3] = {{{rows(inertia)}}};
inline constexpr double gear[3][3] = {{{rows(wheels)}}};
}}
"""


def cylinder(g):
    n = 24
    points = [[g['radius']*math.cos(2*math.pi*i/n), g['radius']*math.sin(2*math.pi*i/n),
               side*g['length']/2] for side in (-1, 1) for i in range(n)]
    faces = []
    for i in range(n):
        j = (i+1) % n
        faces.extend([[i, j, j+n], [i, j+n, i+n]])
        if 0 < i < n-1:
            faces.extend([[0, j, i], [n, i+n, j+n]])
    return [{'vertices': points, 'faces': faces, 'color': [0.03]*3}]


def geometry(bundle, model):
    # UE centimetres relative to the link origin. The viewer applies the CG offset.
    links = {l['name']: l['pose'] for l in model['links']}
    sections = []
    for v in model['visuals']:
        g = v['geometry']
        meshes = cylinder(g) if g['type'] == 'cylinder' else json.loads(bundle.read(g['path']))
        for mesh in meshes:
            vertices = []
            for point in mesh['vertices']:
                x, y, z = transform(links[v['link']], v['pose'], [i*j for i, j in zip(point, v['scale'])])
                vertices.extend(round(n, 5) for n in (100*x, -100*y, 100*z))
            sections.append(dict(link=v['link'], rgb=mesh['color'][:3], vertices=vertices,
                                 indices=[i for face in mesh['faces'] for i in face]))
    return json.dumps(sections, separators=(',', ':'), allow_nan=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bundle', type=Path)
    parser.add_argument('--header', type=Path)
    parser.add_argument('--geometry', type=Path)
    args = parser.parse_args()
    with zipfile.ZipFile(args.bundle) as bundle:
        model = json.loads(bundle.read('project.json'))
        if (model['name'], model['version'], model['frame'], model['units']) != ('rc_cessna', 1, 'FLU', 'm'):
            parser.error('expected rc_cessna v1 in FLU metres')
        for path, produce in [(args.header, lambda: header(model)),
                              (args.geometry, lambda: geometry(bundle, model))]:
            if path:
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text(produce() + '\n')


if __name__ == '__main__':
    main()
