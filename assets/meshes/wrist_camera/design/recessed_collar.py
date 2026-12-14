"""Generate the recessed M5x12 collar concept (all dimensions in mm).

Offline only: numpy and manifold3d==3.3.2. No simulator/ROS dependency.
Usage: python recessed_collar.py OUTPUT_DIRECTORY
The output contains the two collar STL solids, fasteners and geometry checks.
This is not a strength/tolerance-qualified manufacturing release.
"""
from pathlib import Path
import argparse
import json
import math
import struct
import numpy as np
import manifold3d as m

AXIS_X = 67.2
OUTER_X = 73.8
HOLE_Z = 19.5
SHAFT_CLEARANCE_DIAMETER = 6.0
HEAD_ENTRY_DIAMETER = 9.6

def prism(profile, lo, hi):
    return profile.extrude(hi - lo).translate([0, 0, lo])


def cylinder_y(x, z, lo, hi, radius, sides=64):
    # Rotate the cylinder's local +Z to world +Y without reflection.
    return m.Manifold.cylinder(hi-lo, radius, circular_segments=sides).rotate(
        [-90, 0, 0]).translate([x, lo, z])


def triangles(solid):
    assert solid.status() == m.Error.NoError, solid.status()
    mesh = solid.to_mesh()
    return np.asarray(mesh.vert_properties)[:, :3][np.asarray(mesh.tri_verts)]


def generate(shaft_hole_diameter_mm=SHAFT_CLEARANCE_DIAMETER,
             head_entry_diameter_mm=HEAD_ENTRY_DIAMETER):
    hull = np.asarray(json.loads((Path(__file__).with_name('housing-outline.json')).read_text()))
    # Match the original sharp-offset adapter interface exactly.
    def offset(distance):
        result = []
        for k, p in enumerate(hull):
            a, b = hull[k-1], hull[(k+1) % len(hull)]
            n1, n2 = np.array([p[1]-a[1], a[0]-p[0]]), np.array([b[1]-p[1], p[0]-b[0]])
            n1 /= np.linalg.norm(n1); n2 /= np.linalg.norm(n2)
            bis = n1+n2; bis /= np.linalg.norm(bis)
            result.append(p+bis*distance/np.dot(bis, n1))
        return np.asarray(result)
    section = lambda points: m.CrossSection([points])
    inner = section(offset(.4))
    original_outer = section(offset(6.4))
    back_outer = section(offset(3.4))
    # A broad blend at each side replaces the detached-looking rectangular ear.
    # Flat around the recess, tangent cosine transition back into the ring wall.
    bosses = m.CrossSection()
    for sign in [-1, 1]:
        contour = []
        for y in np.linspace(-25, 25, 101):
            base = 59.9762 + (6.4 if y < 0 else 3.4)
            blend = 1 if abs(y) <= 12 else .5*(1+math.cos(math.pi*(abs(y)-12)/13))
            contour.append([sign*(base+(OUTER_X-base)*blend), y])
        contour += [[sign*60.0, 25], [sign*60.0, -25]]
        if sign < 0:
            contour.reverse()
        bosses = bosses + section(contour)
    front_half = m.Manifold.cube([300, 149.4, 250]).translate([-150, -150, -100])
    back_half = m.Manifold.cube([300, 149.4, 250]).translate([-150, .6, -100])
    front = (prism(original_outer-inner, -4.4, 31)
             + prism(bosses-inner, 6, 31)
             + prism(original_outer-section(offset(-4)), -4.4, -1.4)) ^ front_half
    back = prism((back_outer+bosses)-inner, 6, 31) ^ back_half
    hardware = m.Manifold()
    for x in [-AXIS_X, AXIS_X]:
        bore = cylinder_y(x, HOLE_Z, -100, 100, shaft_hole_diameter_mm/2)
        # Four mm under the head; two mm behind the captive nut. The long
        # access channels let a driver/nut enter while the actual screw is 12 mm.
        front = front-bore-cylinder_y(x, HOLE_Z, -100, -2.6, 4.15/math.cos(math.pi/6), 6)
        back = back-bore-cylinder_y(x, HOLE_Z, 4.6, 100, head_entry_diameter_mm/2)
        bolt = cylinder_y(x, HOLE_Z, -7.4, 4.6, 2.5)
        head = cylinder_y(x, HOLE_Z, 4.6, 9.6, 4.25)
        # Represent the drive socket too, so the access direction is visible.
        socket = cylinder_y(x, HOLE_Z, 6.6, 10, 2/math.cos(math.pi/6), 6)
        # Printed insertion clearance does not resize the modeled hardware.
        nut_bore = cylinder_y(x, HOLE_Z, -100, 100, 2.75)
        nut = cylinder_y(x, HOLE_Z, -6.6, -2.6, 4/math.cos(math.pi/6), 6)-nut_bore
        hardware = hardware+(bolt+head-socket)+nut
    solids = {'collar_left': front, 'collar_right': back}
    report = {}
    for name, solid in solids.items():
        assert len(solid.decompose()) == 1, (name, 'disconnected collar')
        assert (solid ^ hardware).volume() < 1e-6, (name, 'fastener interference')
        tri = triangles(solid)
        vertices, idx = np.unique(tri.reshape(-1, 3), axis=0, return_inverse=True)
        faces = idx.reshape(-1, 3)
        edges = np.sort(np.concatenate([faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]]), axis=1)
        assert np.all(np.unique(edges, axis=0, return_counts=True)[1] == 2), name
        report[name] = {'closed_edge_incidence': True, 'connected_components': 1,
            'bounds_mm': [tri.min((0, 1)).tolist(), tri.max((0, 1)).tolist()],
            'volume_mm3': solid.volume(), 'triangles': len(tri)}
    solids['M5_fasteners'] = hardware
    return {name: triangles(solid) for name, solid in solids.items()}, report


def write_stl(path, triangles_mm):
    tri = np.asarray(triangles_mm, dtype=float) * .001
    norms = np.cross(tri[:, 1]-tri[:, 0], tri[:, 2]-tri[:, 0])
    norms /= np.maximum(np.linalg.norm(norms, axis=1)[:, None], 1e-20)
    with Path(path).open('wb') as f:
        f.write(b'Recessed M5x12 collar concept; metres'.ljust(80, b'\0'))
        f.write(struct.pack('<I', len(tri)))
        for normal, points in zip(norms, tri):
            f.write(struct.pack('<12fH', *normal, *points.ravel(), 0))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output_directory', type=Path)
    args = parser.parse_args()
    args.output_directory.mkdir(parents=True, exist_ok=True)
    parts, checks = generate()
    for name, tri in parts.items():
        write_stl(args.output_directory / (name+'.stl'), tri)
    (args.output_directory / 'geometry-checks.json').write_text(json.dumps(checks, indent=2))
    print(json.dumps(checks, indent=2))
