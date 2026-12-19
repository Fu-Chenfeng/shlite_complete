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
SHAFT_CLEARANCE_DIAMETER = 6.5
HEAD_ENTRY_DIAMETER = 12.2
HEAD_DIAMETER = 10.0
SQUARE_NUT_WIDTH = 10.0
SQUARE_NUT_CHANNEL_WIDTH = 10.8
NUT_THICKNESS = 4.5
CABLE_SLOT_WIDTH = 50.0
CABLE_SLOT_HEIGHT = 40.0
CABLE_BRIDGE_HEIGHT = 8.0
CABLE_BRIDGE_LEG_WIDTH = 8.0

def prism(profile, lo, hi):
    return profile.extrude(hi - lo).translate([0, 0, lo])


def cylinder_y(x, z, lo, hi, radius, sides=64):
    # Rotate the cylinder's local +Z to world +Y without reflection.
    return m.Manifold.cylinder(hi-lo, radius, circular_segments=sides).rotate(
        [-90, 0, 0]).translate([x, lo, z])


def square_y(x, z, lo, hi, width):
    return m.Manifold.cube([width, hi-lo, width]).translate(
        [x-width/2, lo, z-width/2])


def cable_relief(width, height):
    """Plain rectangular, open-bottom slot in the thin +Y half.

    The collar starts at Z=6. The slot is open to -Z, so cables can enter
    without disconnecting them. No auxiliary circular corner cutouts.
    """
    if not (0 < width <= 60 and 0 < height <= 60):
        raise ValueError('Cable opening exceeds the supported collar envelope')
    top = 6+height
    profile = m.CrossSection.square([width, top+20]).translate([-width/2, -20])
    # Profile XY is physical XZ; sweep through the entire +Y collar wall.
    return profile.extrude(40).rotate([90, 0, 0]).translate([0, 80, 0])


def triangles(solid):
    assert solid.status() == m.Error.NoError, solid.status()
    mesh = solid.to_mesh()
    return np.asarray(mesh.vert_properties)[:, :3][np.asarray(mesh.tri_verts)]


def generate(shaft_hole_diameter_mm=SHAFT_CLEARANCE_DIAMETER,
             head_entry_diameter_mm=HEAD_ENTRY_DIAMETER,
             nut_channel_width_mm=SQUARE_NUT_CHANNEL_WIDTH,
             nut_thickness_mm=NUT_THICKNESS, cable_slot_width_mm=CABLE_SLOT_WIDTH,
             cable_slot_height_mm=CABLE_SLOT_HEIGHT):
    if head_entry_diameter_mm < 12:
        raise ValueError('The measured 10 mm head requires at least a 12 mm entry')
    if nut_channel_width_mm <= SQUARE_NUT_WIDTH:
        raise ValueError('Square nut insertion channel needs fitting clearance')
    # Nut bears at Y=-2.6. M5x12 ends at Y=-7.4: at most 4.8 mm
    # of nut engagement is available without changing the clamping webs.
    if not 0 < nut_thickness_mm <= 4.8:
        raise ValueError('Nut thickness requires revisiting the M5x12 grip stack')
    if (cable_slot_width_mm is None) != (cable_slot_height_mm is None):
        raise ValueError('Specify both cable slot dimensions, or neither')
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
    if cable_slot_width_mm is not None:
        bridge_top = 6+cable_slot_height_mm+CABLE_BRIDGE_HEIGHT
        if bridge_top > 31:
            # The 40 mm cable clearance is taller than the original band.
            # Raise only the central rear strap, preserving the radial wall,
            # collar width, screw centres and mating surface.
            span = cable_slot_width_mm+2*CABLE_BRIDGE_LEG_WIDTH
            bridge_region = m.Manifold.cube([span, 60, bridge_top-6]).translate([-span/2, 40, 6])
            back += prism(back_outer-inner, 6, bridge_top) ^ bridge_region
        back -= cable_relief(cable_slot_width_mm, cable_slot_height_mm)
    hardware = m.Manifold()
    for x in [-AXIS_X, AXIS_X]:
        bore = cylinder_y(x, HOLE_Z, -100, 100, shaft_hole_diameter_mm/2)
        # Four mm under the head; two mm behind the captive nut. The long
        # access channels let a driver/nut enter while the actual screw is 12 mm.
        front = front-bore-square_y(x, HOLE_Z, -100, -2.6, nut_channel_width_mm)
        back = back-bore-cylinder_y(x, HOLE_Z, 4.6, 100, head_entry_diameter_mm/2)
        # At the existing outer width a full circular 12.2 mm counterbore
        # would leave a fragile 0.5 mm outer skin. Open that skin to the
        # outside instead; the 4 mm head-bearing web remains intact.
        lip_lo = x if x > 0 else -100
        lip_hi = 100 if x > 0 else x
        back -= m.Manifold.cube([lip_hi-lip_lo, 95.4, head_entry_diameter_mm]).translate(
            [lip_lo, 4.6, HOLE_Z-head_entry_diameter_mm/2])
        bolt = cylinder_y(x, HOLE_Z, -7.4, 4.6, 2.5)
        head = cylinder_y(x, HOLE_Z, 4.6, 9.6, HEAD_DIAMETER/2)
        # Represent the drive socket too, so the access direction is visible.
        socket = cylinder_y(x, HOLE_Z, 6.6, 10, 2/math.cos(math.pi/6), 6)
        # Printed insertion clearance does not resize the modeled hardware.
        nut_bore = cylinder_y(x, HOLE_Z, -100, 100, 2.75)
        nut = square_y(x, HOLE_Z, -2.6-nut_thickness_mm, -2.6, SQUARE_NUT_WIDTH)-nut_bore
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
    parser.add_argument('--nut-thickness', type=float, default=NUT_THICKNESS,
                        help='Measured square-nut thickness in mm')
    parser.add_argument('--cable-slot-width', type=float, default=CABLE_SLOT_WIDTH)
    parser.add_argument('--cable-slot-height', type=float, default=CABLE_SLOT_HEIGHT)
    args = parser.parse_args()
    args.output_directory.mkdir(parents=True, exist_ok=True)
    parts, checks = generate(nut_thickness_mm=args.nut_thickness,
                            cable_slot_width_mm=args.cable_slot_width,
                            cable_slot_height_mm=args.cable_slot_height)
    for name, tri in parts.items():
        write_stl(args.output_directory / (name+'.stl'), tri)
    (args.output_directory / 'geometry-checks.json').write_text(json.dumps(checks, indent=2))
    print(json.dumps(checks, indent=2))
