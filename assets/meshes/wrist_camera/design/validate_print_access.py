"""Check assembly access against the exported print solids, in millimetres."""
from pathlib import Path
import argparse
import json
import numpy as np
import manifold3d as m
from export_print_parts import read_stl, to_solid


def validate(assets):
    manifest = json.loads((assets/'printable/print-validation.json').read_text())
    info = json.loads((assets/'mount.json').read_text())
    solids = {}
    for name, part in manifest['parts'].items():
        tri = read_stl(assets/'printable'/part['file'])-np.asarray(part['translation_from_forearm_mm'])
        solids[name] = to_solid(tri)
    checks = {}
    def probe(name, shape):
        for part, solid in solids.items():
            volume = float((solid ^ shape).volume())
            assert volume < .001, (name, part, volume)
            checks[name+'_vs_'+part] = volume
    def cylinder_y(x, radius, lo, hi):
        return m.Manifold.cylinder(hi-lo, radius, circular_segments=96).rotate([-90, 0, 0]).translate([x, lo, 19.5])
    for x, side in [(-67.2, 'left'), (67.2, 'right')]:
        probe(side+'_6p48mm_shaft_passage', cylinder_y(x, 3.24, -100, 120))
        probe(side+'_square_nut_insertion', m.Manifold.cube([10., 42.4, 10.]).translate([x-5, -45., 14.5]))
        probe(side+'_10mm_head_insertion', cylinder_y(x, 5., 4.6, 120))
        probe(side+'_8mm_driver_access', cylinder_y(x, 4., 9.6, 120))
    t = np.asarray(info['forearm_from_optical_mm'])
    socket = np.array([17.5, 12.5, -10.6]) @ t[:3, :3].T+t[:3, 3]
    probe('6p78mm_camera_screw_passage', m.Manifold.cylinder(8., 3.39, circular_segments=96).translate([socket[0], socket[1], socket[2]-2]))
    probe('50x40mm_hand_cable_exit', m.Manifold.cube([50., 40., 40.]).translate([-25., 40., 6.]))
    return {'check_date': '2026-12-19', 'units': 'millimeter',
        'screw_entry': '+Y thin rear/cable half', 'nut_entry': '-Y front nut-side half',
        'camera_support_part': manifest['camera_support_print_part'],
        'camera_assembly_order': 'tighten collar screws and nuts, then attach camera using its separate 1/4-20 screw',
        'shaft_hole_nominal_diameter_mm': 6.5, 'passage_check_diameter_mm': 6.48,
        'square_nut_mm': [10, 10, 4.5], 'screw_head_diameter_mm': 10,
        'driver_diameter_checked_mm': 8, 'solid_intersections_mm3': checks}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--assets', type=Path, default=Path(__file__).resolve().parents[1])
    args = parser.parse_args()
    report = validate(args.assets)
    (args.assets/'design/assembly-access.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2))
