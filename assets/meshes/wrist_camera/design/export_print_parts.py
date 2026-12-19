"""Export two watertight FDM prototype parts in mm from the simulation assets.

Requires NumPy and manifold3d==3.3.2. Run with an output directory. Simulation
STLs remain in metres; exported STLs and 3MF use millimetres without scaling
the physical design. No robot or hardware commands are issued by this script.
"""
from pathlib import Path
import argparse
import hashlib
import json
import struct
import zipfile
import xml.etree.ElementTree as ET

import numpy as np
import manifold3d as m

ASSETS = Path(__file__).resolve().parents[1]
CORE = 'http://schemas.microsoft.com/3dmanufacturing/core/2015/02'
REL = 'http://schemas.openxmlformats.org/package/2006/relationships'
CONTENT = 'http://schemas.openxmlformats.org/package/2006/content-types'


def read_stl(path):
    data = Path(path).read_bytes()
    count = struct.unpack_from('<I', data, 80)[0]
    assert len(data) == 84 + 50*count, path
    dtype = np.dtype([('normal', '<f4', (3,)), ('tri', '<f4', (3, 3)), ('attr', '<u2')])
    return np.ndarray((count,), dtype=dtype, buffer=data, offset=84)['tri'].astype(float)


def indexed(tri):
    vertices, indices = np.unique(tri.reshape(-1, 3), axis=0, return_inverse=True)
    return vertices, indices.reshape(-1, 3)


def components(tri):
    vertices, faces = indexed(tri)
    parent = np.arange(len(vertices))
    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i
    for face in faces:
        a = find(face[0])
        for vertex in face[1:]:
            b = find(vertex)
            if a != b:
                parent[b] = a
    labels = np.array([find(i) for i in range(len(vertices))])
    for label in np.unique(labels):
        yield tri[labels[faces[:, 0]] == label]


def signed_volume(tri):
    return float(np.einsum('ij,ij->i', tri[:, 0], np.cross(tri[:, 1], tri[:, 2])).sum()/6)


def to_solid(tri):
    # Correct orientation per original closed component before any union.
    if signed_volume(tri) < 0:
        tri = tri[:, [0, 2, 1]]
    vertices, faces = indexed(tri)
    solid = m.Manifold(m.Mesh(vertices.astype(np.float32), faces.astype(np.uint32)))
    assert solid.status() == m.Error.NoError, solid.status()
    assert solid.volume() > 0
    return solid


def triangles(solid):
    mesh = solid.to_mesh()
    return np.asarray(mesh.vert_properties)[:, :3][np.asarray(mesh.tri_verts)].astype(float)


def write_stl(path, tri):
    normals = np.cross(tri[:, 1]-tri[:, 0], tri[:, 2]-tri[:, 0])
    normals /= np.maximum(np.linalg.norm(normals, axis=1)[:, None], 1e-20)
    with Path(path).open('wb') as stream:
        stream.write(b'shlite D435 prototype; coordinates in MILLIMETRES'.ljust(80, b'\0'))
        stream.write(struct.pack('<I', len(tri)))
        for normal, points in zip(normals, tri):
            stream.write(struct.pack('<12fH', *normal, *points.ravel(), 0))


def inspect(tri):
    vertices, faces = indexed(tri)
    edges = np.concatenate([faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]])
    _, count = np.unique(np.sort(edges, axis=1), axis=0, return_counts=True)
    assert np.all(count == 2), 'Non-watertight edge in exported STL'
    # Each edge must occur once in each direction.
    forward = edges[:, 0] < edges[:, 1]
    positive = np.sort(edges[forward], axis=1)
    negative = np.sort(edges[~forward], axis=1)
    positive = positive[np.lexsort(positive.T[::-1])]
    negative = negative[np.lexsort(negative.T[::-1])]
    assert np.array_equal(positive, negative), 'Inconsistent face winding'
    area = np.linalg.norm(np.cross(tri[:, 1]-tri[:, 0], tri[:, 2]-tri[:, 0]), axis=1)/2
    assert np.all(area > 1e-10), 'Degenerate triangle in exported STL'
    assert signed_volume(tri) > 0, 'Exported STL must have outward winding'
    solid = to_solid(tri)
    assert len(solid.decompose()) == 1, 'Disconnected print part'
    return {'watertight': True, 'consistent_outward_winding': True,
            'connected_components': 1, 'triangles': len(tri),
            'bounds_mm': [vertices.min(0).tolist(), vertices.max(0).tolist()],
            'dimensions_mm': np.ptp(vertices, axis=0).tolist(),
            'volume_mm3': signed_volume(tri)}


def xml_bytes(element):
    return ET.tostring(element, encoding='utf-8', xml_declaration=True)


def write_3mf(path, parts, positions):
    ET.register_namespace('', CORE)
    model = ET.Element('{'+CORE+'}model', {'unit': 'millimeter',
        '{http://www.w3.org/XML/1998/namespace}lang': 'en-US'})
    ET.SubElement(model, '{'+CORE+'}metadata', {'name': 'Title'}).text = 'D435 mount fit prototype'
    ET.SubElement(model, '{'+CORE+'}metadata', {'name': 'Application'}).text = 'shlite_complete'
    resources = ET.SubElement(model, '{'+CORE+'}resources')
    build = ET.SubElement(model, '{'+CORE+'}build')
    for identifier, (name, tri) in enumerate(parts.items(), 1):
        obj = ET.SubElement(resources, '{'+CORE+'}object', {'id': str(identifier), 'type': 'model', 'name': name})
        mesh = ET.SubElement(obj, '{'+CORE+'}mesh')
        verts = ET.SubElement(mesh, '{'+CORE+'}vertices')
        faces_xml = ET.SubElement(mesh, '{'+CORE+'}triangles')
        vertices, faces = indexed(tri)
        for v in vertices:
            ET.SubElement(verts, '{'+CORE+'}vertex', {axis: format(float(value), '.9g') for axis, value in zip('xyz', v)})
        for face in faces:
            ET.SubElement(faces_xml, '{'+CORE+'}triangle', {'v'+str(i+1): str(int(value)) for i, value in enumerate(face)})
        dx, dy = positions[name]
        transform = '1 0 0 0 1 0 0 0 1 %.9g %.9g 0' % (dx, dy)
        ET.SubElement(build, '{'+CORE+'}item', {'objectid': str(identifier), 'transform': transform})
    types = ET.Element('Types', {'xmlns': CONTENT})
    ET.SubElement(types, 'Default', {'Extension': 'rels', 'ContentType': 'application/vnd.openxmlformats-package.relationships+xml'})
    ET.SubElement(types, 'Default', {'Extension': 'model', 'ContentType': 'application/vnd.ms-package.3dmanufacturing-3dmodel+xml'})
    rels = ET.Element('Relationships', {'xmlns': REL})
    ET.SubElement(rels, 'Relationship', {'Id': 'rel-1', 'Target': '/3D/3dmodel.model',
        'Type': 'http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel'})
    with zipfile.ZipFile(path, 'w', zipfile.ZIP_DEFLATED) as archive:
        archive.writestr('[Content_Types].xml', xml_bytes(types))
        archive.writestr('_rels/.rels', xml_bytes(rels))
        archive.writestr('3D/3dmodel.model', xml_bytes(model))


def export(output, assets=ASSETS):
    output.mkdir(parents=True, exist_ok=True)
    source_names = ['collar_left', 'collar_right', 'support', 'locator_strip']
    source = {name: read_stl(assets/(name+'.stl'))*1000 for name in source_names}
    info = json.loads((assets/'mount.json').read_text())
    groups = info.get('print_components', {'01_front_frame': ['collar_left', 'support', 'locator_strip'],
                                         '02_rear_clamp': ['collar_right']})
    assert set(groups) == {'01_front_frame', '02_rear_clamp'}
    assert sorted(n for names in groups.values() for n in names) == sorted(source_names)
    assembly = {}
    for name, names in groups.items():
        solid = m.Manifold.batch_boolean([to_solid(c) for n in names for c in components(source[n])], m.OpType.Add)
        assert solid.status() == m.Error.NoError and len(solid.decompose()) == 1, name
        assembly[name] = triangles(solid)
        actual, expected = assembly[name], np.concatenate([source[n] for n in names])
        np.testing.assert_allclose(actual.min((0, 1)), expected.min((0, 1)), atol=1e-4)
        np.testing.assert_allclose(actual.max((0, 1)), expected.max((0, 1)), atol=1e-4)
    # Confirm all screw passages survive unioning either print group.
    # Point tests use a local ray-parity implementation below; no ROS needed.
    hardware = info['recessed_collar']
    t = np.asarray(info['forearm_from_optical_mm'])
    camera_hole = np.array([17.5, 14.5, -10.6]) @ t[:3, :3].T+t[:3, 3]
    camera_part = next(name for name, names in groups.items() if 'support' in names)
    assert not inside(assembly[camera_part], camera_hole), 'Camera screw bore blocked by union'
    camera_web = np.array([17.5+5., 14.5, -10.6]) @ t[:3, :3].T+t[:3, 3]
    assert inside(assembly[camera_part], camera_web), 'Camera seat missing around screw bore'
    for x in [-67.2, 67.2]:
        assert not inside(assembly['01_front_frame'], [x, -1.6, 19.5]), 'Front M5 bore blocked'
        assert not inside(assembly['02_rear_clamp'], [x, 2.6, 19.5]), 'Rear M5 bore blocked'
    parts = {}; manifest = {'units': 'millimeter', 'source_mesh_units': 'metre',
        'conversion_factor': 1000,
        'matches_approved_simulation_mesh_bounds': True,
        'camera_pose_forearm_mm': info['forearm_from_optical_mm'],
        'screw_holes_mm': hardware['hole_diameter_mm'],
        'head_entries_mm': hardware['head_recess_diameter_mm'],
        'screw_head_diameter_mm': hardware['assumed_socket_cap_head_diameter_mm'],
        'M5_screw_length_mm': info['M5_length_mm'],
        'nut_shape': hardware.get('nut_shape', 'hexagonal'),
        'nut_width_mm': hardware.get('nut_width_mm', 8.0),
        'nut_channel_width_mm': hardware['nut_pocket_across_flats_mm'],
        'nut_thickness_mm': hardware['nut_thickness_mm'],
        'thread_engagement': 'M5 metal nut; smooth clearance bores in printed parts',
        'assembly_access': info.get('assembly_access'),
        'cable_relief': info.get('cable_relief'),
        'unconfirmed_dimensions': info.get('unconfirmed_dimensions', []),
        'camera_screw_hole_mm': 6.8, 'hardware_included_in_print_parts': False,
        'print_components': groups, 'camera_support_print_part': camera_part,
        'physical_fit_and_strength_validated': False, 'parts': {},
        'source_sha256': {name+'.stl': hashlib.sha256((assets/(name+'.stl')).read_bytes()).hexdigest() for name in source_names}}
    for name, tri in assembly.items():
        offset = -tri.min((0, 1))
        oriented = tri+offset
        oriented[np.abs(oriented)<1e-7] = 0
        path = output/(name+'_mm.stl')
        write_stl(path, oriented)
        exported = read_stl(path)
        checks = inspect(exported)
        assert min(checks['bounds_mm'][0]) >= 0 and abs(checks['bounds_mm'][0][2]) < 1e-6
        np.testing.assert_allclose(checks['dimensions_mm'], np.ptp(tri.reshape(-1, 3), axis=0), atol=1e-4)
        manifest['parts'][name] = {**checks, 'file': path.name,
            'translation_from_forearm_mm': offset.tolist(),
            'sha256': hashlib.sha256(path.read_bytes()).hexdigest()}
        parts[name] = exported
    depth = manifest['parts']['01_front_frame']['dimensions_mm'][1]
    positions = {'01_front_frame': (10., 10.), '02_rear_clamp': (10., 10.+depth+8.)}
    manifest['three_mf_layout'] = {'model_unit': 'millimeter', 'gap_mm': 8,
        'build_xy_translations_mm': {k: list(v) for k, v in positions.items()},
        'printer_profile_included': False, 'supports_included': False}
    write_3mf(output/'d435_mount_mm.3mf', parts, positions)
    (output/'print-validation.json').write_text(json.dumps(manifest, indent=2))
    (output/'README.txt').write_text(print_notes(manifest))
    bundle = output.parent/'d435_mount_print_mm.zip'
    with zipfile.ZipFile(bundle, 'w', zipfile.ZIP_DEFLATED) as archive:
        for path in sorted(output.iterdir()):
            if path.is_file():archive.write(path, 'd435_mount_print_mm/'+path.name)
    print(json.dumps({'directory': str(output), 'bundle': str(bundle), 'parts': manifest['parts']}, indent=2))


def inside(tri, point):
    direction = np.array([1., .371, .129]);a=tri[:,1]-tri[:,0];b=tri[:,2]-tri[:,0]
    h=np.cross(direction,b);det=np.einsum('ij,ij->i',a,h);valid=np.abs(det)>1e-10
    inv=np.zeros(len(tri));inv[valid]=1/det[valid];s=np.asarray(point)-tri[:,0]
    u=inv*np.einsum('ij,ij->i',s,h);q=np.cross(s,a);v=inv*(q@direction)
    distance=inv*np.einsum('ij,ij->i',b,q)
    return bool(np.count_nonzero(valid&(u>=0)&(v>=0)&(u+v<=1)&(distance>1e-8))%2)


def print_notes(manifest):
    rows = []
    for name, part in manifest['parts'].items():
        rows.append(part['file']+' : '+' x '.join('%.2f' % d for d in part['dimensions_mm'])+' mm')
    return '\n'.join([
        'SHLITE D435 MOUNT - MILLIMETRE PRINT FILES', '',
        'Print one front frame and one rear clamp. Components in each closed part:',
        *[name+': '+', '.join(parts) for name, parts in manifest['print_components'].items()],
        'The camera bracket is integrated with '+manifest['camera_support_print_part']+'.',
        'The 3MF contains both parts as separate objects with an 8 mm layout gap.',
        'It includes geometry only, without a printer profile or generated supports.', '',
        *rows, '',
        'Import STL files as millimetres at 100% scale. The simulation STL assets',
        'are in metres and are not the files to send directly to a slicer.',
        'Each print part is translated onto Z=0, with the collar base down.',
        'Inspect overhangs and provide build-plate supports below the camera cradle.',
        'Avoid filling the screw bores, nut channels and cable relief with supports.', '',
        'Hardware: two M5x12 screws (%.1f mm head diameter, provisionally 5 mm high)' % manifest['screw_head_diameter_mm'],
        'and two %s M5 nuts (%.1f mm wide, %.1f mm thick), no washers.' %
            (manifest['nut_shape'], manifest['nut_width_mm'], manifest['nut_thickness_mm']),
        'The metal nuts provide the M5 threads. The printed clamp holes are smooth',
        'clearance bores; do not tap them or add another thread in the plastic.',
        'Screw heads enter from the thin rear/cable half (+Y). Square nuts enter',
        'the front nut-side half from -Y. Fit the collar around',
        'the cables, insert the nuts, tighten the M5x12 screws, then attach',
        'the camera. This keeps the nut insertion side accessible.',
        'The camera uses its separate 1/4-20 mounting screw; select its engagement',
        'length for the actual camera. Metal hardware and camera are not printed.', '',
        'M5 through-holes: %.1f mm. Head entry: %.1f mm. Nut channel: %.1f mm wide.' %
            (manifest['screw_holes_mm'], manifest['head_entries_mm'], manifest['nut_channel_width_mm']),
        'Cable relief: '+json.dumps(manifest['cable_relief']),
        'Dimensions awaiting physical confirmation: '+(', '.join(manifest['unconfirmed_dimensions']) or 'none'),
        'Camera mounting hole: 6.8 mm. The camera bracket sits on the rear upper bridge.',
        'The complete 50 x 40 mm hand-cable exit stays below the camera and bracket.',
        'Camera USB exits from its side. Its 300 x 300 learning crop is aligned',
        'with the hand centreline at 0.4 m; the camera case is intentionally offset.', '',
        'Mesh validity and screw passages were checked. This is a fit prototype:',
        'physical fit, material, print tolerances and load strength require testing.', '',
        '3MF format reference: https://github.com/3MFConsortium/spec_core', ''])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output_directory', type=Path)
    parser.add_argument('--assets', type=Path, default=ASSETS,
                        help='Source mesh directory containing mount.json')
    args = parser.parse_args()
    export(args.output_directory, args.assets)
