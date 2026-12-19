"""Regenerate the hand-side camera seat and planning envelope from mount.json.

Coordinates are mm internally; STL exports are metres in rh_forearm. Requires
NumPy; the upper-crossbar style also uses manifold3d==3.3.2. This remains fit
geometry, without strength qualification.
"""
from pathlib import Path
import argparse
import json
import math
import struct
import numpy as np


def upper_crossbar(info):
    """Closed bracket on the rear cable bridge, with the camera above its exit."""
    import manifold3d as m
    t = np.asarray(info['forearm_from_optical_mm'], dtype=float)
    np.testing.assert_allclose(t[:3, :3], [[-1, 0, 0], [0, 0, 1], [0, 1, 0]], atol=1e-12)
    def triangles(solid):
        mesh = solid.to_mesh()
        return np.asarray(mesh.vert_properties)[:, :3][np.asarray(mesh.tri_verts)].astype(float)
    def solid(tri):
        if np.einsum('ij,ij->', tri[:, 0], np.cross(tri[:, 1], tri[:, 2])) < 0:
            tri = tri[:, [0, 2, 1]]
        vertices, indices = np.unique(tri.reshape(-1, 3), axis=0, return_inverse=True)
        result = m.Manifold(m.Mesh(vertices.astype(np.float32), indices.reshape(-1, 3).astype(np.uint32)))
        assert result.status() == m.Error.NoError
        return result
    cx = t[0, 3]-17.5
    wall = m.Manifold.cube([25., 4., 33.]).translate([cx-12.5, 57., 50.])
    seat_local = m.Manifold.cube([39., 4., 23.]).translate([-2., 12.5, -26.])
    seat = solid(triangles(seat_local) @ t[:3, :3].T+t[:3, 3])
    socket = np.array([17.5, 12.5, -10.6]) @ t[:3, :3].T+t[:3, 3]
    bore = m.Manifold.cylinder(6., 3.4, circular_segments=96).translate([socket[0], socket[1], 78.])
    bracket = (wall+seat)-bore
    assert bracket.status() == m.Error.NoError and len(bracket.decompose()) == 1
    flags = np.array([[0,0,0],[1,0,0],[1,1,0],[0,1,0],
                      [0,0,1],[1,0,1],[1,1,1],[0,1,1]], dtype=bool)
    points = np.where(flags, [62.5,12.5,4.3], [-27.5,-12.5,-20.755]) @ t[:3, :3].T+t[:3, 3]
    faces = np.array([[0,3,2],[0,2,1],[4,5,6],[4,6,7],[0,1,5],[0,5,4],
                      [1,2,6],[1,6,5],[2,3,7],[2,7,6],[3,0,4],[3,4,7]])
    return {'support': triangles(bracket), 'camera_envelope': points[faces]}


def generate(info):
    if info.get('support_design', {}).get('style') == 'upper_crossbar':
        return upper_crossbar(info)
    transform = np.asarray(info['forearm_from_optical_mm'])
    def camera(p):
        return np.asarray(p) @ transform[:3, :3].T + transform[:3, 3]
    def unit(v):
        v = np.asarray(v, dtype=float)
        return v / np.linalg.norm(v)
    parts = {'support': [], 'camera_envelope': []}
    current = 'support'
    def face(points):
        points = np.asarray(points)
        for k in range(1, len(points)-1):
            parts[current].append(points[[0, k, k+1]])
    def box(lo, hi):
        flags = np.array([[0,0,0],[1,0,0],[1,1,0],[0,1,0],
                          [0,0,1],[1,0,1],[1,1,1],[0,1,1]], dtype=bool)
        points = [camera(np.where(flag, hi, lo)) for flag in flags]
        for indices in [[0,3,2,1],[4,5,6,7],[0,1,5,4],[1,2,6,5],[2,3,7,6],[3,0,4,7]]:
            face([points[i] for i in indices])
    rear = camera([17.5, -20, -30])
    anchor = np.array([np.clip(info['lateral_mm']-17.5, -25, 25), -59., info['collar_z_mm'][0]+12])
    axis = rear[1:]-anchor[1:]
    normal = np.array([0, *unit([-axis[1], axis[0]])])*4
    u = np.array([12.5, 0, 0])
    points = [anchor-u-normal,anchor+u-normal,anchor+u+normal,anchor-u+normal,
              rear-u-normal,rear+u-normal,rear+u+normal,rear-u+normal]
    for indices in [[0,3,2,1],[4,5,6,7],[0,1,5,4],[1,2,6,5],[2,3,7,6],[3,0,4,7]]:
        face([points[i] for i in indices])
    box(np.array([5,-24,-34]), np.array([30,16.5,-26]))
    # Seat under the manufacturer's bottom screw socket, with a 6.8 mm bore.
    center = np.array([17.5, -10.6])
    limits = [-2, 37, -34, -3]
    inside, outside = [], []
    for k in range(48):
        a = k*math.pi/24
        c, s = math.cos(a), math.sin(a)
        distances = []
        if abs(c)>1e-9:
            distances.append(((limits[1] if c>0 else limits[0])-center[0])/c)
        if abs(s)>1e-9:
            distances.append(((limits[3] if s>0 else limits[2])-center[1])/s)
        inside.append(center+3.4*np.array([c,s]))
        outside.append(center+min(distances)*np.array([c,s]))
    for k in range(48):
        j = (k+1)%48
        for polygon in [[[*outside[k],12.5],[*outside[j],12.5],[*inside[j],12.5],[*inside[k],12.5]],
                        [[*inside[k],16.5],[*inside[j],16.5],[*outside[j],16.5],[*outside[k],16.5]],
                        [[*outside[k],12.5],[*outside[k],16.5],[*outside[j],16.5],[*outside[j],12.5]],
                        [[*inside[k],16.5],[*inside[k],12.5],[*inside[j],12.5],[*inside[j],16.5]]]:
            face([camera(np.asarray(p)[[0,2,1]]) for p in polygon])
    current = 'camera_envelope'
    box(np.array([-27.5,-12.5,-20.755]), np.array([62.5,12.5,4.3]))
    parts = {k:np.asarray(v) for k,v in parts.items()}
    for name, tri in parts.items():
        assert tri[:, :, 2].min()>0, (name, 'extends toward UR5 arm past wrist plane')
    return parts


def write_stl(path, triangles_mm):
    tri = np.asarray(triangles_mm, dtype=float)*.001
    normals = np.cross(tri[:,1]-tri[:,0], tri[:,2]-tri[:,0])
    normals /= np.maximum(np.linalg.norm(normals, axis=1)[:,None], 1e-20)
    with Path(path).open('wb') as stream:
        stream.write(b'Hand-side camera fit geometry; metres'.ljust(80,b'\0'))
        stream.write(struct.pack('<I',len(tri)))
        for normal, points in zip(normals,tri):
            stream.write(struct.pack('<12fH',*normal,*points.ravel(),0))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output_directory',type=Path)
    parser.add_argument('--mount',type=Path,default=Path(__file__).parents[1]/'mount.json')
    args = parser.parse_args()
    args.output_directory.mkdir(parents=True,exist_ok=True)
    for name, tri in generate(json.loads(args.mount.read_text())).items():
        write_stl(args.output_directory/(name+'.stl'),tri)
