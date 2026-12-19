"""Check physical mesh placement, optical calibration, and contact exceptions."""
import copy
import json
import hashlib
import itertools
from pathlib import Path
import sys
import subprocess
import struct
import tempfile
import unittest
import xml.etree.ElementTree as ET

import numpy as np
import xacro
from tf.transformations import euler_matrix
from moveit_msgs.msg import AllowedCollisionMatrix

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'app'))
from wrist_camera import install_xacro, mount_contact_matrix, MOUNT_LINK, CAMERA_LINK
from camera_views import camera_targets
from project_config import load_config


def transform(origin):
    if origin is None:
        return np.eye(4)
    result = euler_matrix(*np.fromstring(origin.get('rpy', '0 0 0'), sep=' '))
    result[:3, 3] = np.fromstring(origin.get('xyz', '0 0 0'), sep=' ')
    return result


def stl_mm(name):
    data = (ROOT / 'assets/meshes/wrist_camera' / (name+'.stl')).read_bytes()
    count = struct.unpack_from('<I', data, 80)[0]
    assert len(data) == 84+50*count
    dtype = np.dtype([('normal', '<f4', (3,)), ('tri', '<f4', (3, 3)), ('attr', '<u2')])
    return np.ndarray((count,), dtype=dtype, buffer=data, offset=84)['tri'].astype(float)*1000


def inside(tri, point):
    """Ray parity against actual exported faces, independent of the CSG tool."""
    direction = np.array([1., .371, .129])
    edge1, edge2 = tri[:, 1]-tri[:, 0], tri[:, 2]-tri[:, 0]
    h = np.cross(direction, edge2)
    det = np.einsum('ij,ij->i', edge1, h)
    valid = np.abs(det) > 1e-10
    inv = np.zeros(len(tri)); inv[valid] = 1/det[valid]
    s = np.asarray(point)-tri[:, 0]
    u = inv*np.einsum('ij,ij->i', s, h)
    q = np.cross(s, edge1)
    v = inv*(q @ direction)
    distance = inv*np.einsum('ij,ij->i', edge2, q)
    return bool(np.count_nonzero(valid & (u >= 0) & (v >= 0) & (u+v <= 1) & (distance > 1e-8)) % 2)


class WristCameraTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'fixture.xacro'
            path.write_text('<robot name="fixture" xmlns:xacro="http://www.ros.org/wiki/xacro">'
                '<!-- vendor license stays here -->'
                '<xacro:arg name="side" default="right"/>'
                '<xacro:arg name="robot_model" default="ur5"/>'
                '<link name="rh_forearm"><inertial><mass value="1"/>'
                '<inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>'
                '</inertial></link></robot>')
            install_xacro(path)
            first = path.read_text()
            install_xacro(path)
            assert path.read_text() == first and '<!-- vendor license stays here -->' in first
            cls.robot = ET.fromstring(xacro.process_file(str(path)).toxml())
            # Existing sim containers may already contain the earlier call
            # that left the assembly disabled. Installation must upgrade it.
            path.write_text(first.replace('parent="rh_forearm" enabled="true"/>', 'parent="rh_forearm"/>'))
            install_xacro(path)
            assert path.read_text() == first
            # The reusable macro still permits explicitly omitting the model.
            path.write_text(first.replace('parent="rh_forearm" enabled="true"/>', 'parent="rh_forearm" enabled="false"/>'))
            cls.disabled_robot = ET.fromstring(xacro.process_file(str(path)).toxml())
        cls.poses = {'rh_forearm': np.eye(4)}
        pending = list(cls.robot.findall('joint'))
        while pending:
            rest = []
            for joint in pending:
                parent = joint.find('parent').get('link')
                if parent not in cls.poses:
                    rest.append(joint)
                    continue
                assert joint.get('type') == 'fixed'
                cls.poses[joint.find('child').get('link')] = cls.poses[parent] @ transform(joint.find('origin'))
            assert len(rest) < len(pending)
            pending = rest

    def test_explicitly_disabled_macro_omits_camera_and_mount_geometry(self):
        self.assertEqual([link.get('name') for link in self.disabled_robot.findall('link')], ['rh_forearm'])
        self.assertEqual(self.disabled_robot.findall('joint'), [])

    def test_recessed_collar_solids_have_open_holes_and_load_bearing_webs(self):
        for name in ['collar_left', 'collar_right']:
            tri = stl_mm(name)
            vertices, indices = np.unique(tri.reshape(-1, 3), axis=0, return_inverse=True)
            faces = indices.reshape(-1, 3)
            edges = np.sort(np.concatenate([faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]]), axis=1)
            self.assertTrue(np.all(np.unique(edges, axis=0, return_counts=True)[1] == 2), name)
            self.assertLessEqual(np.max(np.abs(vertices[:, 0])), 73.801)
            bounds = ([[-73.8,-59.9026,-4.4],[73.8,-.6,31]] if name == 'collar_left'
                      else [[-73.8,.6,6],[73.8,58.3998,54]])
            np.testing.assert_allclose([vertices.min(0),vertices.max(0)],bounds,atol=1e-4)
            for x in [-67.2, 67.2]:
                y = -1.6 if name == 'collar_left' else 2.6
                self.assertFalse(inside(tri, [x, y, 19.5]), 'M5 bore blocked')
                self.assertFalse(inside(tri, [x, y, 22.7]), '6.5 mm shaft clearance too small')
                self.assertTrue(inside(tri, [x, y, 22.9]), 'shaft opening enlarged too far')
                self.assertTrue(inside(tri, [x, y, 23.5]), 'bearing web missing')
                recess_y = -4.6 if name == 'collar_left' else 7.1
                self.assertFalse(inside(tri, [x, recess_y, 23.5]), 'recess blocked')
                if name == 'collar_right':
                    self.assertFalse(inside(tri, [x, recess_y, 25.55]), '12.2 mm head entry too small')
                    self.assertTrue(inside(tri, [x, recess_y, 25.8]), 'head entry enlarged too far')
                else:
                    self.assertFalse(inside(tri, [x+5.2, recess_y, 24.7]), 'square nut corners blocked')
                    self.assertTrue(inside(tri, [x, recess_y, 25.0]), 'square pocket enlarged too far')
                self.assertTrue(inside(tri, [x, recess_y, 25.8]), 'recess wall missing')
                self.assertFalse(inside(tri, [np.sign(x)*59, y, 19.5]), 'adapter bore filled')

    def test_rear_cable_exit_is_open_and_raised_bridge_is_retained(self):
        tri = stl_mm('collar_right')
        # Check the full 50 x 40 mm clear rectangle, including its corners,
        # against actual exported triangles rather than generator parameters.
        for x, y, z in itertools.product([-24.95, 0, 24.95], [54, 56, 58], [6.05, 25, 45.95]):
            self.assertFalse(inside(tri, [x, y, z]), 'cable exit blocked')
        self.assertFalse(inside(tri, [0, 56, 0]), 'cable cannot enter from arm side')
        self.assertTrue(inside(tri, [0, 56, 50]), 'raised bridge missing')
        for x in [-26, 26]:
            self.assertTrue(inside(tri, [x, 56, 47]), 'unwanted circular cable cutout')
        for x in [-30, 30]:
            self.assertTrue(inside(tri, [x, 56, 40]), 'bridge leg missing')

    def test_simulation_meshes_match_reviewed_asset_hashes(self):
        folder = ROOT / 'assets/meshes/wrist_camera'
        provenance = json.loads((folder / 'provenance.json').read_text())
        for name, expected in provenance['sha256'].items():
            self.assertEqual(hashlib.sha256((folder / name).read_bytes()).hexdigest(), expected, name)

    def test_camera_and_support_stay_on_hand_side_of_wrist_plane(self):
        # In rh_forearm, +Z points toward the hand and -Z toward the UR5 arm.
        self.assertGreater(stl_mm('support')[:, :, 2].min(), 0)
        approved = json.loads((ROOT / 'assets/meshes/wrist_camera/mount.json').read_text())
        optical = np.asarray(approved['forearm_from_optical_mm'])
        vendor_corners = np.array(list(itertools.product([-45, 45], [-12.5, 12.5], [-25.055, 0])))
        camera_points = np.column_stack([17.5-vendor_corners[:, 0], -vendor_corners[:, 1], vendor_corners[:, 2]+4.3])
        forearm_points = camera_points @ optical[:3, :3].T + optical[:3, 3]
        self.assertGreater(forearm_points[:, 2].min(), 0)
        self.assertEqual(approved['M5_length_mm'], 12)

    def test_optical_frame_matches_approved_geometry_and_planner(self):
        approved = json.loads((ROOT / 'assets/meshes/wrist_camera/mount.json').read_text())
        expected = np.asarray(approved['forearm_from_optical_mm'])
        expected[:3, 3] *= .001
        actual = self.poses['d435_depth_optical_frame']
        np.testing.assert_allclose(actual, expected, atol=1e-12)
        np.testing.assert_allclose(actual[:3, 0], [-1, 0, 0], atol=1e-12)
        flange_from_forearm = np.array([[0, 0, 1, 0], [-1, 0, 0, 0], [0, -1, 0, 0], [0, 0, 0, 1]])
        np.testing.assert_allclose(flange_from_forearm @ actual,
            camera_targets(load_config())['flange_from_optical'], atol=1e-12)

    def test_learning_crop_is_centred_on_hand_and_cable_exit_is_clear(self):
        folder = ROOT / 'assets/meshes/wrist_camera'
        info = json.loads((folder/'mount.json').read_text())
        t = np.asarray(info['forearm_from_optical_mm'])
        np.testing.assert_allclose(t[:3, :3], [[-1, 0, 0], [0, 0, 1], [0, 1, 0]], atol=1e-12)
        calibration = info['learning_crop_alignment']
        color_point = np.asarray(calibration['color_crop_ray'])*calibration['reference_color_distance_m']
        depth_point = np.asarray(calibration['depth_from_color']) @ np.r_[color_point, 1]
        forearm = self.poses['d435_depth_optical_frame'] @ depth_point
        self.assertAlmostEqual(forearm[0], 0, places=10)
        self.assertGreater(abs((t @ [17.5, 0, -8.2275, 1])[0]), 10, 'Case must remain offset for crop alignment')
        self.assertGreaterEqual(stl_mm('support')[:, :, 2].min(), 46)
        self.assertGreaterEqual((t @ [0, -12.5, 0, 1])[2], 54-1e-9)

    def test_printable_rear_part_carries_camera_and_keeps_its_socket_open(self):
        folder = ROOT / 'assets/meshes/wrist_camera'
        manifest = json.loads((folder/'printable/print-validation.json').read_text())
        self.assertEqual(manifest['print_components'], {
            '01_front_frame': ['collar_left', 'locator_strip'],
            '02_rear_clamp': ['collar_right', 'support']})
        self.assertEqual(manifest['camera_support_print_part'], '02_rear_clamp')
        info = json.loads((folder/'mount.json').read_text())
        t = np.asarray(info['forearm_from_optical_mm'])
        for name, part in manifest['parts'].items():
            path = folder/'printable'/part['file']
            self.assertEqual(hashlib.sha256(path.read_bytes()).hexdigest(), part['sha256'])
            data = path.read_bytes();count = struct.unpack_from('<I', data, 80)[0]
            dtype = np.dtype([('n', '<f4', (3,)), ('tri', '<f4', (3, 3)), ('a', '<u2')])
            tri = np.ndarray(count, dtype=dtype, buffer=data, offset=84)['tri'].astype(float)
            tri -= np.asarray(part['translation_from_forearm_mm'])
            socket = t @ [17.5, 14.5, -10.6, 1]
            self.assertFalse(inside(tri, socket[:3]), 'Camera screw opening blocked')
            web = (t @ [22.5, 14.5, -10.6, 1])[:3]
            self.assertEqual(inside(tri, web), name == '02_rear_clamp')
            for x, y, z in itertools.product([-24.95, 0, 24.95], [56, 70, 79.95], [6.05, 25, 45.95]):
                self.assertFalse(inside(tri, [x, y, z]), 'Print union blocks hand-cable exit')

    def test_official_mesh_uses_the_same_depth_optical_coordinates_as_review(self):
        visual = self.robot.find("link[@name='d435_link']/visual")
        optical_from_mesh = np.linalg.inv(self.poses['d435_depth_optical_frame']) @ self.poses[CAMERA_LINK] @ transform(visual.find('origin'))
        for point in [[0, 0, 0], [.045, .0125, -.025055], [-.045, -.0125, 0]]:
            result = optical_from_mesh @ np.r_[point, 1]
            np.testing.assert_allclose(result[:3], [.0175-point[0], -point[1], point[2]+.0043], atol=1e-12)
        frame = self.robot.find("link[@name='wrist_camera_mount']")
        self.assertEqual(len(frame.findall('visual')), 5)
        self.assertEqual(len(frame.findall('collision')), 5)
        for mesh in self.robot.findall('.//mesh'):
            self.assertTrue(Path(mesh.get('filename')[7:]).is_file())

    def test_stereo_and_rgb_frames_keep_calibrated_baselines(self):
        depth = self.poses['d435_depth_optical_frame']
        np.testing.assert_allclose((np.linalg.inv(depth) @ self.poses['d435_infra2_optical_frame'])[:3, 3], [.05, 0, 0], atol=1e-12)
        approved = json.loads((ROOT / 'assets/meshes/wrist_camera/mount.json').read_text())
        np.testing.assert_allclose(np.linalg.inv(depth) @ self.poses['d435_color_optical_frame'],
            approved['learning_crop_alignment']['depth_from_color'], atol=1e-7)

    def test_only_mount_mating_contacts_are_allowed(self):
        links = ['rh_forearm', MOUNT_LINK, CAMERA_LINK, 'ra_forearm_link', 'ra_wrist_3_link', 'rh_palm']
        original = AllowedCollisionMatrix()
        before = copy.deepcopy(original)
        matrix = mount_contact_matrix(original, links)
        self.assertEqual(original, before)
        def allowed(a, b):
            return matrix.entry_values[matrix.entry_names.index(a)].enabled[matrix.entry_names.index(b)]
        self.assertTrue(allowed(MOUNT_LINK, 'rh_forearm'))
        self.assertTrue(allowed(MOUNT_LINK, CAMERA_LINK))
        for part in [MOUNT_LINK, CAMERA_LINK]:
            for other in ['ra_forearm_link', 'ra_wrist_3_link', 'rh_palm', 'rect_object', 'ground_plane_user']:
                self.assertFalse(allowed(part, other), (part, other))
        self.assertFalse(allowed(CAMERA_LINK, 'rh_forearm'))

    def test_gazebo_keeps_fixed_fixture_bodies_and_collision_geometry(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'fixture.urdf'
            path.write_text(ET.tostring(self.robot, encoding='unicode'))
            sdf = ET.fromstring(subprocess.check_output(['gz', 'sdf', '-p', str(path)]))
        model = sdf.find('model')
        self.assertIsNotNone(model.find("link[@name='wrist_camera_mount']"))
        self.assertIsNotNone(model.find("link[@name='d435_link']"))
        for name in ['wrist_camera_mount_joint', 'd435_joint']:
            self.assertEqual(model.find("joint[@name='%s']" % name).get('type'), 'fixed')
        self.assertEqual(len(model.findall("link[@name='wrist_camera_mount']/collision")), 5)
        self.assertEqual(len(model.findall("link[@name='d435_link']/collision")), 1)


if __name__ == '__main__':
    unittest.main()
