"""Check physical mesh placement, optical calibration, and contact exceptions."""
import copy
import json
from pathlib import Path
import sys
import subprocess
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
            cls.disabled_robot = ET.fromstring(xacro.process_file(str(path)).toxml())
            # Geometry checks below explicitly opt into the optional assembly.
            path.write_text(first.replace('parent="rh_forearm"/>', 'parent="rh_forearm" enabled="true"/>'))
            cls.robot = ET.fromstring(xacro.process_file(str(path)).toxml())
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

    def test_default_model_has_no_camera_or_mount_geometry(self):
        self.assertEqual([link.get('name') for link in self.disabled_robot.findall('link')], ['rh_forearm'])
        self.assertEqual(self.disabled_robot.findall('joint'), [])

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
