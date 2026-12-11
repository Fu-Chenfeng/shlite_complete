"""Portable state units, strict validation, and FF wrist/flange conversion."""
import copy
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'app'))
from robot_state_file import read_state, write_state, validate_state
from export_ff_starts import start_state
from graspit_capture import BASE_TO_PALM_TRANSLATION, BASE_TO_PALM_ORIENTATION, rpy_quaternion
from grasp_pose import palm_pose

ROOT = Path(__file__).resolve().parents[1]


class StateFilesTest(unittest.TestCase):
    def setUp(self):
        self.state = {'arm': {'a': .35}, 'hand': {'h': -.2}, 'name': 'Edited state'}
        self.bounds = {'a': [-2, 2], 'h': [-1, 1]}

    def test_csv_and_json_roundtrip_with_units(self):
        with tempfile.TemporaryDirectory() as folder:
            for suffix in ('csv', 'json'):
                path = Path(folder) / ('state.' + suffix)
                write_state(path, self.state)
                result = read_state(path, self.state, self.bounds)
                self.assertAlmostEqual(result['arm']['a'], .35)
                self.assertAlmostEqual(result['hand']['h'], -.2)
                self.assertEqual(result['source'], 'file: ' + path.name)
            path = Path(folder) / 'degrees.json'
            path.write_text(json.dumps({'version': 'robot_state_v1', 'unit': 'deg',
                                        'arm': {'a': 90}, 'hand': {'h': -30}}))
            result = read_state(path, self.state, self.bounds)
            self.assertAlmostEqual(result['arm']['a'], math.pi / 2)
            self.assertAlmostEqual(result['hand']['h'], -math.pi / 6)

    def test_hand_only_state_roundtrip_does_not_fill_or_command_arm(self):
        state = {'hand_only': True, 'arm': {}, 'hand': {'h': .25}}
        with tempfile.TemporaryDirectory() as folder:
            for suffix in ('json', 'csv'):
                path = Path(folder)/('fingers.'+suffix)
                write_state(path, state)
                result = read_state(path, self.state, self.bounds)
                self.assertTrue(result['hand_only'])
                self.assertEqual(result['arm'], {})
                self.assertAlmostEqual(result['hand']['h'], .25)
                self.assertNotIn('arm_pose', result)
        for mutate in (lambda d: d.update(hand_only='true'),
                       lambda d: d.update(arm={'a': 0}),
                       lambda d: d.update(arm_goal_mode='pose'),
                       lambda d: d.update(arm_pose={}),
                       lambda d: d['hand'].update(unknown=0),
                       lambda d: d['hand'].update(h=2)):
            bad = copy.deepcopy(state)
            mutate(bad)
            with self.assertRaises(ValueError):
                validate_state(bad, self.state, self.bounds)

    def test_pose_roundtrip_drops_stale_arm_joints(self):
        state = {**self.state, 'arm_goal_mode': 'pose', 'arm_pose': {
            'frame': 'world', 'link': 'ra_flange', 'position': [.3, .2, .1], 'rpy': [.1, -.3, .4]}}
        with tempfile.TemporaryDirectory() as folder:
            for suffix in ('csv', 'json'):
                path = Path(folder) / ('pose.' + suffix)
                write_state(path, state)
                result = read_state(path, self.state, self.bounds)
                self.assertEqual(result['arm'], {})
                self.assertEqual(result['arm_goal_mode'], 'pose')
                for key in ('position', 'rpy'):
                    for actual, expected in zip(result['arm_pose'][key], state['arm_pose'][key]):
                        self.assertAlmostEqual(actual, expected)
            state['arm_goal_mode'] = 'joints'
            self.assertNotIn('arm_pose', validate_state(state))

    def test_missing_unknown_nonfinite_and_out_of_bounds_are_rejected(self):
        for change in (lambda s: s.update(arm={}), lambda s: s['hand'].update(extra=0),
                       lambda s: s['hand'].update(h=float('nan')), lambda s: s['hand'].update(h=True),
                       lambda s: s['hand'].update(h=2), lambda s: s['hand'].update(h='0.2')):
            bad = copy.deepcopy(self.state)
            change(bad)
            with self.assertRaises(ValueError):
                validate_state(bad, self.state, self.bounds)

    def test_bad_csv_and_json_do_not_silently_overwrite_duplicate_joints(self):
        bad_csv = [
            'group,joint,value,unit\narm,a,0,rad\narm,a,1,rad\nhand,h,0,rad\n',
            'group,joint,value,unit\narm,a,0,meters\nhand,h,0,rad\n',
            'group,joint,value,unit\narm,a,nan,rad\nhand,h,0,rad\n',
            'group,joint,value,unit\narm_pose,x,0,m\nhand,h,0,rad\n',
            'group,joint,value,unit\narm,a,0,rad,extra\nhand,h,0,rad\n',
            'joint,value\na,1\n',
        ]
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'bad.csv'
            for text in bad_csv:
                path.write_text(text)
                with self.assertRaises(ValueError):
                    read_state(path, self.state, self.bounds)
            path = Path(folder) / 'bad.json'
            path.write_text('{"version":"robot_state_v1","unit":"rad","arm":{"a":0,"a":1},"hand":{"h":0}}')
            with self.assertRaisesRegex(ValueError, 'Duplicate'):
                read_state(path)

    def test_six_ff_files_share_three_starts_and_recover_saved_wrist(self):
        paths = [ROOT / 'assets/states/real_robot_ff' / (tool+'_'+method+'_start.csv')
                 for tool in ('scissors_lite_4', 'push_lite_3', 'spray_lite_4')
                 for method in ('local_pls_qp', 'common_qp')]
        self.assertTrue(all(path.is_file() for path in paths))
        for tool in ('scissors_lite_4', 'push_lite_3', 'spray_lite_4'):
            local = read_state(ROOT / ('assets/states/real_robot_ff/' + tool + '_local_pls_qp_start.csv'))
            common = read_state(ROOT / ('assets/states/real_robot_ff/' + tool + '_common_qp_start.csv'))
            self.assertEqual(local['arm_pose'], common['arm_pose'])
            self.assertEqual(local['hand'], common['hand'])
            self.assertEqual(len(local['hand']), 16)
            self.assertEqual(local['arm'], {})
        initial = {'task': 'test', 'sim_joint_names': ['rh_FFJ2', 'rh_MFJ2', 'rh_RFJ2'],
                   'initial_q_rad': [.2, .3, .4],
                   'wrist': {'world': {'xyz_m': [.5, .2, .4],
                                       'quaternion_xyzw': rpy_quaternion(.3, -.5, 1.1)}}}
        state = start_state(initial, 'local_pls_qp')
        flange = dict(zip(('x', 'y', 'z', 'qx', 'qy', 'qz', 'qw'),
                          state['arm_pose']['position'] + rpy_quaternion(*state['arm_pose']['rpy'])))
        actual = palm_pose(flange, BASE_TO_PALM_TRANSLATION, BASE_TO_PALM_ORIENTATION)
        for a, b in zip(actual['translation'], initial['wrist']['world']['xyz_m']):
            self.assertAlmostEqual(a, b)
        dot = sum(a*b for a, b in zip(actual['orientation'], initial['wrist']['world']['quaternion_xyzw']))
        self.assertAlmostEqual(abs(dot), 1)


if __name__ == '__main__':
    unittest.main()
