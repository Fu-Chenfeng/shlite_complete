"""File imports preserve FF joint values, placement, ordering and existing saves."""
import json
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'app'))
from import_pose_json import import_pose_json
from hand_trajectory_file import read_hand_trajectory
from robot_state_file import read_state

SOURCE = ROOT/'assets/calibration/20261210/source/data'


class PoseJsonImportTest(unittest.TestCase):
    def test_all_tools_preserve_angles_order_and_current_placement(self):
        with tempfile.TemporaryDirectory() as folder:
            for tool in ('push_lite_3', 'scissors_lite_4', 'spray_lite_4'):
                source = next((SOURCE/tool).glob('ff_*.json'))
                raw = json.loads(source.read_text())
                result = import_pose_json(source, folder)
                self.assertEqual(result['state_folder'], Path(folder)/'assets/states'/source.stem/tool)
                self.assertEqual(result['trajectory_folder'], Path(folder)/'assets/hand_trajectories'/source.stem/tool)
                self.assertEqual((result['state_count'], result['trajectory_count']), (20, 2))
                for info in result['sets']:
                    motion = read_hand_trajectory(result['trajectory_folder']/info['trajectory'])
                    self.assertFalse({'arm', 'arm_pose', 'wrist', 'duration_s'} & motion.keys())
                    self.assertEqual(len(motion['points']), 10)
                    for i, filename in enumerate(info['states']):
                        state = read_state(result['state_folder']/filename)
                        expected = raw['methods'][info['method']]['calibration_poses'][i]['positions']
                        self.assertEqual([state['hand'][n] for n in raw['joint_names']], expected)
                        for finger in ('FF', 'MF', 'RF'):
                            self.assertEqual(state['hand']['rh_'+finger+'J1'], state['hand']['rh_'+finger+'J2'])
                        self.assertEqual(motion['points'][i]['positions'],
                                         [state['hand'][n] for n in motion['joint_names']])
                        self.assertEqual(state['arm_pose']['position'][:2], [.3, -.3])
                        if tool == 'scissors_lite_4':
                            self.assertEqual(state['arm_pose']['position'][2],
                                             .5 if info['method'] == 'common_qp' else .45)

    def test_standalone_file_has_hand_only_states_and_exports_nonempty_evaluation(self):
        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            source = next((SOURCE/'push_lite_3').glob('ff_*.json'))
            raw = json.loads(source.read_text())
            raw['methods'] = {'common_qp': raw['methods']['common_qp']}
            raw['methods']['common_qp']['calibration_poses'] = raw['methods']['common_qp']['calibration_poses'][:3]
            raw['methods']['common_qp']['evaluation_poses'] = raw['methods']['common_qp']['calibration_poses'][:2]
            source = folder/'my poses.json'
            source.write_text(json.dumps(raw))
            result = import_pose_json(source, folder/'output')
            self.assertEqual((result['state_count'], result['trajectory_count']), (5, 2))
            self.assertEqual(result['state_folder'].parent.name, 'my poses')
            self.assertEqual(result['trajectory_folder'].parent.name, 'my poses')
            for info in result['sets']:
                for filename in info['states']:
                    state = read_state(result['state_folder']/filename)
                    self.assertTrue(state['hand_only'])
                    self.assertNotIn('arm_pose', state)

    def test_reimport_does_not_overwrite_states(self):
        with tempfile.TemporaryDirectory() as folder:
            source = next((SOURCE/'push_lite_3').glob('ff_*.json'))
            first = import_pose_json(source, folder)
            saved = first['state_folder']/first['sets'][0]['states'][0]
            saved.write_text('user edit')
            second = import_pose_json(source, folder)
            self.assertEqual(first['state_folder'].parent, second['state_folder'].parent)
            self.assertNotEqual(first['state_folder'], second['state_folder'])
            self.assertEqual(second['state_folder'].name, second['trajectory_folder'].name)
            self.assertEqual(saved.read_text(), 'user edit')
            self.assertEqual(second['state_count'], 20)

    def test_bad_later_set_creates_no_output(self):
        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            original = next((SOURCE/'push_lite_3').glob('ff_*.json'))
            raw = json.loads(original.read_text())
            raw['methods']['common_qp']['calibration_poses'][-1]['positions'][0] = float('nan')
            source = folder/'bad.json'
            source.write_text(json.dumps(raw))
            with self.assertRaises(ValueError):
                import_pose_json(source, folder/'output')
            self.assertFalse((folder/'output').exists())

    def test_duplicate_joint_and_unsafe_method_are_rejected(self):
        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            original = next((SOURCE/'push_lite_3').glob('ff_*.json'))
            raw = json.loads(original.read_text())
            source = folder/'bad.json'
            raw['joint_names'][0] = raw['joint_names'][1]
            source.write_text(json.dumps(raw))
            with self.assertRaisesRegex(ValueError, 'finger joints'):
                import_pose_json(source, folder/'output')
            raw = json.loads(original.read_text())
            raw['methods']['../../elsewhere'] = raw['methods'].pop('common_qp')
            source.write_text(json.dumps(raw))
            with self.assertRaisesRegex(ValueError, 'Invalid pose method'):
                import_pose_json(source, folder/'output')
            self.assertFalse((folder/'output').exists())


if __name__ == '__main__':
    unittest.main()
