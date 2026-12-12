"""Independent pose states preserve supplied finger angles and source ordering."""
import hashlib
import json
from pathlib import Path
import sys
import tempfile
import unittest
import zipfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'app'))
from export_ff_calibration_states import METHODS, TOOLS, export_states
from export_ff_starts import start_state
from hand_trajectory_file import HAND_JOINTS, read_hand_trajectory, trajectory_task
from robot_state_file import read_state


class CalibrationStatesTest(unittest.TestCase):
    def assert_pose_close(self, actual, expected):
        self.assertEqual(actual['frame'], expected['frame'])
        self.assertEqual(actual['link'], expected['link'])
        for field in ('position', 'rpy'):
            for a, b in zip(actual[field], expected[field]):
                self.assertAlmostEqual(a, b, places=12)

    def test_all_sixty_files_are_separate_states_with_exact_source_angles(self):
        manifest = json.loads((ROOT/'assets/calibration/20261210/manifest.json').read_text())
        self.assertEqual(manifest['type'], 'separate_hand_states_and_hand_trajectories')
        self.assertEqual(set(manifest['tools']), set(TOOLS))
        count = 0
        for tool in TOOLS:
            source = ROOT/'assets/calibration/20261210/source/data'/tool
            raw = next(source.glob('ff_*.json')).read_bytes()
            poses = json.loads(raw)
            initial = json.loads((source/'initial_pose.json').read_text())
            reference_pose = start_state(initial, METHODS[0])['arm_pose']
            for method in METHODS:
                z = (.5 if method == 'common_qp' else .45) if tool == 'scissors_lite_4' else reference_pose['position'][2]
                expected_pose = dict(reference_pose, position=[.3, -.3, z])
                info = manifest['tools'][tool]['methods'][method]
                self.assertEqual(info['states'], 10)
                self.assertEqual(len(info['files']), 10)
                self.assertEqual(len(info['trajectories']), 10)
                self.assertEqual(info['waypoints_per_trajectory'], 2)
                start_file = ROOT/'assets/states/real_robot_ff'/(tool+'_'+method+'_start.csv')
                start = read_state(start_file)
                self.assertFalse((ROOT/'assets/hand_trajectories/calibration_20261210'/(tool+'_'+method+'.json')).exists())
                for i, filename in enumerate(info['files']):
                    state = read_state(ROOT/filename)
                    self.assertNotIn('hand_only', state)
                    self.assertEqual(state['arm_goal_mode'], 'pose')
                    self.assert_pose_close(state['arm_pose'], expected_pose)
                    self.assertEqual(state['arm'], {})
                    self.assertEqual(set(state['hand']), set(HAND_JOINTS))
                    path = read_hand_trajectory(ROOT/info['trajectories'][i])
                    self.assertEqual(len(path['points']), 2)
                    self.assertEqual(path['source']['calibration_poses_index'], i)
                    self.assertEqual(path['source']['start_sha256'], hashlib.sha256(start_file.read_bytes()).hexdigest())
                    self.assertEqual(path['points'][0]['positions'], [start['hand'][n] for n in path['joint_names']])
                    self.assertEqual(path['points'][1]['positions'], [state['hand'][n] for n in path['joint_names']])
                    self.assertNotIn('duration_s', path)
                    self.assertNotIn('hold_s', path)
                    self.assertFalse({'arm', 'arm_pose', 'arm_start_pose', 'wrist'} & path.keys())
                    imported = trajectory_task(path)
                    self.assertEqual(imported['order'], 'hand')
                    self.assertEqual(imported['arm'], {})
                    self.assertNotIn('arm_pose', imported)
                    self.assertFalse({'points', 'tasks', 'duration_s', 'hold_s', 'wrist'} & state.keys())
                    self.assertEqual(state['provenance']['calibration_poses_index'], i)
                    self.assertEqual(state['provenance']['poses_sha256'], hashlib.sha256(raw).hexdigest())
                    for n, q in zip(poses['joint_names'], poses['methods'][method]['calibration_poses'][i]['positions']):
                        self.assertEqual(state['hand'][n], q)
                    for finger in ('FF', 'MF', 'RF'):
                        self.assertEqual(state['hand']['rh_'+finger+'J1'], state['hand']['rh_'+finger+'J2'])
                    count += 1
        self.assertEqual(count, 60)

    def test_export_reproduces_states_and_paths_without_adding_sequences_or_resets(self):
        with tempfile.TemporaryDirectory() as folder:
            old_path = Path(folder)/'assets/hand_trajectories/calibration_20261210/push_lite_3_common_qp.json'
            old_path.parent.mkdir(parents=True)
            old_path.write_text('{}')
            manifest = export_states(ROOT/'assets/calibration/20261210/source', folder)
            for tool in manifest['tools'].values():
                for method in tool['methods'].values():
                    for filename in [*method['files'], *method['trajectories']]:
                        actual = json.loads((Path(folder)/filename).read_text())
                        expected = json.loads((ROOT/filename).read_text())
                        if 'arm_pose' in actual:
                            self.assert_pose_close(actual.pop('arm_pose'), expected.pop('arm_pose'))
                        self.assertEqual(actual, expected)
            self.assertFalse(old_path.exists())
            self.assertFalse((Path(folder)/'sequences').exists())
            self.assertEqual(len(list((Path(folder)/'assets/hand_trajectories').rglob('*.json'))), 60)

    def test_zip_ignores_unrelated_entries_and_bad_source_creates_no_states(self):
        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            archive = folder/'data.zip'
            source = ROOT/'assets/calibration/20261210/source'
            with zipfile.ZipFile(archive, 'w') as z:
                for filename in source.rglob('*.json'):
                    z.writestr(filename.relative_to(source).as_posix(), filename.read_bytes())
                z.writestr('../unwanted.txt', 'do not extract')
            export_states(archive, folder/'output')
            self.assertFalse((folder/'unwanted.txt').exists())
            self.assertFalse((folder/'output/unwanted.txt').exists())
            with zipfile.ZipFile(archive, 'w') as z:
                for filename in source.rglob('*.json'):
                    data = json.loads(filename.read_text())
                    if filename.name.startswith('ff_'):
                        data['methods']['common_qp']['calibration_poses'][0]['positions'][0] = float('nan')
                    z.writestr(filename.relative_to(source).as_posix(), json.dumps(data))
            with self.assertRaises(ValueError):
                export_states(archive, folder/'invalid')
            self.assertFalse((folder/'invalid').exists())


if __name__ == '__main__':
    unittest.main()
