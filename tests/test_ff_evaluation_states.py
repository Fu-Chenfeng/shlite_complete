"""Evaluation exports use the embedded start and preserve every target angle."""
import copy
import hashlib
import json
from pathlib import Path
import shutil
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'app'))
from export_ff_evaluation_states import BATCH, METHOD, TOOLS, export_evaluation
from hand_trajectory_file import read_hand_trajectory, trajectory_task
from robot_state_file import read_state

SOURCES = sorted((ROOT/'assets/evaluation/20261211/source').glob('*.json'))


class EvaluationStatesTest(unittest.TestCase):
    def test_saved_states_and_paths_preserve_embedded_start_and_targets(self):
        manifest = json.loads((ROOT/'assets/evaluation/20261211/manifest.json').read_text())
        self.assertEqual(len(SOURCES), 3)
        self.assertEqual(len(list((ROOT/'assets/hand_trajectories'/BATCH).rglob('*.json'))), 27)
        self.assertEqual(len(list((ROOT/'assets/states'/BATCH).rglob('*.json'))), 30)
        for source in SOURCES:
            document = json.loads(source.read_text())
            info = manifest['tools'][document['task']]
            start = read_state(ROOT/info['start'])
            arm = read_state(ROOT/info['arm_pose_file'])['arm_pose']
            for n, q in zip(document['joint_names'], document['initial_pose']['positions']):
                self.assertEqual(start['hand'][n], q)
            self.assertEqual(start['arm_pose'], arm)
            self.assertEqual(len(info['states']), 9)
            self.assertEqual(len(info['trajectories']), 9)
            for index, (state_file, path_file) in enumerate(zip(info['states'], info['trajectories'])):
                state = read_state(ROOT/state_file)
                path = read_hand_trajectory(ROOT/path_file)
                self.assertEqual(state['arm_pose'], arm)
                source_index = 8-index if document['task'] == 'scissors_lite_4' else index
                self.assertEqual(state['provenance']['evaluation_poses_index'], source_index)
                for n, q in zip(document['joint_names'], document['methods'][METHOD]['evaluation_poses'][source_index]['positions']):
                    self.assertEqual(state['hand'][n], q)
                for hand in (start['hand'], state['hand']):
                    for f in ('FF', 'MF', 'RF'):
                        self.assertEqual(hand['rh_'+f+'J1'], hand['rh_'+f+'J2'])
                self.assertEqual(path['source']['evaluation_poses_index'], source_index)
                self.assertEqual(path['source']['state_file'], state_file)
                self.assertEqual(path['source']['poses_sha256'], hashlib.sha256(source.read_bytes()).hexdigest())
                self.assertEqual(path['points'], [
                    {'positions': [start['hand'][n] for n in path['joint_names']]},
                    {'positions': [state['hand'][n] for n in path['joint_names']]}])
                self.assertEqual(trajectory_task(path)['order'], 'hand')
                self.assertFalse({'arm', 'arm_pose', 'duration_s', 'hold_s'} & path.keys())

    def test_regeneration_and_reexport_protection(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            shutil.copytree(ROOT/'assets/states/calibration_20261210', root/'assets/states/calibration_20261210')
            manifest = export_evaluation(SOURCES, root)
            for tool in manifest['tools'].values():
                for filename in [tool['start'], *tool['states'], *tool['trajectories']]:
                    self.assertEqual(json.loads((root/filename).read_text()), json.loads((ROOT/filename).read_text()))
            with self.assertRaises(FileExistsError):
                export_evaluation(SOURCES, root)

    def test_invalid_target_writes_no_evaluation_outputs(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            shutil.copytree(ROOT/'assets/states/calibration_20261210', root/'assets/states/calibration_20261210')
            sources = list(SOURCES)
            document = json.loads(sources[-1].read_text())
            document['methods'][METHOD]['evaluation_poses'][-1]['positions'][0] = float('nan')
            bad = root/'invalid.json'
            bad.write_text(json.dumps(document))
            sources[-1] = bad
            with self.assertRaises(ValueError):
                export_evaluation(sources, root)
            self.assertFalse((root/'assets/states'/BATCH).exists())
            self.assertFalse((root/'assets/hand_trajectories'/BATCH).exists())
            self.assertFalse((root/'assets/evaluation').exists())


if __name__ == '__main__':
    unittest.main()
