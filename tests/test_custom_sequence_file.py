"""Portable editable sequences retain loops, paths, durations and recordings."""
import copy
import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'app'))
from custom_sequence_file import read_sequence, write_sequence
from custom_trajectory import Sequence, compile_loops, validate_sequence
from hand_trajectory_file import HAND_PATH_VERSION, trajectory_task


class SequenceFileTest(unittest.TestCase):
    def test_single_group_modes_roundtrip_without_adding_inactive_goals(self):
        seq = Sequence(self.state)
        seq.add().update(order='hand', arm={})
        seq.add(self.state).update(order='arm', hand={})
        document = seq.editor_document('single_groups')
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'single_groups.json'
            write_sequence(path, document, self.state, self.bounds)
            loaded = read_sequence(path, self.state, self.bounds)
            self.assertEqual(loaded['tasks'], document['tasks'])

    def setUp(self):
        self.state = {'source': 'rviz', 'arm': {'a': .1}, 'hand': {'h': .2},
                      'arm_pose': {'frame': 'world', 'link': 'ra_flange',
                                   'position': [.3, .1, .4], 'rpy': [.1, .2, .3]}}
        self.bounds = {'a': [-2, 2], 'h': [-1, 1]}
        seq = Sequence(self.state)
        seq.add()
        loop = seq.add_loop()
        path = {'version': HAND_PATH_VERSION, 'name': 'Embedded fingers', 'unit': 'rad',
                'joint_names': ['h'], 'points': [{'positions': [v]} for v in (0, .4, .2)], 'duration_s': 5}
        loop['tasks'].append(trajectory_task(path))
        nested = seq.add_loop(tasks=loop['tasks'])
        seq.add(self.state, tasks=nested['tasks'])
        seq.capture(self.state)
        self.document = seq.editor_document('Reusable sequence')

    def test_roundtrip_preserves_editable_tree_duration_and_capture_pose(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'sequence.json'
            write_sequence(path, self.document, self.state, self.bounds)
            loaded = read_sequence(path, self.state, self.bounds)
            self.assertEqual(loaded['tasks'], self.document['tasks'])
            self.assertEqual(loaded['tasks'][1]['tasks'][0]['duration_s'], 5)
            self.assertEqual(loaded['recordings'][0]['arm_pose'], self.state['arm_pose'])
            self.assertEqual(loaded['recordings'][0]['hand'], self.state['hand'])
            self.assertEqual(loaded['name'], 'Reusable sequence')
            self.assertNotIn('stages', loaded)
            self.assertFalse(list(Path(folder).glob('*.tmp')))

    def test_loading_planned_run_restores_loops_instead_of_expanded_steps(self):
        planned = compile_loops(copy.deepcopy(self.document))
        self.assertGreater(len(planned['tasks']), len(self.document['tasks']))
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'task.json'
            path.write_text(json.dumps(planned))
            loaded = read_sequence(path, self.state, self.bounds)
            self.assertEqual(loaded['tasks'], self.document['tasks'])
            self.assertEqual(loaded['tasks'][1]['repeat'], 2)

    def test_empty_drafts_can_be_saved_but_still_cannot_be_planned(self):
        seq = Sequence(self.state)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'draft.json'
            for add_loop in (False, True):
                if add_loop:
                    seq.add_loop()
                write_sequence(path, seq.editor_document('Draft'), self.state, self.bounds)
                loaded = read_sequence(path, self.state, self.bounds)
                with self.assertRaises(ValueError):
                    validate_sequence(loaded)

    def test_invalid_write_cannot_overwrite_existing_file(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'keep.json'
            path.write_text('original')
            bad = copy.deepcopy(self.document)
            bad['tasks'][0]['hand']['h'] = 2
            with self.assertRaises(ValueError):
                write_sequence(path, bad, self.state, self.bounds)
            self.assertEqual(path.read_text(), 'original')
            self.assertEqual(len(list(Path(folder).iterdir())), 1)

    def test_malformed_wrong_robot_nonfinite_and_invalid_duration_are_rejected(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'bad.json'
            for mutate in (lambda d: d.update(version='wrong'),
                           lambda d: d['tasks'][0]['arm'].update(other=0),
                           lambda d: d['tasks'][1]['tasks'][0].update(duration_s=-1),
                           lambda d: d['recordings'][0].update(source={}),
                           lambda d: d['tasks'][0]['hand'].update(h=float('nan'))):
                bad = copy.deepcopy(self.document)
                mutate(bad)
                path.write_text(json.dumps(bad))
                with self.assertRaises(ValueError):
                    read_sequence(path, self.state, self.bounds)
            for text in ('{', '{"version":"custom_v1","version":"custom_v1"}'):
                path.write_text(text)
                with self.assertRaises(ValueError):
                    read_sequence(path)


if __name__ == '__main__':
    unittest.main()
