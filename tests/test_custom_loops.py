"""Loop structure, execution order, validation and saved-run compatibility."""
import copy
import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'app'))
from custom_trajectory import (Sequence, TASK_VERSION, validate_sequence, expanded_tasks,
                               compile_loops, stages, load_task)
from trajectory_store import create_run, finish_run, replay_run_choices
from hand_trajectory_file import HAND_PATH_VERSION, trajectory_task, sequence_hand_paths


def state():
    return {'arm': {'a': .1}, 'hand': {'h': .2}}


def task(name):
    return {'name': name, 'order': 'arm_hand', **state()}


def loop(name, repeat, tasks):
    return {'type': 'loop', 'name': name, 'repeat': repeat, 'tasks': tasks}


def document(tasks):
    return {'version': TASK_VERSION, 'name': 'loops_test', 'tasks': tasks}


class CustomLoopsTest(unittest.TestCase):
    def test_move_multiple_tasks_preserves_order_and_adjusts_insertion_index(self):
        seq = Sequence(state())
        seq.tasks = [task(n) for n in ('A', 'B', 'C', 'D')]
        moved = seq.move_tasks([(2,), (0,)], index=4)
        self.assertEqual([t['name'] for t in seq.tasks], ['B', 'D', 'A', 'C'])
        self.assertEqual([t['name'] for t in moved], ['A', 'C'])
        seq.move_tasks([(2,), (3,)], index=0)
        self.assertEqual([t['name'] for t in seq.tasks], ['A', 'C', 'B', 'D'])
        before = copy.deepcopy(seq.tasks)
        seq.move_tasks([(0,)], index=1)
        self.assertEqual(seq.tasks, before)

    def test_move_tasks_between_loops_and_root_without_copying_or_cycles(self):
        seq = Sequence(state())
        seq.tasks = [loop('Loop', 2, [task('A'), task('B')]), task('C')]
        a = seq.tasks[0]['tasks'][0]
        seq.move_tasks([(0, 0), (1,)], parent=(0,), index=2)
        self.assertEqual([t['name'] for t in seq.tasks[0]['tasks']], ['B', 'A', 'C'])
        self.assertIs(seq.tasks[0]['tasks'][1], a)
        before = copy.deepcopy(seq.tasks)
        with self.assertRaises(ValueError):
            seq.move_tasks([(0,), (0, 1)], parent=(0,))
        self.assertEqual(seq.tasks, before)
        seq.move_tasks([(0, 1), (0, 2)], index=0)
        self.assertEqual([t['name'] for t in seq.tasks], ['A', 'C', 'Loop'])
        self.assertEqual([t['name'] for t in seq.tasks[-1]['tasks']], ['B'])
        seq.document('reordered')

    def test_bulk_delete_handles_selected_parent_and_descendants_once(self):
        seq = Sequence(state())
        seq.tasks = [task('Before'), loop('Loop', 2, [task('A'), task('B')]), task('After')]
        removed = seq.remove_tasks([(1, 0), (2,), (1,), (1, 1)])
        self.assertEqual([t['name'] for t in removed], ['Loop', 'After'])
        self.assertEqual([t['name'] for t in seq.tasks], ['Before'])
        before = copy.deepcopy(seq.tasks)
        with self.assertRaises(ValueError):
            seq.remove_tasks([(0,), (5,)])
        self.assertEqual(seq.tasks, before)

    def test_nested_repetitions_execute_in_order_with_unique_files(self):
        seq = document([task('Before'), loop('Outer', 2, [task('A'), loop('Inner', 3, [task('B')])]), task('After')])
        validate_sequence(seq)
        expanded = expanded_tasks(seq)
        self.assertEqual([t['name'].split(' / ')[-1] for t in expanded],
                         ['Before', 'A', 'B', 'B', 'B', 'A', 'B', 'B', 'B', 'After'])
        self.assertIn('Outer [2/2] / Inner [3/3]', expanded[-2]['name'])
        actions = [a for stage in stages(seq) for a in stage['actions']]
        self.assertEqual(len(actions), 20)
        self.assertEqual(len({a['file'] for a in actions}), 20)

    def test_compilation_preserves_tree_and_independent_goal_copies(self):
        seq = document([loop('Repeat', 2, [task('Goal')])])
        original = copy.deepcopy(seq['tasks'])
        before = stages(seq)
        compile_loops(seq)
        self.assertEqual(seq['loop_structure'], original)
        self.assertEqual(stages(seq), before)
        seq['tasks'][0]['arm']['a'] = 1.5
        self.assertEqual(seq['tasks'][1]['arm']['a'], .1)
        self.assertEqual(seq['loop_structure'][0]['tasks'][0]['arm']['a'], .1)
        again = copy.deepcopy(seq)
        compile_loops(seq)
        self.assertEqual(seq, again)

    def test_invalid_counts_empty_loops_and_excessive_expansion_are_rejected(self):
        for repeat in (0, -1, True, 1.5, float('nan'), 1001, '2'):
            with self.subTest(repeat=repeat), self.assertRaisesRegex(ValueError, 'repeat count'):
                validate_sequence(document([loop('Invalid', repeat, [task('Goal')])]))
        with self.assertRaisesRegex(ValueError, 'subtask'):
            validate_sequence(document([loop('Empty', 2, [])]))
        with self.assertRaisesRegex(ValueError, 'exceeds'):
            validate_sequence(document([loop('Outer', 1000, [loop('Inner', 1000, [task('Goal')])])]))
        deep = task('Goal')
        for _ in range(12):
            deep = loop('Nested', 1, [deep])
        with self.assertRaisesRegex(ValueError, 'nested'):
            validate_sequence(document([deep]))

    def test_loop_children_share_joint_contract_with_surrounding_tasks(self):
        bad = task('Wrong robot')
        bad['hand'] = {'other': 0}
        with self.assertRaisesRegex(ValueError, 'same hand joints'):
            validate_sequence(document([task('Before'), loop('Repeat', 2, [bad])]))
        bad_loop = loop('Invalid', 2, [task('Goal')])
        bad_loop['arm'] = {'a': 0}
        with self.assertRaisesRegex(ValueError, 'not a motion goal'):
            validate_sequence(document([bad_loop]))

    def test_imported_hand_paths_get_an_independent_action_per_repetition(self):
        path = {'version': HAND_PATH_VERSION, 'name': 'Finger path', 'unit': 'rad',
                'joint_names': ['h'], 'points': [{'positions': [q]} for q in (0, .2)]}
        seq = document([loop('Repeat fingers', 3, [trajectory_task(path)])])
        stage_list = stages(seq)
        paths = sequence_hand_paths(seq, stage_list)
        self.assertEqual(len(paths), 3)
        self.assertTrue(all(len(stage['actions']) == 1 and stage['actions'][0]['group'] == 'hand' for stage in stage_list))
        self.assertTrue(all(value == path for value in paths.values()))
        self.assertEqual([item['arm'] for item in expanded_tasks(seq)], [{}, {}, {}])

    def test_sequence_adds_children_and_inherits_final_subtask_without_aliasing(self):
        seq = Sequence(state())
        group = seq.add_loop()
        child = seq.add(tasks=group['tasks'])
        child['arm']['a'] = .7
        after = seq.add()
        self.assertEqual(after['arm']['a'], .7)
        after['arm']['a'] = 1
        self.assertEqual(child['arm']['a'], .7)
        self.assertEqual(len(seq.document('loop_editor')['tasks']), 2)

    def test_compiled_archive_keeps_loop_counts_and_replays_every_occurrence(self):
        seq = compile_loops(document([loop('Repeat', 3, [task('Goal')])]))
        seq.update(stages=stages(seq), planning={'joint_tolerance': .01})
        with tempfile.TemporaryDirectory() as folder:
            run = create_run(folder, name=seq['name'], task_version=TASK_VERSION)
            (run/'task.json').write_text(json.dumps(seq))
            for stage in seq['stages']:
                for action in stage['actions']:
                    (run/action['group']/action['file']).touch()
                    if 'target' in action:
                        (run/'hand'/action['target']).touch()
            finish_run(run, True)
            loaded = load_task(run)
            self.assertEqual(len(loaded['tasks']), 3)
            self.assertEqual(loaded['loop_structure'][0]['repeat'], 3)
            self.assertTrue(replay_run_choices(folder)[0]['replayable'])


if __name__ == '__main__':
    unittest.main()
