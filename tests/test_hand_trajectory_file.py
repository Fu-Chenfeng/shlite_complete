"""Finger-only imports preserve the entire FF curve without wrist or timing."""
import copy
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'app'))
from custom_trajectory import Sequence, stages, validate_sequence
from hand_trajectory_file import (HAND_JOINTS, HAND_PATH_VERSION, read_hand_trajectory,
                                  validate_hand_trajectory, trajectory_task, require_waypoints, path_for_task,
                                  duration_matches, duration_margin)
from export_ff_hand_trajectories import decode_path


class HandTrajectoryFileTest(unittest.TestCase):
    def path(self):
        return {'version': HAND_PATH_VERSION, 'name': 'Finger path', 'unit': 'rad',
                'joint_names': list(HAND_JOINTS),
                'points': [{'positions': [value]*16} for value in (0, .1, .2)]}

    def test_six_exports_are_distinct_untimed_finger_paths(self):
        paths = [ROOT / 'assets/hand_trajectories/real_robot_ff' / (tool+'_'+method+'.json')
                 for tool in ('scissors_lite_4', 'push_lite_3', 'spray_lite_4')
                 for method in ('local_pls_qp', 'common_qp')]
        for filename in paths:
            path = read_hand_trajectory(filename)
            self.assertEqual(set(path['joint_names']), set(HAND_JOINTS))
            self.assertGreater(len(path['points']), 30)
            self.assertNotEqual(path['points'][0], path['points'][-1])
            self.assertEqual(path['source']['timing'], 'untimed')
            self.assertNotIn('wrist', filename.read_text())
            self.assertNotIn('arm_pose', path)
            for finger in ('FF', 'MF', 'RF'):
                for point in path['points']:
                    self.assertEqual(point['positions'][path['joint_names'].index('rh_'+finger+'J1')],
                                     point['positions'][path['joint_names'].index('rh_'+finger+'J2')])

    def test_imported_task_has_only_a_hand_action_and_can_mix_with_arm_tasks(self):
        seq = Sequence({'arm': {'a': .2}, 'hand': dict.fromkeys(HAND_JOINTS, 0)})
        seq.add()
        seq.tasks.append(trajectory_task(self.path()))
        seq.add()
        document = seq.document('mixed')
        self.assertEqual([a['group'] for a in stages(document)[1]['actions']], ['hand'])
        self.assertEqual(document['tasks'][1]['arm'], {})
        self.assertEqual(document['tasks'][2]['arm'], {'a': .2})
        document['tasks'][1]['arm_pose'] = {'anything': True}
        with self.assertRaises(ValueError):
            validate_sequence(document)

    def test_all_waypoints_are_validated_and_only_rounding_is_clamped(self):
        path = self.path()
        for mutate in (lambda p: p.update(wrist={}), lambda p: p.update(unit='deg'),
                       lambda p: p['points'][1]['positions'].__setitem__(0, float('nan')),
                       lambda p: p['points'][0].update(time_from_start=1),
                       lambda p: p['joint_names'].__setitem__(0, 'ra_wrist_1_joint'),
                       lambda p: p['points'][1]['positions'].__setitem__(0, True)):
            bad = copy.deepcopy(path)
            mutate(bad)
            with self.assertRaises(ValueError):
                validate_hand_trajectory(bad)
        path['points'][0]['positions'][0] = -.000003
        bounds = {name: [0, 1] for name in HAND_JOINTS}
        self.assertEqual(validate_hand_trajectory(path, bounds=bounds)['points'][0]['positions'][0], 0)
        path['points'][1]['positions'][0] = 2
        with self.assertRaisesRegex(ValueError, 'limits'):
            validate_hand_trajectory(path, bounds=bounds)

    def test_curve_conversion_preserves_action_window_breakpoints(self):
        names = list(HAND_JOINTS[:13])
        curve = {'rho': [-1, 0, 1], 'candidate_rho_range': [-1, 1],
                 'q_bar_rad': [0]*13, 's_lin_rad': [[1]]*13, 'd_qp_rad': [[0, 0, 0]]*13}
        tool = {'paths': {'local_pls_qp': curve}, 'sim_joint_names': names,
                'sim_coupled_distal': {}, 'low_rad': [-2]*13, 'high_rad': [2]*13,
                'placements': {'train:1': {'neutral_rad': [0]*13}},
                'normalized_action': {'halfspan_rad': [.25]*13}}
        _, points, rho = decode_path(tool, 'local_pls_qp')
        self.assertEqual(rho, [-1, -.25, 0, .25, 1])
        self.assertEqual([p['positions'][0] for p in points], [-.25, -.25, 0, .25, .25])

    def test_missing_intermediate_waypoint_is_rejected(self):
        path = self.path()
        trajectory = SimpleNamespace(joint_trajectory=SimpleNamespace(
            joint_names=list(HAND_JOINTS), points=[SimpleNamespace(positions=p['positions']) for p in path['points']]))
        require_waypoints(trajectory, path)
        del trajectory.joint_trajectory.points[1]
        with self.assertRaisesRegex(ValueError, 'waypoints'):
            require_waypoints(trajectory, path)

    def test_duration_import_and_automatic_override(self):
        path = self.path()
        path['duration_s'] = 5
        task = trajectory_task(validate_hand_trajectory(path))
        self.assertEqual(task['duration_s'], 5)
        self.assertNotIn('duration_s', task['hand_path'])
        self.assertEqual(path_for_task(task)['duration_s'], 5)
        del task['duration_s']
        self.assertNotIn('duration_s', path_for_task(task))
        for value in (0, -1, True, float('nan'), '5'):
            path['duration_s'] = value
            with self.assertRaises(ValueError):
                validate_hand_trajectory(path)

    def test_safe_timing_margin_never_accepts_a_faster_or_materially_longer_path(self):
        self.assertTrue(duration_matches(5.302, 5.3))
        self.assertFalse(duration_matches(5.32, 5.3))
        self.assertFalse(duration_matches(5.29, 5.3))
        self.assertEqual(duration_margin(5.3), .01)
        self.assertAlmostEqual(duration_margin(.1), .0005)


if __name__ == '__main__':
    unittest.main()
