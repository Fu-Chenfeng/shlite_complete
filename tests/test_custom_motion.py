"""MoveIt custom planning continuity, capture and saved-file checks; no motion."""
import copy
from pathlib import Path
import sys
import tempfile
import pickle
import unittest
from unittest.mock import Mock, patch

import rospy
from moveit_msgs.msg import RobotState, RobotTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'app'))
import custom_motion as motion
from custom_trajectory import Sequence, TASK_VERSION
from trajectory_store import create_run, finish_run, replay_run_choices
from hand_trajectory_file import HAND_PATH_VERSION, trajectory_task


class CustomMotionTest(unittest.TestCase):
    def test_single_group_tasks_plan_save_and_replay_only_the_selected_group(self):
        import arm_replay
        import hand_replay
        import replay
        import sim_contacts
        self.document['tasks'][0].update(order='hand', arm={'a': 9})
        self.document['tasks'][1].update(order='arm', hand={'h': 9})
        self.groups['hand'].plan.return_value = True, self.trajectory('h', 0, .5), 0, None
        self.groups['arm'].plan.return_value = True, self.trajectory('a', 0, .2), 0, None
        planned = motion.plan_sequence(self.robot, self.groups, self.document)
        self.assertEqual([a['group'] for a, _, _ in planned], ['hand', 'arm'])
        self.groups['hand'].plan.assert_called_once()
        self.groups['arm'].plan.assert_called_once()
        arm_start = self.groups['arm'].set_start_state.call_args.args[0]
        self.assertEqual(list(arm_start.joint_state.position), [0, .5])
        with tempfile.TemporaryDirectory() as folder:
            run = create_run(folder, task_version=TASK_VERSION, name='single_groups')
            motion.save_sequence(run, self.document, {'planning': {'joint_tolerance': .01}}, planned)
            finish_run(run, True)
            _, loaded = motion.load_recording(run, self.robot, self.groups)
            self.assertEqual([a['group'] for a, _, _ in loaded], ['hand', 'arm'])
            with patch.object(sim_contacts, 'disable_replay_collision_checks', return_value=Mock()), \
                    patch.object(replay, 'simulation_replay_speed', return_value=1), \
                    patch.object(arm_replay, 'execute_selected') as arm, \
                    patch.object(hand_replay, 'plan_and_execute_target') as hand:
                motion.replay(run, self.robot, self.groups, execute=True)
                arm.assert_called_once()
                hand.assert_called_once()

    def test_arm_only_cartesian_goal_never_plans_a_hand_movement(self):
        task = self.document['tasks'][0]
        task.update(order='arm', hand={}, arm_goal_mode='pose', arm_pose={
            'frame': 'world', 'link': 'ra_flange', 'position': [.3, -.3, .4], 'rpy': [.1, .2, .3]})
        self.document['tasks'] = [task]
        self.groups['arm'].plan.return_value = True, self.trajectory('a', 0, 1), 0, None
        planned = motion.plan_sequence(self.robot, self.groups, self.document)
        self.assertEqual([a['group'] for a, _, _ in planned], ['arm'])
        self.pose_planner.assert_called_once()
        self.groups['hand'].plan.assert_not_called()

    def setUp(self):
        self.robot = Mock()
        self.robot.get_joint.return_value.bounds.return_value = [-2, 2]
        self.state = RobotState()
        self.state.joint_state.name = ['a', 'h']
        self.state.joint_state.position = [0, 0]
        self.robot.get_current_state.return_value = self.state
        self.groups = {'arm': Mock(), 'hand': Mock()}
        for backend, name in (('arm', 'a'), ('hand', 'h')):
            self.groups[backend].get_active_joints.return_value = [name]
            self.groups[backend].get_current_joint_values.return_value = [0]
        self.sequence = Sequence({'arm': {'a': 0}, 'hand': {'h': 0}})
        self.sequence.add().update(arm={'a': 1}, hand={'h': .5}, order='hand_arm')
        self.sequence.add().update(arm={'a': .2}, hand={'h': .1})
        self.document = self.sequence.document('custom_test')
        self.addCleanup(patch.stopall)
        patch.object(motion.rospy, 'is_shutdown', return_value=False).start()
        patch.object(motion.rospy, 'loginfo').start()
        patch.object(motion, 'arm_pose', return_value={'frame': 'world', 'link': 'ra_flange',
                     'position': [.3, .1, .4], 'rpy': [0, 0, 0]}).start()
        self.pose_planner = patch.object(motion, 'plan_pose_goal',
            side_effect=lambda robot, group, goal, state, options, label: group.plan()[1]).start()

    def trajectory(self, name, start, end):
        traj = RobotTrajectory()
        traj.joint_trajectory.joint_names = [name]
        traj.joint_trajectory.points = [
            JointTrajectoryPoint(positions=[start], time_from_start=rospy.Duration(0)),
            JointTrajectoryPoint(positions=[end], time_from_start=rospy.Duration(1))]
        return traj

    def plans(self):
        self.groups['arm'].plan.side_effect = [(True, self.trajectory('a', 0, 1), 0, None),
                                              (True, self.trajectory('a', 1, .2), 0, None)]
        self.groups['hand'].plan.side_effect = [(True, self.trajectory('h', 0, .5), 0, None),
                                               (True, self.trajectory('h', .5, .1), 0, None)]
        return motion.plan_sequence(self.robot, self.groups, self.document)

    def test_plans_all_tasks_from_previous_endpoint_in_requested_order(self):
        planned = self.plans()
        self.assertEqual([a['group'] for a, _, _ in planned], ['hand', 'arm', 'arm', 'hand'])
        arm_starts = self.groups['arm'].set_start_state.call_args_list
        self.assertEqual(list(arm_starts[0].args[0].joint_state.position), [0, .5])
        self.assertEqual(list(arm_starts[1].args[0].joint_state.position), [1, .5])
        self.assertEqual(list(self.state.joint_state.position), [0, 0])
        for group in self.groups.values():
            group.execute.assert_not_called()

    def test_later_planning_failure_never_executes_partial_sequence(self):
        self.groups['hand'].plan.return_value = (True, self.trajectory('h', 0, .5), 0, None)
        self.groups['arm'].plan.return_value = (False, self.trajectory('a', 0, 1), 0, None)
        with self.assertRaisesRegex(RuntimeError, 'no motion started'):
            motion.plan_sequence(self.robot, self.groups, self.document)
        for group in self.groups.values():
            group.execute.assert_not_called()

    def test_pose_goal_uses_world_flange_and_records_resolved_joint_endpoint(self):
        task = self.document['tasks'][0]
        task.update(arm_goal_mode='pose', arm_pose={'frame': 'world', 'link': 'ra_flange',
                    'position': [.3, .1, .4], 'rpy': [.1, .2, .3]})
        planned = self.plans()
        goal = self.pose_planner.call_args.args[2]
        self.assertEqual(goal['link'], 'ra_flange')
        self.assertEqual(goal['frame'], 'world')
        self.assertAlmostEqual(goal['position'][2], .4)
        self.assertEqual(task['arm'], {'a': 1})
        self.assertEqual(planned[1][2], {'a': 1})
        self.groups['arm'].execute.assert_not_called()

    def test_invalid_pose_rejected_before_planning(self):
        self.document['tasks'][0].update(arm_goal_mode='pose', arm_pose={
            'frame': 'world', 'link': 'ra_flange', 'position': [0, 0, float('nan')], 'rpy': [0, 0, 0]})
        with self.assertRaises(ValueError):
            motion.plan_sequence(self.robot, self.groups, self.document)
        for group in self.groups.values():
            group.plan.assert_not_called()

    def test_loop_repetitions_resolve_pose_goals_independently_and_archive_both(self):
        child = copy.deepcopy(self.document['tasks'][0])
        child.update(order='arm_hand', arm_goal_mode='pose', arm_pose={
            'frame': 'world', 'link': 'ra_flange', 'position': [.3, .1, .4], 'rpy': [0, 0, 0]})
        document = {**self.document, 'tasks': [{'type': 'loop', 'name': 'Cycle', 'repeat': 2, 'tasks': [child]}]}
        self.groups['arm'].plan.side_effect = [(True, self.trajectory('a', 0, 1), 0, None),
                                              (True, self.trajectory('a', 1, 1.2), 0, None)]
        self.groups['hand'].plan.side_effect = [(True, self.trajectory('h', 0, .5), 0, None),
                                               (True, self.trajectory('h', .5, .5), 0, None)]
        planned = motion.plan_sequence(self.robot, self.groups, document)
        self.assertEqual([a['group'] for a, _, _ in planned], ['arm', 'hand', 'arm', 'hand'])
        self.assertEqual(document['tasks'][0]['arm'], {'a': 1})
        self.assertEqual(document['tasks'][1]['arm'], {'a': 1.2})
        self.assertEqual(document['loop_structure'][0]['repeat'], 2)
        self.assertEqual(len({a['file'] for a, _, _ in planned}), 4)
        second_start = self.groups['arm'].set_start_state.call_args_list[1].args[0]
        self.assertEqual(list(second_start.joint_state.position), [1, .5])
        with tempfile.TemporaryDirectory() as folder:
            run = create_run(folder, name='loop_test', task_version=TASK_VERSION)
            motion.save_sequence(run, document, {'planning': {'joint_tolerance': .01}}, planned)
            finish_run(run, True)
            saved, loaded = motion.load_recording(run, self.robot, self.groups)
            self.assertEqual(len(loaded), 4)
            self.assertEqual(saved['tasks'][0]['arm'], {'a': 1})
            self.assertEqual(saved['tasks'][1]['arm'], {'a': 1.2})
        for group in self.groups.values():
            group.execute.assert_not_called()

    def test_all_targets_validated_before_any_planning(self):
        self.document['tasks'][1]['hand']['h'] = 3
        with self.assertRaises(ValueError):
            motion.plan_sequence(self.robot, self.groups, self.document)
        for group in self.groups.values():
            group.plan.assert_not_called()

    def test_capture_uses_editable_rviz_state_instead_of_live_state(self):
        goal = copy.deepcopy(self.state)
        goal.joint_state.position = [1.1, .4]
        with patch.object(motion, 'require_simulation'), patch.object(motion.rospy, 'wait_for_message', return_value=goal):
            result = motion.capture(self.robot, self.groups, 'rviz')
        self.assertEqual(result['arm'], {'a': 1.1})
        self.assertEqual(result['hand'], {'h': .4})
        self.robot.get_current_state.assert_not_called()

    def test_execution_rejects_changed_start_and_stops_on_failure(self):
        action = {'group': 'arm', 'file': 'test.pkl'}
        planned = [(action, self.trajectory('a', 1, .2), {'a': .2})]
        self.groups['arm'].plan.return_value = (True, self.trajectory('a', 1, .2), 0, None)
        with self.assertRaisesRegex(RuntimeError, 'Robot moved while planning'):
            motion.execute_plans(self.groups, planned)
        self.groups['arm'].execute.assert_not_called()
        self.groups['arm'].reset_mock()
        self.groups['arm'].get_current_joint_values.return_value = [1]
        self.groups['arm'].execute.return_value = False
        with self.assertRaisesRegex(RuntimeError, 'Execution failed'):
            motion.execute_plans(self.groups, planned)
        self.groups['arm'].stop.assert_called_once()
        self.groups['arm'].set_start_state_to_current_state.assert_called_once()

    def test_start_tolerance_remains_point_zero_three_in_every_mode(self):
        action = {'group': 'hand', 'file': 'test.pkl'}
        for mode, error, allowed in (('sim', .03, True), ('sim', .03001, False),
                                     ('sim', .0405, False), ('real', .03, True), ('real', .03001, False)):
            with self.subTest(mode=mode, error=error):
                group = self.groups['hand']
                group.reset_mock()
                trajectory = self.trajectory('h', 0, .5)
                planned = [(action, trajectory, {'h': .5})]
                group.plan.return_value = (True, trajectory, 0, None)
                group.get_current_joint_values.return_value = [error]
                group.execute.return_value = True
                with patch.dict(motion.os.environ, SESSION_MODE=mode), \
                        patch.object(motion.rospy, 'get_param') as read_param:
                    if allowed:
                        motion.execute_plans(self.groups, planned)
                        group.execute.assert_called_once()
                    else:
                        with self.assertRaisesRegex(RuntimeError, 'Robot moved'):
                            motion.execute_plans(self.groups, planned)
                        group.execute.assert_not_called()
                    read_param.assert_not_called()

    def test_each_movement_replans_after_previous_execution_and_saves_live_start(self):
        planned = self.plans()
        events, live = [], {'a': .05, 'h': .06}
        for backend, name in (('arm', 'a'), ('hand', 'h')):
            group = self.groups[backend]
            group.reset_mock()
            group.plan.side_effect = None
            group.get_current_joint_values.side_effect = lambda n=name: [live[n]]
            def replan(g=group, n=name, b=backend):
                events.append('plan ' + b)
                goal = g.set_joint_value_target.call_args.args[0][n]
                return True, self.trajectory(n, live[n], goal), 0, None
            def execute(trajectory, wait=True, n=name, b=backend):
                events.append('execute ' + b)
                live[n] = trajectory.joint_trajectory.points[-1].positions[0]
                # The other group drifts while this one moves.
                live['h' if n == 'a' else 'a'] += .04
                return True
            group.plan.side_effect = replan
            group.execute.side_effect = execute
        motion.execute_plans(self.groups, planned)
        self.assertEqual(events, ['plan hand', 'execute hand', 'plan arm', 'execute arm',
                                  'plan arm', 'execute arm', 'plan hand', 'execute hand'])
        self.assertAlmostEqual(planned[0][1].joint_trajectory.points[0].positions[0], .06)
        self.assertAlmostEqual(planned[1][1].joint_trajectory.points[0].positions[0], .09)
        self.assertAlmostEqual(planned[-1][1].joint_trajectory.points[0].positions[0], .58)
        for group in self.groups.values():
            self.assertEqual(group.set_start_state_to_current_state.call_count, 2)
        with tempfile.TemporaryDirectory() as folder:
            run = create_run(folder, task_version=TASK_VERSION, name='custom_test')
            motion.save_sequence(run, self.document, {'planning': {'joint_tolerance': .01}}, planned)
            finish_run(run, True)
            _, loaded = motion.load_recording(run, self.robot, self.groups)
            self.assertAlmostEqual(loaded[0][1].joint_trajectory.points[0].positions[0], .06)

    def test_failed_live_replan_stops_sequence_before_sending_a_goal(self):
        planned = [({'group': 'hand', 'file': 'test.pkl'}, self.trajectory('h', 0, .5), {'h': .5})]
        group = self.groups['hand']
        for result in ((False, self.trajectory('h', 0, .5), 0, None), (True, RobotTrajectory(), 0, None)):
            group.reset_mock()
            group.plan.return_value = result
            with self.assertRaisesRegex(RuntimeError, '[Pp]lan.*live state'):
                motion.execute_plans(self.groups, planned)
            group.execute.assert_not_called()
            group.stop.assert_called_once()

    def test_transient_start_drift_replans_fresh_without_sending_stale_motion(self):
        action = {'group': 'hand', 'file': 'test.pkl'}
        stale = self.trajectory('h', 0, .5)
        fresh = self.trajectory('h', .0537, .5)
        planned = [(action, stale, {'h': .5})]
        group = self.groups['hand']
        group.plan.side_effect = [(True, stale, 0, None), (True, fresh, 0, None)]
        group.get_current_joint_values.side_effect = [[.0537], [.054]]
        group.execute.return_value = True
        with patch.object(motion.rospy, 'logwarn') as warning:
            motion.execute_plans(self.groups, planned)
            warning.assert_called_once()
        self.assertEqual(group.set_start_state_to_current_state.call_count, 2)
        group.execute.assert_called_once_with(fresh, wait=True)
        self.assertIs(planned[0][1], fresh)
        self.assertEqual(stale.joint_trajectory.points[0].positions, [0])

    def test_persistent_drift_stops_after_five_fresh_attempts(self):
        action = {'group': 'hand', 'file': 'test.pkl'}
        trajectory = self.trajectory('h', 0, .5)
        planned = [(action, trajectory, {'h': .5})]
        group = self.groups['hand']
        group.plan.return_value = True, trajectory, 0, None
        group.get_current_joint_values.return_value = [.0537]
        with patch.object(motion.rospy, 'logwarn'), \
                self.assertRaisesRegex(RuntimeError, 'h drifted.*5 fresh planning attempts'):
            motion.execute_plans(self.groups, planned)
        self.assertEqual(group.plan.call_count, 5)
        group.execute.assert_not_called()

    def test_imported_path_retry_rebuilds_all_waypoints_from_new_feedback(self):
        import hand_path_motion
        action = {'group': 'hand', 'file': 'test.pkl'}
        stale = self.trajectory('h', 0, .5)
        fresh = self.trajectory('h', .0537, .5)
        fresh.joint_trajectory.points.insert(1, JointTrajectoryPoint(positions=[.4], time_from_start=rospy.Duration(.5)))
        group = self.groups['hand']
        group.get_current_joint_values.side_effect = [[.0537], [.054]]
        group.execute.return_value = True
        with patch.object(motion.rospy, 'logwarn'), \
                patch.object(hand_path_motion, 'plan_hand_path', side_effect=[stale, fresh]) as planner:
            motion.execute_plans(self.groups, [(action, stale, {'h': .5})],
                                 robot=self.robot, hand_paths={'test.pkl': {}}, options={})
            self.assertEqual(planner.call_count, 2)
        group.execute.assert_called_once_with(fresh, wait=True)
        self.groups['arm'].execute.assert_not_called()

    def test_rviz_capture_normalizes_only_small_feedback_drift_past_stops(self):
        goal = copy.deepcopy(self.state)
        goal.joint_state.position = [1, 2.00001]
        with patch.object(motion, 'require_simulation'), patch.object(motion.rospy, 'wait_for_message', return_value=goal):
            self.assertEqual(motion.capture(self.robot, self.groups, 'rviz')['hand'], {'h': 2})
            goal.joint_state.position = [1, 2.1]
            with self.assertRaisesRegex(ValueError, 'outside limits'):
                motion.capture(self.robot, self.groups, 'rviz')

    def test_save_check_and_archive_round_trip(self):
        planned = self.plans()
        with tempfile.TemporaryDirectory() as folder:
            run = create_run(folder, task_version=TASK_VERSION, name='custom_test')
            motion.save_sequence(run, self.document, {'planning': {'joint_tolerance': .01}}, planned)
            finish_run(run, True)
            task, loaded = motion.load_recording(run, self.robot, self.groups)
            self.assertEqual(task['tasks'], self.document['tasks'])
            self.assertEqual(len(loaded), 4)
            self.assertTrue(replay_run_choices(folder)[0]['replayable'])
            for group in self.groups.values():
                group.execute.assert_not_called()

    def test_custom_replay_prompts_per_task_and_preserves_action_order(self):
        import arm_replay
        import hand_replay
        import replay
        import sim_contacts
        planned = self.plans()
        task = {**self.document, 'stages': motion.stages(self.document)}
        events = []
        restore = Mock()
        with patch.object(motion, 'load_recording', return_value=(task, planned)), \
                patch.object(sim_contacts, 'disable_replay_collision_checks', return_value=restore), \
                patch.object(replay, 'is_simulation_replay', return_value=True), \
                patch.object(replay, 'simulation_replay_speed', return_value=1), \
                patch.object(arm_replay, 'execute_selected', side_effect=lambda *a, **kw: events.append('arm')), \
                patch.object(hand_replay, 'plan_and_execute_target', side_effect=lambda *a, **kw: events.append('hand')), \
                patch('builtins.input', side_effect=['', 'q']) as prompt:
            motion.replay(Path('custom_test'), self.robot, self.groups, step=True, execute=True)
        self.assertEqual(events, ['hand', 'arm'])
        self.assertEqual(prompt.call_count, 2)
        restore.assert_called_once()
        for group in self.groups.values():
            group.stop.assert_called_once()

    def test_imported_hand_path_plans_and_replays_all_waypoints_without_arm_actions(self):
        import hand_path_motion
        import hand_replay
        import arm_replay
        import replay
        import sim_contacts
        path = {'version': HAND_PATH_VERSION, 'name': 'Imported', 'unit': 'rad',
                'joint_names': ['h'], 'points': [{'positions': [q]} for q in (0, .5, .1)]}
        document = {'version': TASK_VERSION, 'name': 'hand_import', 'tasks': [trajectory_task(path)]}
        trajectory = self.trajectory('h', 0, .1)
        trajectory.joint_trajectory.points.insert(1, JointTrajectoryPoint(positions=[.5], time_from_start=rospy.Duration(.5)))
        options = {'joint_tolerance': .01, 'hand_velocity': .2, 'hand_acceleration': .1}
        with patch.object(hand_path_motion, 'plan_hand_path', return_value=trajectory) as planner:
            planned = motion.plan_sequence(self.robot, self.groups, document, options)
            self.assertEqual(len(planned), 1)
            self.groups['arm'].plan.assert_not_called()
            self.groups['arm'].execute.assert_not_called()
            self.groups['hand'].execute.return_value = True
            motion.execute_plans(self.groups, planned, robot=self.robot,
                                 hand_paths={planned[0][0]['file']: path}, options=options)
            self.assertEqual(planner.call_count, 2)
            self.assertEqual(len(self.groups['hand'].execute.call_args.args[0].joint_trajectory.points), 3)
        with tempfile.TemporaryDirectory() as folder:
            run = create_run(folder, task_version=TASK_VERSION, name='hand_import')
            motion.save_sequence(run, document, {'planning': options}, planned)
            finish_run(run, True)
            saved, loaded = motion.load_recording(run, self.robot, self.groups)
            self.assertEqual(len(loaded), 1)
            with patch.object(motion, 'load_recording', return_value=(saved, loaded)), \
                    patch.object(sim_contacts, 'disable_replay_collision_checks', return_value=Mock()), \
                    patch.object(replay, 'is_simulation_replay', return_value=False), \
                    patch.object(replay, 'simulation_replay_speed', return_value=1), \
                    patch.object(hand_path_motion, 'plan_hand_path', return_value=trajectory) as planner, \
                    patch.object(hand_replay, 'plan_and_execute_target') as endpoint_only, \
                    patch.object(arm_replay, 'execute_selected') as arm:
                motion.replay(run, self.robot, self.groups, execute=True)
                planner.assert_called_once()
                endpoint_only.assert_not_called()
                arm.assert_not_called()
                self.assertEqual(self.groups['hand'].execute.call_args.args[0].joint_trajectory.points[1].positions, [.5])

    def test_explicit_hand_duration_survives_save_and_simulation_replay_speed(self):
        import hand_path_motion
        import replay
        import sim_contacts
        path = {'version': HAND_PATH_VERSION, 'name': 'Five seconds', 'unit': 'rad', 'duration_s': 5,
                'joint_names': ['h'], 'points': [{'positions': [q]} for q in (0, .4, .2)]}
        document = {'version': TASK_VERSION, 'name': 'timed_hand', 'tasks': [trajectory_task(path)]}
        trajectory = self.trajectory('h', 0, .2)
        trajectory.joint_trajectory.points[-1].time_from_start = motion.rospy.Duration(5)
        trajectory.joint_trajectory.points.insert(1, JointTrajectoryPoint(positions=[.4], time_from_start=rospy.Duration(2.5)))
        action = motion.stages(document)[0]['actions'][0]
        planned = [(action, trajectory, {'h': .2})]
        options = {'joint_tolerance': .01, 'hand_velocity': .2, 'hand_acceleration': .1}
        with tempfile.TemporaryDirectory() as folder:
            run = create_run(folder, task_version=TASK_VERSION, name='timed_hand')
            motion.save_sequence(run, document, {'planning': options}, planned)
            finish_run(run, True)
            saved, loaded = motion.load_recording(run, self.robot, self.groups)
            with patch.object(motion, 'load_recording', return_value=(saved, loaded)), \
                    patch.object(sim_contacts, 'disable_replay_collision_checks', return_value=Mock()), \
                    patch.object(replay, 'is_simulation_replay', return_value=True), \
                    patch.object(replay, 'simulation_replay_speed', return_value=3), \
                    patch.object(hand_path_motion, 'plan_hand_path', return_value=trajectory) as planner:
                self.groups['hand'].execute.return_value = True
                motion.replay(run, self.robot, self.groups, execute=True)
                self.assertEqual(planner.call_args.args[2]['duration_s'], 5)
                actual = self.groups['hand'].execute.call_args.args[0]
                self.assertEqual(actual.joint_trajectory.points[-1].time_from_start.to_sec(), 5)
            adjusted = copy.deepcopy(trajectory)
            adjusted.joint_trajectory.points[-1].time_from_start = rospy.Duration.from_sec(5.002)
            with (run/'hand'/action['file']).open('wb') as stream:
                pickle.dump(adjusted, stream)
            _, adjusted_loaded = motion.load_recording(run, self.robot, self.groups)
            self.assertAlmostEqual(adjusted_loaded[0][1].joint_trajectory.points[-1].time_from_start.to_sec(), 5.002)
            broken = copy.deepcopy(trajectory)
            broken.joint_trajectory.points[-1].time_from_start = rospy.Duration(6)
            with (run/'hand'/action['file']).open('wb') as stream:
                pickle.dump(broken, stream)
            with self.assertRaisesRegex(ValueError, 'duration'):
                motion.load_recording(run, self.robot, self.groups)


if __name__ == '__main__':
    unittest.main()
