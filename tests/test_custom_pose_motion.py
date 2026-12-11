"""Multi-seed IK uses the planned hand state and never executes trajectories."""
import copy
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

import rospy
from moveit_msgs.msg import RobotState, RobotTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'app'))
import custom_pose_motion as motion


class CustomPoseMotionTest(unittest.TestCase):
    def setUp(self):
        self.robot, self.group = Mock(), Mock()
        self.robot.get_joint.return_value.bounds.return_value = [-2*math.pi, 2*math.pi]
        self.group.get_active_joints.return_value = ['a']
        self.group.get_name.return_value = 'right_arm'
        self.group.get_goal_position_tolerance.return_value = .001
        self.group.get_goal_orientation_tolerance.return_value = .001
        self.state = RobotState()
        self.state.joint_state.name, self.state.joint_state.position = ['a', 'h'], [0, .4]
        self.goal = {'frame': 'world', 'link': 'ra_flange',
                     'position': [.3, -.3, .45], 'rpy': [0, .5, 1]}
        self.options = {'approach_ik_attempts': 3, 'approach_ik_timeout': .01,
                        'planning_time': .1, 'planning_attempts': 5, 'joint_tolerance': .01}
        self.solve = Mock(side_effect=lambda request: self.solution(.5))
        self.check = Mock(return_value=Mock(valid=True, contacts=[]))
        self.fk = Mock(return_value=Mock(error_code=Mock(val=1), pose_stamped=[motion.stamped_goal(self.goal)]))
        self.group.plan.side_effect = self.plan
        self.addCleanup(patch.stopall)
        patch.object(motion.rospy, 'is_shutdown', return_value=False).start()
        patch.object(motion.rospy, 'wait_for_service').start()
        patch.object(motion.rospy, 'loginfo').start()
        patch.object(motion.rospy, 'logwarn').start()
        patch.object(motion.rospy, 'ServiceProxy', side_effect=lambda name, _: {
            '/compute_ik': self.solve, '/check_state_validity': self.check, '/compute_fk': self.fk}[name]).start()

    def solution(self, angle=None):
        state = copy.deepcopy(self.state)
        if angle is not None:
            state.joint_state.position[0] = angle
        return Mock(error_code=Mock(val=1 if angle is not None else -31), solution=state)

    def plan(self):
        trajectory = RobotTrajectory()
        trajectory.joint_trajectory.joint_names = ['a']
        target = self.group.set_joint_value_target.call_args.args[0]['a']
        trajectory.joint_trajectory.points = [
            JointTrajectoryPoint(positions=[self.state.joint_state.position[0]], time_from_start=rospy.Duration(0)),
            JointTrajectoryPoint(positions=[target], time_from_start=rospy.Duration(1))]
        return True, trajectory, 0, Mock(val=1)

    def run_plan(self):
        return motion.plan_pose_goal(self.robot, self.group, self.goal, self.state, self.options, 'Scissors')

    def test_different_arm_seeds_preserve_preceding_hand_pose_and_target(self):
        original_state, original_goal = copy.deepcopy(self.state), copy.deepcopy(self.goal)
        self.run_plan()
        requests = [call.args[0].ik_request for call in self.solve.call_args_list]
        self.assertEqual(len(requests), 3)
        self.assertEqual(requests[0].robot_state.joint_state.position, [0, .4])
        self.assertNotEqual(requests[1].robot_state.joint_state.position[0], requests[2].robot_state.joint_state.position[0])
        self.assertTrue(all(r.robot_state.joint_state.position[1] == .4 for r in requests))
        self.assertTrue(all(r.group_name == 'right_arm' and r.ik_link_name == 'ra_flange' for r in requests))
        self.assertEqual(self.goal, original_goal)
        self.assertEqual(self.state, original_state)
        self.group.execute.assert_not_called()
        self.group.set_pose_target.assert_not_called()

    def test_failed_ik_and_colliding_branch_are_skipped(self):
        self.solve.side_effect = [self.solution(), self.solution(.5), self.solution(1)]
        contact = Mock(contact_body_1='camera', contact_body_2='wrist')
        self.check.side_effect = lambda robot_state, group_name: Mock(
            valid=robot_state.joint_state.position[0] > .9, contacts=[contact])
        result = self.run_plan()
        self.assertEqual(result.joint_trajectory.points[-1].positions, [1])
        self.assertTrue(all(call.kwargs['group_name'] == '' for call in self.check.call_args_list))
        self.group.plan.assert_called_once()

    def test_equivalent_angles_are_deduplicated_and_nearest_wrap_is_used(self):
        self.state.joint_state.position[0] = 3
        self.solve.side_effect = [self.solution(-3), self.solution(-3+2*math.pi), self.solution(-3)]
        self.run_plan()
        self.assertAlmostEqual(self.group.set_joint_value_target.call_args.args[0]['a'], -3+2*math.pi)
        self.group.plan.assert_called_once()
        self.assertEqual(self.check.call_count, 2)  # One distinct goal plus its planned endpoint.

    def test_failed_path_tries_another_valid_ik_goal(self):
        self.solve.side_effect = [self.solution(.5), self.solution(1), self.solution(1)]
        calls = []
        def plan():
            calls.append(self.group.set_joint_value_target.call_args.args[0]['a'])
            return (False, RobotTrajectory(), 0, Mock(val=-1)) if len(calls) == 1 else self.plan()
        self.group.plan.side_effect = plan
        self.run_plan()
        self.assertEqual(calls, [.5, 1])

    def test_fk_rejects_a_plan_that_misses_the_cartesian_goal(self):
        self.solve.side_effect = [self.solution(.5), self.solution(1), self.solution(1)]
        wrong = motion.stamped_goal(self.goal)
        wrong.pose.position.z += .01
        self.fk.side_effect = [Mock(error_code=Mock(val=1), pose_stamped=[wrong]),
                               Mock(error_code=Mock(val=1), pose_stamped=[motion.stamped_goal(self.goal)])]
        result = self.run_plan()
        self.assertEqual(result.joint_trajectory.points[-1].positions, [1])
        self.assertEqual(self.group.plan.call_count, 2)

    def test_no_collision_free_goal_reports_contacts_without_planning(self):
        contact = Mock(contact_body_1='camera', contact_body_2='wrist')
        self.check.return_value = Mock(valid=False, contacts=[contact])
        with self.assertRaisesRegex(RuntimeError, '3 IK seeds.*camera / wrist'):
            self.run_plan()
        self.group.plan.assert_not_called()
        self.group.execute.assert_not_called()

    def test_failed_paths_restore_settings_and_never_execute(self):
        self.group.plan.side_effect = None
        self.group.plan.return_value = False, RobotTrajectory(), 0, Mock(val=-1)
        with self.assertRaisesRegex(RuntimeError, 'could not plan a path'):
            self.run_plan()
        self.assertEqual(self.group.set_planning_time.call_args.args, (.1,))
        self.assertEqual(self.group.set_goal_joint_tolerance.call_args.args, (.01,))
        self.assertEqual(self.group.set_num_planning_attempts.call_args.args, (5,))
        self.group.execute.assert_not_called()

    def test_shutdown_stops_seed_search(self):
        with patch.object(motion.rospy, 'is_shutdown', return_value=True):
            with self.assertRaisesRegex(RuntimeError, 'interrupted'):
                self.run_plan()
        self.solve.assert_not_called()


if __name__ == '__main__':
    unittest.main()
