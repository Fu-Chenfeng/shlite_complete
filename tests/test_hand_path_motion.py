"""Collision checks, generated timing and preservation of finger waypoints."""
import copy
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'app'))
import rospy
from moveit_msgs.msg import RobotState, RobotTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
import hand_path_motion as motion
from hand_trajectory_file import HAND_PATH_VERSION


class HandPathMotionTest(unittest.TestCase):
    def setUp(self):
        self.robot, self.group = Mock(), Mock()
        self.robot.get_joint.return_value.bounds.return_value = [-2, 2]
        self.group.get_active_joints.return_value = ['h']
        state = RobotState()
        state.joint_state.name, state.joint_state.position = ['a', 'h'], [.7, 0]
        self.robot.get_current_state.return_value = state
        self.path = {'version': HAND_PATH_VERSION, 'name': 'test path', 'unit': 'rad',
                     'joint_names': ['h'], 'points': [{'positions': [q]} for q in (.1, .4, .2)]}
        self.options = {'hand_velocity': .2, 'hand_acceleration': .1, 'joint_tolerance': .01}
        approach = RobotTrajectory()
        approach.joint_trajectory.joint_names = ['h']
        approach.joint_trajectory.points = [JointTrajectoryPoint(positions=[q]) for q in (0, .1)]
        self.group.plan.return_value = True, approach, 0, None
        def retime(state, trajectory, **kwargs):
            result = copy.deepcopy(trajectory)
            for i, point in enumerate(result.joint_trajectory.points):
                point.time_from_start = rospy.Duration(i)
            return result
        self.group.retime_trajectory.side_effect = retime
        self.addCleanup(patch.stopall)
        patch.object(motion.rospy, 'is_shutdown', return_value=False).start()
        patch.object(motion.rospy, 'wait_for_service').start()
        self.check = Mock(return_value=Mock(valid=True))
        patch.object(motion.rospy, 'ServiceProxy', return_value=self.check).start()

    def test_full_path_is_checked_and_timed_without_arm_motion(self):
        result = motion.plan_hand_path(self.robot, self.group, self.path, self.options)
        self.assertEqual([p.positions[0] for p in result.joint_trajectory.points], [0, .1, .4, .2])
        self.assertEqual(list(result.joint_trajectory.joint_names), ['h'])
        self.assertGreater(self.check.call_count, 10)
        self.assertTrue(all(call.kwargs['robot_state'].joint_state.position[0] == .7 for call in self.check.call_args_list))
        self.group.retime_trajectory.assert_called_once()
        self.assertEqual(self.group.retime_trajectory.call_args.kwargs['velocity_scaling_factor'], .2)
        self.group.execute.assert_not_called()

    def test_collision_in_middle_stops_before_timing_or_execution(self):
        self.check.return_value = Mock(valid=False, contacts=[])
        with self.assertRaisesRegex(RuntimeError, 'Hand path blocked'):
            motion.plan_hand_path(self.robot, self.group, self.path, self.options)
        self.group.retime_trajectory.assert_not_called()
        self.group.execute.assert_not_called()

    def test_failed_approach_does_not_execute(self):
        self.group.plan.return_value = False, RobotTrajectory(), 0, None
        with self.assertRaisesRegex(RuntimeError, 'first hand waypoint'):
            motion.plan_hand_path(self.robot, self.group, self.path, self.options)
        self.group.execute.assert_not_called()

    def test_duplicate_approach_points_are_removed_before_timing(self):
        approach = self.group.plan.return_value[1]
        approach.joint_trajectory.points.insert(1, copy.deepcopy(approach.joint_trajectory.points[0]))
        result = motion.plan_hand_path(self.robot, self.group, self.path, self.options)
        self.assertEqual([p.positions[0] for p in result.joint_trajectory.points], [0, .1, .4, .2])

    def test_timing_cannot_discard_intermediate_waypoints(self):
        def omit(state, trajectory, **kwargs):
            trajectory = copy.deepcopy(trajectory)
            del trajectory.joint_trajectory.points[2]
            return trajectory
        self.group.retime_trajectory.side_effect = omit
        with self.assertRaisesRegex(ValueError, 'waypoints'):
            motion.plan_hand_path(self.robot, self.group, self.path, self.options)

    def test_requested_duration_stretches_full_movement_and_keeps_waypoints(self):
        self.path['duration_s'] = 5
        result = motion.plan_hand_path(self.robot, self.group, self.path, self.options)
        self.assertAlmostEqual(result.joint_trajectory.points[-1].time_from_start.to_sec(), 5)
        self.assertEqual([p.positions[0] for p in result.joint_trajectory.points], [0, .1, .4, .2])
        self.assertAlmostEqual(result.joint_trajectory.points[1].time_from_start.to_sec(), 5/3, places=8)
        self.group.execute.assert_not_called()

    def test_duration_shorter_than_generated_limit_is_rejected(self):
        self.path['duration_s'] = 2
        with self.assertRaisesRegex(RuntimeError, 'shorter than'):
            motion.plan_hand_path(self.robot, self.group, self.path, self.options)
        self.group.execute.assert_not_called()

    def test_two_millisecond_replan_variation_keeps_safe_timing(self):
        self.path['duration_s'] = 5.3
        retime = self.group.retime_trajectory.side_effect
        def slightly_longer(state, trajectory, **kwargs):
            result = retime(state, trajectory, **kwargs)
            for point in result.joint_trajectory.points:
                point.time_from_start = rospy.Duration.from_sec(point.time_from_start.to_sec()*5.302/3)
            return result
        self.group.retime_trajectory.side_effect = slightly_longer
        with patch.object(motion.rospy, 'logwarn') as warning:
            result = motion.plan_hand_path(self.robot, self.group, self.path, self.options)
            warning.assert_called_once()
        self.assertAlmostEqual(result.joint_trajectory.points[-1].time_from_start.to_sec(), 5.302, places=8)
        self.group.execute.assert_not_called()

    def test_replan_variation_over_margin_still_stops(self):
        self.path['duration_s'] = 2.98
        with self.assertRaisesRegex(RuntimeError, 'shorter than'):
            motion.plan_hand_path(self.robot, self.group, self.path, self.options)
        self.group.execute.assert_not_called()


if __name__ == '__main__':
    unittest.main()
