"""Plan the live approach, check the complete finger path, and generate timing."""
import copy
import math

import rospy
from moveit_msgs.srv import GetStateValidity
from trajectory_msgs.msg import JointTrajectoryPoint

from hand_trajectory_file import validate_hand_trajectory, require_waypoints, duration_margin
from trajectory_timing import scale_trajectory_speed


def check_path(state, trajectory):
    rospy.wait_for_service('/check_state_validity', timeout=10)
    check = rospy.ServiceProxy('/check_state_validity', GetStateValidity)
    candidate = copy.deepcopy(state)
    js = candidate.joint_state
    jt = trajectory.joint_trajectory
    previous = jt.points[0].positions
    for index, point in enumerate(jt.points):
        count = max(1, math.ceil(max(abs(b-a) for a, b in zip(previous, point.positions))/.03))
        for sample in range(count+1):
            if rospy.is_shutdown():
                raise RuntimeError('Hand path planning interrupted')
            values = dict(zip(jt.joint_names, [a+(b-a)*sample/count for a, b in zip(previous, point.positions)]))
            js.position = [values.get(n, v) for n, v in zip(js.name, state.joint_state.position)]
            reply = check(robot_state=candidate, group_name='right_hand')
            if not reply.valid:
                pairs = sorted({'%s / %s' % (c.contact_body_1, c.contact_body_2) for c in reply.contacts})
                raise RuntimeError('Hand path blocked near waypoint %d: %s' %
                                   (index+1, ', '.join(pairs) or 'invalid robot state'))
        previous = point.positions


def plan_hand_path(robot, group, document, options, state=None):
    names = group.get_active_joints()
    bounds = {name: robot.get_joint(name).bounds() for name in names}
    path = validate_hand_trajectory(document, names, bounds)
    state = copy.deepcopy(state if state is not None else robot.get_current_state())
    group.clear_pose_targets()
    group.set_start_state(state)
    group.set_joint_value_target(dict(zip(path['joint_names'], path['points'][0]['positions'])))
    result = group.plan()
    if isinstance(result, tuple) and not result[0]:
        raise RuntimeError('Cannot plan to the first hand waypoint: ' + path['name'])
    trajectory = copy.deepcopy(result[1] if isinstance(result, tuple) else result)
    if not trajectory or not trajectory.joint_trajectory.points:
        raise RuntimeError('Empty approach to hand path: ' + path['name'])
    jt = trajectory.joint_trajectory
    if set(jt.joint_names) != set(names):
        raise RuntimeError('Hand path approach contains unexpected joints')
    distinct = []
    for point in jt.points:
        if not distinct or max(abs(a-b) for a, b in zip(distinct[-1].positions, point.positions)) > 1e-9:
            distinct.append(point)
    jt.points = distinct
    indices = [path['joint_names'].index(n) for n in jt.joint_names]
    expected_first = [path['points'][0]['positions'][i] for i in indices]
    if max(abs(a-b) for a, b in zip(jt.points[-1].positions, expected_first)) > options['joint_tolerance']+1e-6:
        raise RuntimeError('Hand approach does not reach the first waypoint')
    # Preserve the exact first imported pose as well as every following knot.
    for point in path['points']:
        q = [point['positions'][i] for i in indices]
        if max(abs(a-b) for a, b in zip(jt.points[-1].positions, q)) > 1e-9:
            jt.points.append(JointTrajectoryPoint(positions=q))
    for point in jt.points:
        point.velocities, point.accelerations, point.effort = [], [], []
        point.time_from_start = rospy.Duration(0)
    check_path(state, trajectory)
    timed = group.retime_trajectory(state, trajectory,
        velocity_scaling_factor=options['hand_velocity'],
        acceleration_scaling_factor=options['hand_acceleration'],
        algorithm='iterative_time_parameterization')
    if not timed or not timed.joint_trajectory.points:
        raise RuntimeError('Could not generate timing for hand path: ' + path['name'])
    require_waypoints(timed, path)
    previous = -1.0
    for point in timed.joint_trajectory.points:
        stamp = point.time_from_start.to_sec()
        if not math.isfinite(stamp) or stamp < 0 or stamp <= previous:
            raise RuntimeError('Invalid generated hand trajectory timing')
        previous = stamp
    if 'duration_s' in path:
        requested = path['duration_s']
        if previous > requested+duration_margin(requested)+1e-6:
            raise RuntimeError('Requested hand duration %.3f s is shorter than %.3f s required at the configured speed/acceleration limits. Increase the duration or adjust the hand speed settings.' % (requested, previous))
        if previous > requested:
            rospy.logwarn('Hand duration adjusted from %.6f s to %.6f s to retain safe timing after live replanning.', requested, previous)
            return timed
        if previous > 0:
            timed = scale_trajectory_speed(timed, previous/requested)
        else:
            hold = copy.deepcopy(timed.joint_trajectory.points[-1])
            hold.time_from_start = rospy.Duration.from_sec(requested)
            timed.joint_trajectory.points.append(hold)
    return timed
