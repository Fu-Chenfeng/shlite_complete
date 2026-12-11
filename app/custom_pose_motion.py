"""Resolve Cartesian arm goals with distinct IK seeds and checked joint paths."""
import copy
import math
import random
import time

import rospy
from geometry_msgs.msg import PoseStamped
from moveit_msgs.srv import (GetPositionFK, GetPositionFKRequest, GetPositionIK,
                            GetPositionIKRequest, GetStateValidity)
from tf.transformations import quaternion_from_euler

from custom_trajectory import validate_arm_pose
from joint_targets import target_for_group

CANDIDATE_PLAN_SECONDS = 5.0


def stamped_goal(goal):
    validate_arm_pose(goal)
    pose = PoseStamped()
    pose.header.frame_id = goal['frame']
    pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = goal['position']
    q = quaternion_from_euler(*goal['rpy'])
    pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z, pose.pose.orientation.w = q
    return pose


def state_with_target(state, target):
    result = copy.deepcopy(state)
    js = result.joint_state
    js.position = [target.get(n, q) for n, q in zip(js.name, js.position)]
    return result


def matches_pose(fk, state, goal, position_tolerance, orientation_tolerance):
    request = GetPositionFKRequest()
    request.header.frame_id = goal['frame']
    request.fk_link_names = [goal['link']]
    request.robot_state = state
    reply = fk(request)
    if reply.error_code.val != 1 or len(reply.pose_stamped) != 1:
        return False
    pose = reply.pose_stamped[0].pose
    position = (pose.position.x, pose.position.y, pose.position.z)
    if not all(math.isfinite(v) for v in position):
        return False
    error = math.sqrt(sum((a-b)**2 for a, b in zip(position, goal['position'])))
    q = pose.orientation
    actual = (q.x, q.y, q.z, q.w)
    norm = math.sqrt(sum(v*v for v in actual))
    if not math.isfinite(norm) or norm <= 0:
        return False
    expected = quaternion_from_euler(*goal['rpy'])
    dot = abs(sum(a*b/norm for a, b in zip(actual, expected)))
    angle = 2*math.acos(min(1.0, dot))
    return error <= position_tolerance and angle <= orientation_tolerance


def plan_pose_goal(robot, group, goal, state, options, label):
    """Keep the other joints at the preceding planned endpoint during IK checks."""
    pose = stamped_goal(goal)
    attempts = options.get('approach_ik_attempts', 64)
    timeout = options.get('approach_ik_timeout', .1)
    planning_time = options.get('planning_time', 60.0)
    joint_tolerance = options.get('joint_tolerance', .01)
    names = list(group.get_active_joints())
    current = dict(zip(state.joint_state.name, state.joint_state.position))
    if not set(names).issubset(current):
        raise ValueError('Missing arm joints in the starting state')
    bounds = {n: robot.get_joint(n).bounds() for n in names}
    rospy.loginfo('%s: searching %d IK seeds (%.3f s per seed)', label, attempts, timeout)
    for service in ('/compute_ik', '/check_state_validity', '/compute_fk'):
        rospy.wait_for_service(service, timeout=10)
    solve = rospy.ServiceProxy('/compute_ik', GetPositionIK)
    check = rospy.ServiceProxy('/check_state_validity', GetStateValidity)
    fk = rospy.ServiceProxy('/compute_fk', GetPositionFK)
    rng = random.Random(1211)
    seen, candidates, pairs = [], [], set()
    for attempt in range(attempts):
        if rospy.is_shutdown():
            raise RuntimeError('Custom arm IK search interrupted')
        if attempt == 0 or (attempt+1) % 8 == 0 or attempt+1 == attempts:
            rospy.loginfo('%s: IK seed %d/%d; %d collision-free goals so far',
                          label, attempt+1, attempts, len(candidates))
        request = GetPositionIKRequest()
        ik = request.ik_request
        ik.group_name, ik.ik_link_name = group.get_name(), goal['link']
        ik.robot_state = copy.deepcopy(state)
        if attempt:
            seed = {n: rng.uniform(max(lo, -math.pi), min(hi, math.pi))
                    for n, (lo, hi) in bounds.items()}
            ik.robot_state = state_with_target(state, seed)
        ik.pose_stamped = pose
        ik.timeout = rospy.Duration.from_sec(timeout)
        # Check the returned whole-robot state explicitly rather than hiding
        # collision failures inside the IK solver's callback.
        ik.avoid_collisions = False
        reply = solve(request)
        if reply.error_code.val != 1:
            continue
        values = dict(zip(reply.solution.joint_state.name, reply.solution.joint_state.position))
        if not set(names).issubset(values) or not all(math.isfinite(values[n]) for n in names):
            continue
        target = {}
        for name in names:
            lo, hi = bounds[name]
            equivalents = [values[name]+2*math.pi*k for k in range(-2, 3)
                           if lo <= values[name]+2*math.pi*k <= hi]
            if not equivalents:
                break
            target[name] = min(equivalents, key=lambda v: abs(v-current[name]))
        if len(target) != len(names):
            continue
        target_for_group(robot, group, target)
        if any(max(abs(math.atan2(math.sin(target[n]-old[n]), math.cos(target[n]-old[n])))
                   for n in names) < .01 for old in seen):
            continue
        seen.append(target)
        validity = check(robot_state=state_with_target(state, target), group_name='')
        if validity.valid:
            candidates.append(target)
        else:
            pairs.update('%s / %s' % (c.contact_body_1, c.contact_body_2) for c in validity.contacts)
    candidates.sort(key=lambda target: sum((target[n]-current[n])**2 for n in names))
    rospy.loginfo('%s: %d IK seeds, %d distinct solutions, %d collision-free goals',
                  label, attempts, len(seen), len(candidates))
    if not candidates:
        detail = ', '.join(sorted(pairs)) or 'no valid IK solution'
        raise RuntimeError('%s: no collision-free goal after %d IK seeds: %s; no motion started' %
                           (label, attempts, detail))
    position_tolerance = group.get_goal_position_tolerance()
    orientation_tolerance = group.get_goal_orientation_tolerance()
    deadline = time.monotonic()+planning_time
    max_plans = max(len(candidates), math.ceil(planning_time/CANDIDATE_PLAN_SECONDS))
    try:
        # A loose joint tolerance would turn an accurate IK solution into an
        # inaccurate Cartesian endpoint. Verify FK after every successful plan.
        group.set_goal_joint_tolerance(min(joint_tolerance, 1e-5))
        group.set_num_planning_attempts(1)
        for attempt in range(max_plans):
            if rospy.is_shutdown():
                raise RuntimeError('Custom arm path planning interrupted')
            remaining = deadline-time.monotonic()
            if remaining <= 0:
                break
            index = attempt % len(candidates)
            target = candidates[index]
            group.clear_pose_targets()
            group.set_start_state(copy.deepcopy(state))
            group.set_joint_value_target(target)
            seconds = min(CANDIDATE_PLAN_SECONDS, remaining)
            group.set_planning_time(seconds)
            rospy.loginfo('%s: planning IK goal %d/%d, path attempt %d (up to %.1f s)',
                          label, index+1, len(candidates), attempt+1, seconds)
            reply = group.plan()
            trajectory = reply[1] if isinstance(reply, tuple) else reply
            if isinstance(reply, tuple) and not reply[0]:
                rospy.logwarn('%s: path to IK goal %d failed; trying another goal', label, index+1)
                continue
            if not trajectory or not trajectory.joint_trajectory.points:
                continue
            jt = trajectory.joint_trajectory
            if set(jt.joint_names) != set(names):
                raise RuntimeError('Custom arm path contains unexpected joints')
            endpoint = target_for_group(robot, group, dict(zip(jt.joint_names, jt.points[-1].positions)))
            actual_state = state_with_target(state, endpoint)
            if not matches_pose(fk, actual_state, goal, position_tolerance, orientation_tolerance):
                rospy.logwarn('%s: IK goal %d path misses the requested Cartesian tolerance', label, index+1)
                continue
            if not check(robot_state=actual_state, group_name='').valid:
                rospy.logwarn('%s: IK goal %d path ends in collision', label, index+1)
                continue
            rospy.loginfo('%s: successful path to IK goal %d/%d (%d points)',
                          label, index+1, len(candidates), len(jt.points))
            return trajectory
    finally:
        group.set_planning_time(planning_time)
        group.set_goal_joint_tolerance(joint_tolerance)
        group.set_num_planning_attempts(options.get('planning_attempts', 5))
    raise RuntimeError('%s: could not plan a path to %d collision-free IK goals; no motion started' %
                       (label, len(candidates)))
