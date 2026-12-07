#!/usr/bin/env python3
"""Capture RViz goals; plan, execute, save and replay custom joint sequences."""
import argparse
import copy
import json
import math
import os
from pathlib import Path
import pickle
import sys

import moveit_commander
import rospy
from moveit_msgs.msg import RobotState

from custom_trajectory import TASK_VERSION, RVIZ_GOAL_TOPIC, ARM_TIP_LINK, load_task, stages, validate_sequence, compile_loops
from joint_targets import target_for_group
from project_config import load_config
from trajectory_store import archive_root, create_run, finish_run
from hand_trajectory_file import validate_hand_trajectory, sequence_hand_paths, require_waypoints, path_for_task, duration_matches

EXECUTION_START_TOLERANCE = 0.03
LIVE_PLAN_ATTEMPTS = 5


def require_simulation():
    if os.environ.get('SESSION_MODE') != 'sim' or not rospy.get_param('/use_sim_time', False):
        raise RuntimeError('Custom trajectory creation is available only in simulation')


def arm_pose(state):
    from moveit_msgs.srv import GetPositionFK, GetPositionFKRequest
    from moveit_msgs.msg import MoveItErrorCodes
    from tf.transformations import euler_from_quaternion
    request = GetPositionFKRequest()
    request.header.frame_id = 'world'
    request.fk_link_names = [ARM_TIP_LINK]
    request.robot_state = state
    rospy.wait_for_service('/compute_fk', timeout=5)
    reply = rospy.ServiceProxy('/compute_fk', GetPositionFK)(request)
    if reply.error_code.val != MoveItErrorCodes.SUCCESS or len(reply.pose_stamped) != 1:
        raise RuntimeError('Could not read the current arm flange pose')
    pose = reply.pose_stamped[0].pose
    q = pose.orientation
    return {'frame': 'world', 'link': ARM_TIP_LINK,
            'position': [pose.position.x, pose.position.y, pose.position.z],
            'rpy': list(euler_from_quaternion([q.x, q.y, q.z, q.w]))}


def capture(robot, groups, source):
    require_simulation()
    if source == 'rviz':
        try:
            state = rospy.wait_for_message(RVIZ_GOAL_TOPIC, RobotState, timeout=5)
        except rospy.ROSException as exc:
            raise RuntimeError('No RViz goal received. Restart simulation to load the custom trajectory RViz bridge, '
                               'and enable the MotionPlanning display.') from exc
    else:
        state = robot.get_current_state()
    js = state.joint_state
    if len(js.name) != len(js.position) or len(set(js.name)) != len(js.name):
        raise ValueError('Robot state has incomplete or duplicate joints')
    values = dict(zip(js.name, js.position))
    result = {'source': source, 'bounds': {}}
    for backend, group in groups.items():
        names = group.get_active_joints()
        if not set(names).issubset(values):
            raise ValueError('Robot state is missing %s joints' % backend)
        requested = {name: values[name] for name in names}
        # RViz's unedited joints also inherit Gazebo feedback, which can drift
        # just beyond a mechanical stop. Normalize this small simulation noise.
        for name, value in requested.items():
            lo, hi = robot.get_joint(name).bounds()
            if math.isfinite(value) and lo - .01 <= value <= hi + .01:
                requested[name] = min(hi, max(lo, value))
            result['bounds'][name] = [lo, hi]
        result[backend] = target_for_group(robot, group, requested)
    result['arm_pose'] = arm_pose(state)
    return result


def endpoint(state, trajectory):
    result = copy.deepcopy(state)
    jt = trajectory.joint_trajectory
    values = dict(zip(jt.joint_names, jt.points[-1].positions))
    js = result.joint_state
    js.position = [values.get(n, v) for n, v in zip(js.name, js.position)]
    return result


def configure_groups(groups, options):
    for backend, group in groups.items():
        group.set_planning_time(options['planning_time'])
        group.set_num_planning_attempts(options['planning_attempts'])
        group.set_max_velocity_scaling_factor(options[backend + '_velocity'])
        group.set_max_acceleration_scaling_factor(options[backend + '_acceleration'])
        group.set_goal_joint_tolerance(options['joint_tolerance'])


def plan_sequence(robot, groups, sequence, options=None):
    compile_loops(sequence)
    # Validate every angle before any planning or execution.
    for task in sequence['tasks']:
        if 'hand_path' in task:
            names = groups['hand'].get_active_joints()
            task['hand_path'] = validate_hand_trajectory(task['hand_path'], names,
                {name: robot.get_joint(name).bounds() for name in names})
            task['hand'] = dict(zip(task['hand_path']['joint_names'], task['hand_path']['points'][-1]['positions']))
        for backend, group in groups.items():
            if backend == 'arm' and task['order'] == 'hand':
                continue
            target_for_group(robot, group, task[backend])
    state = robot.get_current_state()
    planned = []
    for task, stage in zip(sequence['tasks'], stages(sequence)):
        for action in stage['actions']:
            if rospy.is_shutdown():
                raise RuntimeError('Custom planning interrupted')
            backend = action['group']
            group = groups[backend]
            group.clear_pose_targets()
            group.set_start_state(state)
            if backend == 'hand' and 'hand_path' in task:
                from hand_path_motion import plan_hand_path
                trajectory = plan_hand_path(robot, group, path_for_task(task),
                                            options or load_config()['planning'], state=state)
                planned.append((action, trajectory, task[backend]))
                state = endpoint(state, trajectory)
                continue
            if backend == 'arm' and task.get('arm_goal_mode') == 'pose':
                from geometry_msgs.msg import PoseStamped
                from tf.transformations import quaternion_from_euler
                goal = task['arm_pose']
                pose = PoseStamped()
                pose.header.frame_id = goal['frame']
                pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = goal['position']
                q = quaternion_from_euler(*goal['rpy'])
                pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z, pose.pose.orientation.w = q
                group.set_pose_target(pose, goal['link'])
            else:
                group.set_joint_value_target(task[backend])
            rospy.loginfo('Planning %s: %s', stage['name'], backend)
            result = group.plan()
            if isinstance(result, tuple) and not result[0]:
                raise RuntimeError('Planning failed for %s (%s); no motion started' % (task['name'], backend))
            trajectory = result[1] if isinstance(result, tuple) else result
            if not trajectory or not trajectory.joint_trajectory.points:
                raise RuntimeError('Empty plan for %s (%s); no motion started' % (task['name'], backend))
            if backend == 'arm' and task.get('arm_goal_mode') == 'pose':
                jt = trajectory.joint_trajectory
                task['arm'] = target_for_group(robot, group, dict(zip(jt.joint_names, jt.points[-1].positions)))
            planned.append((action, trajectory, task[backend]))
            state = endpoint(state, trajectory)
    return planned


def checked_live_plan(group, planner, label):
    """Retry a stale plan from fresh feedback; never relax the start check."""
    for attempt in range(1, LIVE_PLAN_ATTEMPTS+1):
        if rospy.is_shutdown():
            raise RuntimeError('Custom execution interrupted')
        trajectory = planner()
        if not trajectory or not trajectory.joint_trajectory.points:
            raise RuntimeError('Empty plan from live state: ' + label)
        jt = trajectory.joint_trajectory
        names, values = group.get_active_joints(), group.get_current_joint_values()
        if len(names) != len(values) or any(not math.isfinite(v) for v in values):
            raise RuntimeError('Incomplete live joint feedback: ' + label)
        current = dict(zip(names, values))
        if not set(jt.joint_names).issubset(current):
            raise RuntimeError('Missing live joints for: ' + label)
        errors = {n: abs(current[n]-v) for n, v in zip(jt.joint_names, jt.points[0].positions)}
        joint = max(errors, key=errors.get)
        error = errors[joint]
        if error <= EXECUTION_START_TOLERANCE:
            return trajectory
        if attempt == LIVE_PLAN_ATTEMPTS:
            raise RuntimeError('Robot moved while planning %s: %s drifted %.6f rad (limit 0.03 rad) after %d fresh planning attempts.' %
                               (label, joint, error, attempt))
        rospy.logwarn('%s: %s drifted %.6f rad while planning; replanning from fresh state (%d/%d).',
                      label, joint, error, attempt+1, LIVE_PLAN_ATTEMPTS)
        group.stop()
        group.clear_pose_targets()


def execute_plans(groups, planned, robot=None, hand_paths=None, options=None):
    # The complete sequence has already passed planning. Refresh each segment
    # after previous movements, preserving its validated joint endpoint.
    for index, (action, _, target) in enumerate(planned):
        if rospy.is_shutdown():
            raise RuntimeError('Custom execution interrupted')
        group = groups[action['group']]
        try:
            rospy.loginfo('Planning from live state: %s', action['file'])
            def planner():
                if action['file'] in (hand_paths or {}):
                    from hand_path_motion import plan_hand_path
                    trajectory = plan_hand_path(robot, group, hand_paths[action['file']], options)
                else:
                    group.clear_pose_targets()
                    group.set_start_state_to_current_state()
                    group.set_joint_value_target(target)
                    result = group.plan()
                    if isinstance(result, tuple) and not result[0]:
                        raise RuntimeError('Planning from live state failed: ' + action['file'])
                    trajectory = result[1] if isinstance(result, tuple) else result
                # Archive each refreshed attempt, including on a later failure.
                planned[index] = (action, trajectory, target)
                return trajectory
            trajectory = checked_live_plan(group, planner, action['file'])
            jt = trajectory.joint_trajectory
            if rospy.is_shutdown():
                raise RuntimeError('Custom execution interrupted')
            rospy.loginfo('Executing %s', action['file'])
            jt.header.stamp = rospy.Time(0)
            if not group.execute(trajectory, wait=True):
                raise RuntimeError('Execution failed: ' + action['file'])
        finally:
            group.stop()
            group.clear_pose_targets()


def save_sequence(run, sequence, config, planned):
    task = compile_loops(copy.deepcopy(sequence))
    task.update(stages=stages(sequence), planning=copy.deepcopy(config['planning']))
    (run / 'task.json').write_text(json.dumps(task, indent=2) + '\n')
    for action, trajectory, target in planned:
        with (run / action['group'] / action['file']).open('wb') as stream:
            pickle.dump(trajectory, stream)
        if 'target' in action:
            with (run / 'hand' / action['target']).open('wb') as stream:
                pickle.dump(target, stream)


def load_recording(run, robot, groups):
    task = load_task(run)
    planned = []
    for item, stage in zip(task['tasks'], task['stages']):
        for action in stage['actions']:
            backend = action['group']
            target = target_for_group(robot, groups[backend], item[backend])
            with (run / backend / action['file']).open('rb') as stream:
                trajectory = pickle.load(stream)
            jt = trajectory.joint_trajectory
            names = list(jt.joint_names)
            if not names or len(names) != len(set(names)) or set(names) != set(target) or not jt.points:
                raise ValueError('Saved custom joints/path do not match ' + action['file'])
            previous = -1
            for point in jt.points:
                stamp = point.time_from_start.to_sec()
                if (len(point.positions) != len(names) or not all(math.isfinite(v) for v in point.positions)
                        or not math.isfinite(stamp) or stamp < 0 or stamp < previous):
                    raise ValueError('Invalid custom trajectory: ' + action['file'])
                previous = stamp
            if any(abs(target[n] - v) > task['planning']['joint_tolerance'] + 1e-6
                   for n, v in zip(names, jt.points[-1].positions)):
                raise ValueError('Saved custom path does not reach target: ' + action['file'])
            if 'hand_path' in item:
                require_waypoints(trajectory, item['hand_path'])
                if 'duration_s' in item and not duration_matches(jt.points[-1].time_from_start.to_sec(), item['duration_s']):
                    raise ValueError('Saved hand path duration does not match its task: ' + action['file'])
            if 'target' in action:
                with (run / 'hand' / action['target']).open('rb') as stream:
                    if target_for_group(robot, groups['hand'], pickle.load(stream)) != target:
                        raise ValueError('Custom hand target does not match its task')
            planned.append((action, trajectory, target))
    return task, planned


def replay(run, robot, groups, step=False, execute=False):
    import arm_replay
    import hand_replay
    from replay import is_simulation_replay, simulation_replay_speed
    from sim_contacts import disable_replay_collision_checks
    task, planned = load_recording(run, robot, groups)
    print('Custom trajectory checked: %s (%d tasks).' % (run.name, len(task['tasks'])), flush=True)
    if not execute:
        return
    restore = disable_replay_collision_checks(robot, protect_table=not is_simulation_replay())
    try:
        speed = simulation_replay_speed()
        position = 0
        for number, stage in enumerate(task['stages'], 1):
            label = 'Task %d/%d: %s' % (number, len(task['stages']), stage['name'])
            item = task['tasks'][number-1]
            if step and input('Enter to execute %s (q to quit): ' % label).strip().lower() == 'q':
                return
            rospy.loginfo(label)
            for _ in stage['actions']:
                if rospy.is_shutdown():
                    raise RuntimeError('ROS shut down; sequence stopped')
                action, trajectory, target = planned[position]
                position += 1
                filename = action['file']
                if action['group'] == 'arm':
                    trajectory.joint_trajectory.header.stamp = rospy.Time(0)
                    arm_replay.execute_selected(groups['arm'], robot, {filename: trajectory}, filename, True,
                                                speed=speed, check_collisions=not is_simulation_replay())
                elif 'hand_path' in item:
                    from hand_path_motion import plan_hand_path
                    from trajectory_timing import scale_trajectory_speed
                    trajectory = checked_live_plan(groups['hand'],
                        lambda: plan_hand_path(robot, groups['hand'], path_for_task(item), task['planning']), filename)
                    trajectory.joint_trajectory.header.stamp = rospy.Time(0)
                    replay_speed = 1.0 if 'duration_s' in item else speed
                    if not groups['hand'].execute(scale_trajectory_speed(trajectory, replay_speed), wait=True):
                        raise RuntimeError('Imported hand path execution failed: ' + filename)
                    groups['hand'].stop()
                else:
                    hand_replay.plan_and_execute_target(groups['hand'], robot, target, filename, speed=speed)
    finally:
        try:
            for group in groups.values():
                group.stop()
        finally:
            restore()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('command', choices=('capture', 'plan'))
    parser.add_argument('--source', choices=('current', 'rviz'), default='rviz')
    parser.add_argument('--sequence')
    parser.add_argument('--execute', action='store_true')
    args = parser.parse_args(rospy.myargv()[1:])
    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node('custom_trajectory', anonymous=True)
    run, successful = None, False
    try:
        require_simulation()
        robot = moveit_commander.RobotCommander()
        groups = {n: moveit_commander.MoveGroupCommander('right_' + n) for n in ('arm', 'hand')}
        if args.command == 'capture':
            # roscpp also writes to stdout. Emit the entire JSON record in one
            # write with its own line boundary so its buffered logs cannot split it.
            record = '\nCUSTOM_STATE_JSON=' + json.dumps(capture(robot, groups, args.source)) + '\n'
            os.write(sys.stdout.fileno(), record.encode())
            return
        if not args.sequence:
            raise ValueError('Provide --sequence PATH')
        sequence = validate_sequence(json.loads(Path(args.sequence).read_text()))
        config = load_config()
        configure_groups(groups, config['planning'])
        planned = plan_sequence(robot, groups, sequence, config['planning'])
        run = create_run(archive_root(), source=TASK_VERSION, task_version=TASK_VERSION, name=sequence['name'])
        save_sequence(run, sequence, config, planned)
        if args.execute:
            try:
                execute_plans(groups, planned, robot=robot,
                              hand_paths=sequence_hand_paths(sequence, stages(sequence)), options=config['planning'])
            finally:
                save_sequence(run, sequence, config, planned)
        successful = True
        rospy.loginfo('Custom trajectory saved: %s', run)
    finally:
        try:
            if run is not None:
                finish_run(run, successful)
        finally:
            moveit_commander.roscpp_shutdown()


if __name__ == '__main__':
    main()
