"""Untimed finger-joint paths shared by task import, planning and replay."""
import copy
import json
import math
from pathlib import Path

HAND_PATH_VERSION = 'hand_trajectory_v1'
HAND_JOINTS = tuple('rh_%sJ%d' % (finger, joint)
                    for finger, joints in (('TH', (5, 4, 2, 1)), ('FF', (4, 3, 2, 1)),
                                           ('MF', (4, 3, 2, 1)), ('RF', (4, 3, 2, 1)))
                    for joint in joints)


def validate_duration(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
        raise ValueError('Trajectory duration_s must be a positive finite number of seconds')
    return value


def duration_margin(requested):
    """Permit at most 10 ms and 0.5% of safe timing variation on replanning."""
    return min(.01, validate_duration(requested)*.005)


def duration_matches(actual, requested):
    return requested-1e-6 <= actual <= requested+duration_margin(requested)+1e-6


def validate_hand_trajectory(document, expected_names=None, bounds=None):
    if not isinstance(document, dict) or document.get('version') != HAND_PATH_VERSION:
        raise ValueError('Expected a ' + HAND_PATH_VERSION + ' file')
    if document.get('unit') != 'rad':
        raise ValueError('Hand trajectory angles must use unit rad')
    if not isinstance(document.get('name'), str) or not document['name'].strip():
        raise ValueError('Hand trajectory needs a name')
    if any(k in document for k in ('arm', 'wrist', 'arm_pose')):
        raise ValueError('Hand trajectories must not contain arm or wrist goals')
    if 'duration_s' in document:
        validate_duration(document['duration_s'])
    result = copy.deepcopy(document)
    names = result.get('joint_names')
    if (not isinstance(names, list) or not names or any(not isinstance(n, str) for n in names)
            or len(names) != len(set(names)) or set(names) != set(expected_names if expected_names is not None else HAND_JOINTS)):
        raise ValueError('Hand trajectory must specify every finger joint exactly once')
    points = result.get('points')
    if not isinstance(points, list) or len(points) < 2:
        raise ValueError('Hand trajectory needs at least two waypoints')
    for point in points:
        q = point.get('positions') if isinstance(point, dict) else None
        if (not isinstance(q, list) or len(q) != len(names) or
                any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in q)):
            raise ValueError('Every waypoint needs a finite angle for every finger joint')
        if set(point) != {'positions'}:
            raise ValueError('These paths are untimed; waypoints contain positions only')
        if bounds is not None:
            for i, name in enumerate(names):
                lo, hi = bounds[name]
                if not lo - 1e-5 <= q[i] <= hi + 1e-5:
                    raise ValueError('Hand path exceeds joint limits: ' + name)
                q[i] = min(hi, max(lo, q[i]))
    return result


def read_hand_trajectory(path, expected_names=None, bounds=None):
    from robot_state_file import unique_object
    document = json.loads(Path(path).read_text(encoding='utf-8-sig'), object_pairs_hook=unique_object)
    return validate_hand_trajectory(document, expected_names, bounds)


def trajectory_task(document):
    task = {'name': document['name'], 'order': 'hand', 'arm_goal_mode': 'joints', 'arm': {},
            'hand': dict(zip(document['joint_names'], document['points'][-1]['positions'])),
            'hand_path': copy.deepcopy(document)}
    if 'duration_s' in document:
        task['duration_s'] = task['hand_path'].pop('duration_s')
    return task


def path_for_task(task):
    path = copy.deepcopy(task['hand_path'])
    path.pop('duration_s', None)
    if 'duration_s' in task:
        path['duration_s'] = validate_duration(task['duration_s'])
    return path


def sequence_hand_paths(sequence, stage_list):
    from custom_trajectory import expanded_tasks, is_loop
    tasks = expanded_tasks(sequence) if any(is_loop(task) for task in sequence['tasks']) else sequence['tasks']
    return {stage['actions'][0]['file']: path_for_task(task)
            for task, stage in zip(tasks, stage_list) if 'hand_path' in task}


def require_waypoints(trajectory, path):
    """Verify that all distinct imported waypoints survive timing and saving."""
    jt = trajectory.joint_trajectory
    indices = [list(jt.joint_names).index(n) for n in path['joint_names']]
    next_index, previous = 0, None
    for point in path['points']:
        q = point['positions']
        if previous is not None and max(abs(a-b) for a, b in zip(q, previous)) <= 1e-9:
            continue
        while next_index < len(jt.points):
            actual = jt.points[next_index].positions
            next_index += 1
            if max(abs(actual[i]-v) for i, v in zip(indices, q)) <= 1e-8:
                break
        else:
            raise ValueError('Trajectory does not preserve the imported finger waypoints')
        previous = q
