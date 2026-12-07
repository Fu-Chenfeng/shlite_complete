"""ROS-free custom sequence model and recording contract (angles in radians)."""
import copy
from datetime import datetime
import json
import math
from pathlib import Path

from trajectory_store import TOKYO, RUN_NAME

TASK_VERSION = 'custom_v1'
RVIZ_GOAL_TOPIC = '/custom_trajectory/rviz_goal'
ARM_TIP_LINK = 'ra_flange'
MAX_EXPANDED_TASKS = 10000
MAX_LOOP_DEPTH = 10


def is_loop(item):
    return isinstance(item, dict) and item.get('type') == 'loop'


def expanded_tasks(sequence):
    """Compile nested loops to independent task occurrences in execution order."""
    result = []
    def visit(items, context=(), depth=0):
        if depth > MAX_LOOP_DEPTH:
            raise ValueError('Loops may be nested at most %d levels' % MAX_LOOP_DEPTH)
        for item in items:
            if is_loop(item):
                repeat = item.get('repeat')
                if type(repeat) is not int or not 1 <= repeat <= 1000:
                    raise ValueError('Loop repeat count must be an integer from 1 to 1000')
                children = item.get('tasks')
                if not isinstance(children, list) or not children:
                    raise ValueError('Add at least one subtask to ' + str(item.get('name', 'the loop')))
                for iteration in range(1, repeat+1):
                    visit(children, context+('%s [%d/%d]' % (item['name'], iteration, repeat),), depth+1)
            else:
                if len(result) >= MAX_EXPANDED_TASKS:
                    raise ValueError('Sequence exceeds %d task executions; reduce loop counts' % MAX_EXPANDED_TASKS)
                task = copy.deepcopy(item)
                if context:
                    task['name'] = ' / '.join((*context, task['name']))
                result.append(task)
    visit(sequence['tasks'])
    return result


def compile_loops(sequence):
    """Keep the editable loop tree while resolving each execution independently."""
    validate_sequence(sequence)
    if any(is_loop(task) for task in sequence['tasks']):
        structure = copy.deepcopy(sequence['tasks'])
        sequence['tasks'] = expanded_tasks(sequence)
        sequence['loop_structure'] = structure
    return sequence


def validate_arm_pose(pose):
    if not isinstance(pose, dict) or pose.get('frame') != 'world' or pose.get('link') != ARM_TIP_LINK:
        raise ValueError('Arm pose must describe ra_flange in the world frame')
    for key in ('position', 'rpy'):
        values = pose.get(key)
        if (not isinstance(values, list) or len(values) != 3 or
                any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in values)):
            raise ValueError('Arm pose needs three finite values for ' + key)
    return pose


def default_name(now=None):
    return (now or datetime.now(TOKYO)).astimezone(TOKYO).strftime('custom_%Y-%m-%d_%H-%M-%S')


def validate_sequence(sequence, allow_empty=False):
    if not isinstance(sequence, dict) or sequence.get('version') != TASK_VERSION:
        raise ValueError('Unsupported custom trajectory format')
    name = sequence.get('name')
    if not isinstance(name, str) or not RUN_NAME.fullmatch(name) or name == 'latest':
        raise ValueError('Enter a trajectory name using letters, numbers, spaces, _, -, . or parentheses')
    tasks = sequence.get('tasks')
    if not isinstance(tasks, list) or (not tasks and not allow_empty):
        raise ValueError('Add at least one task to the sequence')
    expected = {}
    leaves = []
    def visit(items, depth=0):
        if depth > MAX_LOOP_DEPTH:
            raise ValueError('Loops may be nested at most %d levels' % MAX_LOOP_DEPTH)
        count = 0
        for item in items:
            if not isinstance(item, dict) or not isinstance(item.get('name'), str) or not item['name'].strip():
                raise ValueError('Every task and loop needs a name')
            if is_loop(item):
                repeat = item.get('repeat')
                if type(repeat) is not int or not 1 <= repeat <= 1000:
                    raise ValueError('Loop repeat count must be an integer from 1 to 1000')
                children = item.get('tasks')
                if not isinstance(children, list) or (not children and not allow_empty):
                    raise ValueError('Add at least one subtask to ' + item['name'])
                if any(key in item for key in ('arm', 'hand', 'arm_pose', 'hand_path', 'order')):
                    raise ValueError('A loop contains subtasks, not a motion goal')
                count += repeat*visit(children, depth+1)
            else:
                if item.get('type', 'task') != 'task':
                    raise ValueError('Unknown task type')
                leaves.append(item)
                count += 1
            if count > MAX_EXPANDED_TASKS:
                raise ValueError('Sequence exceeds %d task executions; reduce loop counts' % MAX_EXPANDED_TASKS)
        return count
    visit(tasks)
    for index, task in enumerate(leaves, 1):
        if not isinstance(task, dict) or not isinstance(task.get('name'), str) or not task['name'].strip():
            raise ValueError('Task %d needs a name' % index)
        if task.get('order') not in ('arm_hand', 'hand_arm', 'hand'):
            raise ValueError('Task %d needs an arm/hand motion order' % index)
        if task.get('arm_goal_mode', 'joints') not in ('joints', 'pose'):
            raise ValueError('Unknown arm goal mode')
        if task.get('arm_goal_mode') == 'pose':
            validate_arm_pose(task.get('arm_pose'))
        if task.get('order') == 'hand' and (task.get('arm') or task.get('arm_pose') or task.get('arm_goal_mode', 'joints') != 'joints'):
            raise ValueError('Hand-only tasks must not contain an arm or wrist goal')
        names = {}
        for group in ('arm', 'hand'):
            joints = task.get(group)
            if not isinstance(joints, dict) or (not joints and (group == 'hand' or task['order'] != 'hand')):
                raise ValueError('Task %d needs complete %s joint angles' % (index, group))
            for joint, angle in joints.items():
                if (not isinstance(joint, str) or not joint or isinstance(angle, bool)
                        or not isinstance(angle, (int, float)) or not math.isfinite(angle)):
                    raise ValueError('Invalid joint angle in task %d' % index)
            names[group] = set(joints)
            if joints:
                if group in expected and names[group] != expected[group]:
                    raise ValueError('Every task must specify the same %s joints' % group)
                expected[group] = names[group]
        if names['arm'] & names['hand']:
            raise ValueError('Arm and hand joints must be distinct')
        if 'hand_path' in task:
            from hand_trajectory_file import validate_hand_trajectory
            if task['order'] != 'hand':
                raise ValueError('An imported hand path must be a hand-only task')
            path = validate_hand_trajectory(task['hand_path'], task['hand'])
            final = dict(zip(path['joint_names'], path['points'][-1]['positions']))
            if any(abs(final[n]-v) > 1e-8 for n, v in task['hand'].items()):
                raise ValueError('Hand target must match the last imported waypoint')
        if 'duration_s' in task:
            from hand_trajectory_file import validate_duration
            if 'hand_path' not in task:
                raise ValueError('Explicit duration is supported for imported hand trajectories')
            validate_duration(task['duration_s'])
    return sequence


def stages(sequence):
    validate_sequence(sequence)
    result = []
    tasks = expanded_tasks(sequence) if any(is_loop(task) for task in sequence['tasks']) else sequence['tasks']
    for index, task in enumerate(tasks, 1):
        actions = []
        for group in task['order'].split('_'):
            stem = 'Custom_%03d_%s' % (index, group)
            action = {'group': group, 'file': stem + '.pkl'}
            if group == 'hand':
                action['target'] = stem + '_target_joints.pkl'
            actions.append(action)
        result.append({'name': task['name'], 'actions': actions})
    return result


def load_task(run):
    task = json.loads((Path(run) / 'task.json').read_text())
    validate_sequence(task)
    if task.get('stages') != stages(task):
        raise ValueError('Custom recording has an invalid action sequence')
    options = task.get('planning', {})
    tolerance = options.get('joint_tolerance')
    if (isinstance(tolerance, bool) or not isinstance(tolerance, (int, float))
            or not math.isfinite(tolerance) or tolerance <= 0):
        raise ValueError('Custom recording has an invalid joint tolerance')
    return compile_loops(task)


class Sequence:
    def __init__(self, state):
        self.initial = copy.deepcopy(state)
        self.tasks = []
        self.recordings = []

    def add(self, state=None, tasks=None):
        destination = self.tasks if tasks is None else tasks
        previous = state if state is not None else (destination[-1] if destination else self.initial)
        while is_loop(previous):
            previous = previous['tasks'][-1] if previous['tasks'] else self.initial
        task = {group: copy.deepcopy(previous[group] or self.initial[group]) for group in ('arm', 'hand')}
        task.update(name='Task %d' % (len(destination) + 1), order='arm_hand')
        task['arm_goal_mode'] = previous.get('arm_goal_mode', 'joints')
        if 'arm_pose' in previous:
            task['arm_pose'] = copy.deepcopy(previous['arm_pose'])
        destination.append(task)
        return task

    def add_loop(self, tasks=None):
        destination = self.tasks if tasks is None else tasks
        loop = {'type': 'loop', 'name': 'Loop %d' % (len(destination)+1), 'repeat': 2, 'tasks': []}
        destination.append(loop)
        return loop

    def capture(self, state):
        recorded = copy.deepcopy(state)
        recorded['name'] = state.get('name') or 'State %d' % (len(self.recordings) + 1)
        recorded['captured_at'] = datetime.now(TOKYO).isoformat()
        self.recordings.append(recorded)
        return recorded

    def document(self, name, allow_empty=False):
        return copy.deepcopy(validate_sequence({'version': TASK_VERSION, 'name': name.strip(), 'tasks': self.tasks},
                                              allow_empty=allow_empty))

    def editor_document(self, name):
        document = self.document(name, allow_empty=True)
        document['recordings'] = copy.deepcopy(self.recordings)
        return document


def configure_rviz(path):
    import yaml
    path = Path(path)
    config = yaml.safe_load(path.read_text())
    for display in config.get('Visualization Manager', {}).get('Displays', []):
        if display.get('Class') == 'moveit_rviz_plugin/MotionPlanning':
            display['Class'] = 'shlite_custom_rviz/MotionPlanning'
    path.write_text(yaml.safe_dump(config, sort_keys=False))


if __name__ == '__main__':
    import sys
    if len(sys.argv) == 3 and sys.argv[1] == 'configure-rviz':
        configure_rviz(sys.argv[2])
    else:
        raise SystemExit('Usage: custom_trajectory.py configure-rviz PATH')
