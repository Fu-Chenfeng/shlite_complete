"""Save/load editable task trees, recordings and embedded finger paths."""
import copy
import json
from pathlib import Path
import tempfile

from custom_trajectory import TASK_VERSION, is_loop, validate_arm_pose, validate_sequence
from hand_trajectory_file import validate_hand_trajectory
from robot_state_file import unique_object, validate_state


def editor_document(raw, reference=None, bounds=None):
    if not isinstance(raw, dict) or raw.get('version') != TASK_VERSION:
        raise ValueError('Expected a custom_v1 task sequence')
    # Planned runs store expanded tasks and retain the original editable tree.
    result = copy.deepcopy({'version': TASK_VERSION, 'name': raw.get('name'),
                            'tasks': raw.get('loop_structure', raw.get('tasks')),
                            'recordings': raw.get('recordings', [])})
    validate_sequence(result, allow_empty=True)
    def check_tasks(items):
        for task in items:
            if is_loop(task):
                check_tasks(task['tasks'])
                continue
            if 'arm_pose' in task:
                validate_arm_pose(task['arm_pose'])
            if reference is not None:
                # Validate active groups without changing unused stored goals.
                state = copy.deepcopy(task)
                active = task['order'].split('_')
                for group in ('arm', 'hand'):
                    if group not in active:
                        state[group] = reference[group]
                if 'arm' not in active:
                    state['arm_goal_mode'] = 'joints'
                checked = validate_state(state, reference, bounds)
                for group in active:
                    task[group] = checked[group]
            if 'hand_path' in task:
                path = validate_hand_trajectory(task['hand_path'], task['hand'], bounds)
                task['hand_path'] = path
                task['hand'] = dict(zip(path['joint_names'], path['points'][-1]['positions']))
    check_tasks(result['tasks'])
    recordings = result['recordings']
    if not isinstance(recordings, list):
        raise ValueError('Recorded states must be a list')
    for i, state in enumerate(recordings):
        checked = validate_state(state, reference, bounds)
        # Live/RViz captures also contain FK data for reading Cartesian goals.
        if 'arm_pose' in state:
            checked['arm_pose'] = copy.deepcopy(validate_arm_pose(state['arm_pose']))
        checked.setdefault('name', 'State %d' % (i+1))
        checked.setdefault('source', 'sequence')
        if not isinstance(checked['source'], str):
            raise ValueError('Recorded state source must be text')
        recordings[i] = checked
    validate_sequence(result, allow_empty=True)
    return result


def read_sequence(path, reference=None, bounds=None):
    path = Path(path)
    if path.suffix.lower() != '.json':
        raise ValueError('Choose a .json task sequence')
    def invalid_constant(value):
        raise ValueError('Nonfinite number in sequence: ' + value)
    raw = json.loads(path.read_text(encoding='utf-8-sig'), object_pairs_hook=unique_object,
                     parse_constant=invalid_constant)
    return editor_document(raw, reference, bounds)


def write_sequence(path, document, reference=None, bounds=None):
    path = Path(path)
    if path.suffix.lower() != '.json':
        raise ValueError('Save the task sequence as .json')
    document = editor_document(document, reference, bounds)
    text = json.dumps(document, indent=2, allow_nan=False) + '\n'
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=path.parent,
                                         prefix=path.name+'.', suffix='.tmp', delete=False) as stream:
            temporary = Path(stream.name)
            stream.write(text)
        temporary.replace(path)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)
