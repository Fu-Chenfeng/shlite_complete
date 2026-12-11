"""Portable robot states: joint angles or a Cartesian flange goal plus hand."""
import copy
import csv
import io
import json
import math
from pathlib import Path

from custom_trajectory import validate_arm_pose

STATE_VERSION = 'robot_state_v1'
POSE_FIELDS = ('x', 'y', 'z', 'roll', 'pitch', 'yaw')


def validate_state(state, reference=None, bounds=None):
    if not isinstance(state, dict):
        raise ValueError('A state must be a JSON object')
    result = copy.deepcopy(state)
    if 'name' in result and (not isinstance(result['name'], str) or not result['name'].strip()):
        raise ValueError('State name must be nonempty text')
    mode = result.get('arm_goal_mode', 'joints')
    if mode not in ('joints', 'pose'):
        raise ValueError('Arm goal mode must be joints or pose')
    result['arm_goal_mode'] = mode
    if 'hand_only' in result and not isinstance(result['hand_only'], bool):
        raise ValueError('State hand_only must be true or false')
    hand_only = result.get('hand_only', False)
    if hand_only and (mode != 'joints' or result.get('arm') or 'arm_pose' in result):
        raise ValueError('A hand-only state must not contain an arm or wrist goal')
    if mode == 'pose':
        validate_arm_pose(result.get('arm_pose'))
    else:
        # A pose cached before editing joint angles must never override them.
        result.pop('arm_pose', None)
    for group in ('arm', 'hand'):
        joints = result.setdefault(group, {})
        required = group == 'hand' or (mode == 'joints' and not hand_only)
        if not isinstance(joints, dict) or (required and not joints):
            raise ValueError('State needs complete %s joint angles' % group)
        if reference is not None and (required or joints):
            expected = set(reference[group])
            missing, unknown = expected - set(joints), set(joints) - expected
            if missing or unknown:
                raise ValueError('%s joints do not match this robot (missing: %s; unknown: %s)' %
                                 (group.capitalize(), ', '.join(sorted(missing)) or 'none',
                                  ', '.join(sorted(unknown)) or 'none'))
        for name, angle in joints.items():
            if (not isinstance(name, str) or not name or isinstance(angle, bool)
                    or not isinstance(angle, (int, float)) or not math.isfinite(angle)):
                raise ValueError('Joint angles must be finite numbers: ' + str(name))
            if bounds is not None:
                if name not in bounds:
                    raise ValueError('Unknown joint: ' + name)
                lo, hi = bounds[name]
                # FF exports round some mechanical stops to six decimals.
                if not lo - 1e-5 <= angle <= hi + 1e-5:
                    raise ValueError('%s is outside joint limits [%.3f°, %.3f°]' %
                                     (name, math.degrees(lo), math.degrees(hi)))
                joints[name] = min(hi, max(lo, angle))
    if set(result['arm']) & set(result['hand']):
        raise ValueError('Arm and hand joints must be distinct')
    return result


def unique_object(pairs):
    result = {}
    for name, value in pairs:
        if name in result:
            raise ValueError('Duplicate JSON field or joint: ' + name)
        result[name] = value
    return result


def read_state(path, reference=None, bounds=None):
    path = Path(path)
    text = path.read_text(encoding='utf-8-sig')
    if path.suffix.lower() == '.json':
        state = json.loads(text, object_pairs_hook=unique_object)
        if not isinstance(state, dict) or state.get('version') != STATE_VERSION:
            raise ValueError('Expected JSON version ' + STATE_VERSION)
        unit = state.get('unit')
        if unit not in ('rad', 'deg'):
            raise ValueError('JSON joint unit must be rad or deg')
        # Validate types before converting: booleans and numeric strings are not angles.
        state = validate_state(state)
        if unit == 'deg':
            for group in ('arm', 'hand'):
                state[group] = {name: math.radians(v) for name, v in state[group].items()}
    elif path.suffix.lower() == '.csv':
        reader = csv.DictReader(io.StringIO(text))
        if reader.fieldnames != ['group', 'joint', 'value', 'unit']:
            raise ValueError('CSV header must be group,joint,value,unit')
        state, pose = {'arm': {}, 'hand': {}}, {}
        for line, row in enumerate(reader, 2):
            if None in row or any(v is None for v in row.values()):
                raise ValueError('CSV row %d must have four columns' % line)
            group, name, raw, unit = (row[k].strip() for k in reader.fieldnames)
            target = pose if group == 'arm_pose' else state.get(group)
            if target is None or not name or name in target:
                raise ValueError('Unknown group or duplicate joint on CSV row %d' % line)
            if group == 'arm_pose' and name not in POSE_FIELDS:
                raise ValueError('Unknown arm pose field: ' + name)
            value = float(raw)
            positional = group == 'arm_pose' and name in POSE_FIELDS[:3]
            if unit not in (('m',) if positional else ('rad', 'deg')):
                raise ValueError('Use m for XYZ and rad or deg for angles (row %d)' % line)
            if not math.isfinite(value):
                raise ValueError('CSV values must be finite (row %d)' % line)
            target[name] = math.radians(value) if unit == 'deg' else value
        if pose:
            if set(pose) != set(POSE_FIELDS):
                raise ValueError('Arm pose requires x,y,z,roll,pitch,yaw')
            state.update(arm_goal_mode='pose', arm_pose={
                'frame': 'world', 'link': 'ra_flange',
                'position': [pose[k] for k in POSE_FIELDS[:3]],
                'rpy': [pose[k] for k in POSE_FIELDS[3:]]})
        elif not state['arm']:
            state['hand_only'] = True
    else:
        raise ValueError('Choose a .csv or .json state file')
    state['name'] = state.get('name') or path.stem
    state['source'] = 'file: ' + path.name
    return validate_state(state, reference, bounds)


def write_state(path, state):
    path = Path(path)
    state = validate_state(state)
    if state['arm_goal_mode'] == 'pose':
        # Joint values in a pose task are just the previous planning seed.
        state['arm'] = {}
    if path.suffix.lower() == '.json':
        state.update(version=STATE_VERSION, unit='rad')
        text = json.dumps(state, indent=2, allow_nan=False) + '\n'
    elif path.suffix.lower() == '.csv':
        stream = io.StringIO(newline='')
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow(['group', 'joint', 'value', 'unit'])
        for group in ('arm', 'hand'):
            for name, value in state[group].items():
                writer.writerow([group, name, format(math.degrees(value), '.15g'), 'deg'])
        if state['arm_goal_mode'] == 'pose':
            pose = state['arm_pose']
            values = pose['position'] + [math.degrees(v) for v in pose['rpy']]
            for i, (name, value) in enumerate(zip(POSE_FIELDS, values)):
                writer.writerow(['arm_pose', name, format(value, '.15g'), 'm' if i < 3 else 'deg'])
        text = stream.getvalue()
    else:
        raise ValueError('Save the state as .csv or .json')
    path.write_text(text, encoding='utf-8')
