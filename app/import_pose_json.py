"""Convert one FF pose JSON into portable states and ordered finger motions."""
import copy
import json
import math
from pathlib import Path
import re
import shutil
import tempfile

from export_ff_calibration_states import arm_goal, digest, dump, finger_pose
from hand_trajectory_file import HAND_JOINTS, HAND_PATH_VERSION, validate_hand_trajectory
from robot_state_file import STATE_VERSION, unique_object, validate_state

COUPLING = {'rh_'+f+'J2': 'rh_'+f+'J1' for f in ('FF', 'MF', 'RF')}


def load_document(path):
    return json.loads(path.read_text(encoding='utf-8-sig'), object_pairs_hook=unique_object)


def import_pose_json(source, root):
    """Import without ROS or motion, validating every set before saving anything.

    Adjacent initial_pose.json supplies the arm reference; otherwise states are
    explicitly hand-only. Adjacent synergies.json supplies source joint limits.
    Reimports create another tool subfolder rather than overwrite saved states.
    """
    source, root = Path(source), Path(root)
    if source.suffix.lower() != '.json':
        raise ValueError('Choose an FF pose .json file')
    poses = load_document(source)
    if not isinstance(poses, dict) or not isinstance(poses.get('methods'), dict) or not poses['methods']:
        raise ValueError('Expected FF JSON with joint_names and methods containing calibration_poses or evaluation_poses')
    names = poses.get('joint_names')
    reduced = set(HAND_JOINTS) - set(COUPLING.values())
    if (not isinstance(names, list) or any(not isinstance(n, str) for n in names)
            or len(set(names)) != len(names) or set(names) not in (reduced, set(HAND_JOINTS))):
        raise ValueError('Expected the 13 FF finger joints or all 16 Lite finger joints')
    coupling = COUPLING if set(names) == reduced else {}
    initial_path, synergy_path = source.parent/'initial_pose.json', source.parent/'synergies.json'
    initial = load_document(initial_path) if initial_path.is_file() else None
    if initial is not None:
        if not isinstance(initial, dict) or initial.get('sim_joint_names') != names:
            raise ValueError('initial_pose.json joint order does not match the pose JSON')
    tool = initial.get('task') if initial is not None else source.parent.name
    if not isinstance(tool, str) or not re.fullmatch(r'[A-Za-z0-9_-]+', tool):
        tool = 'poses'
    bounds = None
    if synergy_path.is_file():
        synergies = load_document(synergy_path)
        model = synergies.get('tools', {}).get(tool)
        if not isinstance(model, dict) or model.get('sim_joint_names') != names:
            raise ValueError('synergies.json tool or joint order does not match the pose JSON')
        if model.get('sim_coupled_distal') != coupling:
            raise ValueError('Unsupported distal coupling in synergies.json')
        low, high = model.get('low_rad'), model.get('high_rad')
        if not isinstance(low, list) or not isinstance(high, list) or len(low) != len(names) or len(high) != len(names):
            raise ValueError('Invalid joint limits in synergies.json')
        if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
               for v in low+high) or any(lo > hi for lo, hi in zip(low, high)):
            raise ValueError('Invalid joint limits in synergies.json')
        bounds = dict(zip(names, zip(low, high)))
        bounds.update({distal: bounds[middle] for middle, distal in coupling.items()})
    raw = source.read_bytes()
    state_outputs, motion_outputs, sets = [], [], []
    for method, data in poses['methods'].items():
        if not re.fullmatch(r'[A-Za-z0-9_-]+', method) or not isinstance(data, dict):
            raise ValueError('Invalid pose method: '+method)
        for field in ('calibration_poses', 'evaluation_poses'):
            targets = data.get(field, [])
            if not isinstance(targets, list):
                raise ValueError(method+'/'+field+' must be a list')
            if not targets:
                continue
            if len(targets) < 2:
                raise ValueError(method+'/'+field+' needs at least two poses for a trajectory')
            group = field[:-len('_poses')]
            folder = Path(method)/group
            files, points = [], []
            for number, target in enumerate(targets, 1):
                if not isinstance(target, dict):
                    raise ValueError('Each pose must contain positions')
                hand = finger_pose(names, target.get('positions'), coupling)
                state = {'version': STATE_VERSION, 'unit': 'rad',
                         'name': '%s_%s_%s_pose_%02d' % (tool, method, group, number),
                         'arm': {}, 'hand': hand,
                         'provenance': {'tool': tool, 'method': method, 'poses_file': source.name,
                                        'poses_sha256': digest(raw), field+'_index': number-1,
                                        'coupled_distal': copy.deepcopy(coupling)}}
                if initial is None:
                    state.update(hand_only=True, arm_goal_mode='joints')
                else:
                    state.update(arm_goal_mode='pose', arm_pose=arm_goal(initial, method))
                # Check bounds without rounding or clamping the supplied angles.
                validate_state(state, bounds=bounds)
                state = validate_state(state)
                filename = folder/('pose_%02d.json' % number)
                state_outputs.append((filename, state))
                files.append(filename.as_posix())
                points.append({'positions': [hand[n] for n in HAND_JOINTS]})
            motion_file = Path(method)/(group+'.json')
            motion = {'version': HAND_PATH_VERSION, 'unit': 'rad',
                      'name': '%s_%s_%s' % (tool, method, group),
                      'joint_names': list(HAND_JOINTS), 'points': points,
                      'source': {'tool': tool, 'method': method, 'poses_file': source.name,
                                 'poses_sha256': digest(raw), field+'_indices': list(range(len(points))),
                                 'coupled_distal': copy.deepcopy(coupling), 'timing': 'untimed'}}
            validate_hand_trajectory(motion, bounds=bounds)
            motion_outputs.append((motion_file, validate_hand_trajectory(motion)))
            sets.append({'method': method, 'set': group, 'states': files,
                         'trajectory': motion_file.as_posix(), 'waypoints': len(points)})
    if not sets:
        raise ValueError('The JSON contains no calibration or evaluation poses')
    manifest = {'source_name': source.name, 'source_sha256': digest(raw), 'tool': tool,
                'hand_only_states': initial is None, 'sets': sets,
                'state_count': sum(s['waypoints'] for s in sets), 'trajectory_count': len(sets)}
    parents = [root/'assets'/kind/source.stem for kind in ('states', 'hand_trajectories')]
    for parent in parents:
        parent.mkdir(parents=True, exist_ok=True)
    temporary, created = [], []
    try:
        for parent, outputs in zip(parents, (state_outputs, motion_outputs)):
            staging = Path(tempfile.mkdtemp(prefix='.import-', dir=parent))
            temporary.append(staging)
            for name, document in outputs:
                dump(staging/name, document)
        name, suffix = tool, 1
        while any((parent/name).exists() for parent in parents):
            suffix += 1
            name = tool+'_'+str(suffix)
        destinations = [parent/name for parent in parents]
        for staging, destination in zip(temporary, destinations):
            staging.rename(destination)
            created.append(destination)
    except BaseException:
        for destination in created:
            shutil.rmtree(destination)
        raise
    finally:
        for staging in temporary:
            if staging.exists():
                shutil.rmtree(staging)
    return dict(manifest, state_folder=destinations[0], trajectory_folder=destinations[1])
