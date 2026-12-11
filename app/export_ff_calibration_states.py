#!/usr/bin/env python3
"""Save supplied poses as separate states and one ordered finger path per set."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import zipfile

from hand_trajectory_file import HAND_JOINTS, HAND_PATH_VERSION, validate_hand_trajectory
from robot_state_file import STATE_VERSION, unique_object, validate_state
from export_ff_starts import start_state

TOOLS = ('push_lite_3', 'scissors_lite_4', 'spray_lite_4')
METHODS = ('local_pls_qp', 'common_qp')
BATCH = 'calibration_20261210'


def digest(raw):
    return hashlib.sha256(raw).hexdigest()


def dump(path, document):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(document, indent=2, allow_nan=False)+'\n')


def arm_goal(initial, method):
    """Use the reference orientation and the current tool-specific placement."""
    goal = start_state(initial, method)['arm_pose']
    goal['position'][:2] = [.3, -.3]
    if initial['task'] == 'scissors_lite_4':
        goal['position'][2] = .5 if method == 'common_qp' else .45
    return goal


def finger_pose(names, angles, coupling):
    """Preserve supplied angles and expand the FF export's distal coupling."""
    if not isinstance(angles, list) or len(angles) != len(names):
        raise ValueError('Invalid source pose dimensions')
    hand = dict(zip(names, angles))
    for middle, distal in coupling.items():
        hand[distal] = hand[middle]
    if set(hand) != set(HAND_JOINTS):
        raise ValueError('Unexpected source finger joints')
    return {n: hand[n] for n in HAND_JOINTS}


def export_states(source, root):
    """Read whitelisted JSON entries and preserve each supplied pose independently."""
    source, root = Path(source), Path(root)
    archive = zipfile.ZipFile(source) if source.is_file() else None
    try:
        entries = archive.namelist() if archive else [p.relative_to(source).as_posix() for p in source.rglob('*.json')]
        if len(entries) != len(set(entries)):
            raise ValueError('Duplicate archive entries')
        def read(name):
            return archive.read(name) if archive else (source/name).read_bytes()
        outputs, snapshots = [], {}
        manifest = {'batch': BATCH, 'type': 'separate_hand_states_and_hand_trajectories', 'source_name': source.name,
                    'archive_sha256': digest(source.read_bytes()) if archive else None, 'tools': {}}
        for tool_name in TOOLS:
            prefix = 'data/'+tool_name+'/'
            matches = [n for n in entries if n.startswith(prefix+'ff_') and n.endswith('.json') and '/' not in n[len(prefix):]]
            if len(matches) != 1:
                raise ValueError('Expected one explicit FF pose file for '+tool_name)
            pose_name = matches[0]
            documents = {}
            for name in (pose_name, prefix+'initial_pose.json', prefix+'synergies.json'):
                raw = read(name)
                snapshots[name] = raw
                documents[name] = json.loads(raw, object_pairs_hook=unique_object)
            poses, initial = documents[pose_name], documents[prefix+'initial_pose.json']
            tool = documents[prefix+'synergies.json']['tools'][tool_name]
            names = poses['joint_names']
            if names != initial['sim_joint_names'] or names != tool['sim_joint_names'] or len(set(names)) != len(names):
                raise ValueError('Source joint order mismatch for '+tool_name)
            coupling = tool['sim_coupled_distal']
            if coupling != {'rh_'+f+'J2': 'rh_'+f+'J1' for f in ('FF', 'MF', 'RF')}:
                raise ValueError('Unsupported distal coupling for '+tool_name)
            bounds = dict(zip(names, zip(tool['low_rad'], tool['high_rad'])))
            bounds.update({distal: bounds[middle] for middle, distal in coupling.items()})
            arm_pose = arm_goal(initial, METHODS[0])
            summary = {'placement': initial['placement'], 'state_arm_pose': copy.deepcopy(arm_pose), 'methods': {}}
            if tool_name == 'scissors_lite_4':
                summary.pop('state_arm_pose')
            for method in METHODS:
                method_arm_pose = arm_goal(initial, method)
                data = poses['methods'][method]
                targets = data['calibration_poses']
                if len(targets) != 10:
                    raise ValueError('Expected 10 calibration poses for '+tool_name+'/'+method)
                files, points = [], []
                for number, target in enumerate(targets, 1):
                    angles = target['positions']
                    hand = finger_pose(names, angles, coupling)
                    state = {'version': STATE_VERSION, 'unit': 'rad',
                             'name': '%s_%s_pose_%02d' % (tool_name, method, number),
                             'arm_goal_mode': 'pose', 'arm': {}, 'arm_pose': copy.deepcopy(method_arm_pose),
                             'hand': {n: hand[n] for n in HAND_JOINTS},
                             'provenance': {'tool': tool_name, 'method': method,
                                            'calibration_poses_index': number-1,
                                            'poses_file': pose_name,
                                            'poses_sha256': digest(snapshots[pose_name]),
                                            'synergies_sha256': digest(snapshots[prefix+'synergies.json']),
                                            'coupled_distal': coupling}}
                    # Validate limits on a copy without changing the source angles.
                    validate_state(state, bounds=bounds)
                    state = validate_state(state)
                    filename = Path('assets/states')/BATCH/tool_name/method/('pose_%02d.json' % number)
                    outputs.append((filename, state))
                    files.append(filename.as_posix())
                    points.append({'positions': [state['hand'][n] for n in HAND_JOINTS]})
                trajectory_path = Path('assets/hand_trajectories')/BATCH/(tool_name+'_'+method+'.json')
                trajectory = {'version': HAND_PATH_VERSION, 'unit': 'rad',
                              'name': tool_name+'_'+method+'_poses_01_to_10',
                              'joint_names': list(HAND_JOINTS), 'points': points,
                              'source': {'tool': tool_name, 'method': method,
                                         'poses_file': pose_name, 'poses_sha256': digest(snapshots[pose_name]),
                                         'calibration_poses_indices': list(range(10)),
                                         'coupled_distal': coupling, 'timing': 'untimed'}}
                validate_hand_trajectory(trajectory, bounds=bounds)
                outputs.append((trajectory_path, validate_hand_trajectory(trajectory)))
                summary['methods'][method] = {'states': len(targets), 'files': files,
                                             'trajectory': trajectory_path.as_posix(), 'waypoints': len(points),
                                             'evaluation_poses_in_source': len(data['evaluation_poses'])}
                if tool_name == 'scissors_lite_4':
                    summary['methods'][method]['state_arm_pose'] = copy.deepcopy(method_arm_pose)
            manifest['tools'][tool_name] = summary
        # Validate all inputs before writing any output.
        source_root = root/'assets/calibration/20261210/source'
        for name, raw in snapshots.items():
            destination = source_root/name
            destination.parent.mkdir(parents=True, exist_ok=True)
            destination.write_bytes(raw)
        for filename, document in outputs:
            dump(root/filename, document)
        dump(root/'assets/calibration/20261210/manifest.json', manifest)
        return manifest
    finally:
        if archive:
            archive.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, default=Path('/home/chenfeng/Downloads/data.zip'),
                        help='ZIP archive or directory containing data/<tool>/')
    parser.add_argument('--root', type=Path, default=Path(__file__).resolve().parents[1])
    args = parser.parse_args()
    result = export_states(args.source, args.root)
    for tool, data in result['tools'].items():
        print('%s: %d separate hand states and two 10-waypoint trajectories' %
              (tool, sum(m['states'] for m in data['methods'].values())))
