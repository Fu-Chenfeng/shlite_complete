#!/usr/bin/env python3
"""Export evaluation states and independent paths from each JSON's own start."""
import argparse
import copy
import json
from pathlib import Path

from export_ff_calibration_states import digest, dump, finger_pose
from hand_trajectory_file import HAND_JOINTS, HAND_PATH_VERSION, validate_hand_trajectory
from import_pose_json import COUPLING, load_document
from robot_state_file import STATE_VERSION, read_state, validate_state

BATCH = 'evaluation_20261211'
TOOLS = ('push_lite_3', 'scissors_lite_4', 'spray_lite_4')
METHOD = 'local_pls_qp'


def export_evaluation(sources, root):
    """Validate all three files before writing; keep original joint values exact."""
    root = Path(root)
    outputs, snapshots, tools = [], [], {}
    for source in map(Path, sources):
        raw = source.read_bytes()
        document = load_document(source)
        tool = document.get('task')
        if tool not in TOOLS or tool in tools:
            raise ValueError('Expected one evaluation JSON per supported tool')
        names = document.get('joint_names')
        if (not isinstance(names, list) or len(set(names)) != len(names) or
                set(names) != set(HAND_JOINTS)-set(COUPLING.values())):
            raise ValueError('Expected the 13 FF source joints')
        methods = document.get('methods', {})
        if not isinstance(methods, dict) or METHOD not in methods:
            raise ValueError('Missing Local PLS + QP evaluation poses')
        if any(data.get('calibration_poses') or
               (method != METHOD and data.get('evaluation_poses')) for method, data in methods.items()):
            raise ValueError('Expected only Local PLS + QP evaluation poses')
        targets = methods[METHOD].get('evaluation_poses')
        if not isinstance(targets, list) or len(targets) != 9:
            raise ValueError('Expected nine evaluation targets for '+tool)
        initial = document.get('initial_pose', {})
        hand_start = finger_pose(names, initial.get('positions'), COUPLING)
        # Only the arm placement comes from calibration; all hand angles come
        # from this evaluation JSON, including its embedded initial pose.
        arm_file = Path('assets/states/calibration_20261210')/tool/METHOD/'pose_01.json'
        arm_pose = read_state(root/arm_file)['arm_pose']
        state_dir = Path('assets/states')/BATCH/tool/METHOD
        motion_dir = Path('assets/hand_trajectories')/BATCH/tool/METHOD
        source_file = Path('assets/evaluation/20261211/source')/source.name
        provenance = {'tool': tool, 'method': METHOD, 'poses_file': source_file.as_posix(),
                      'poses_sha256': digest(raw), 'coupled_distal': copy.deepcopy(COUPLING),
                      'arm_pose_file': arm_file.as_posix()}
        def state(name, hand, origin):
            result = {'version': STATE_VERSION, 'unit': 'rad', 'name': name,
                      'arm_goal_mode': 'pose', 'arm': {}, 'arm_pose': copy.deepcopy(arm_pose),
                      'hand': hand, 'provenance': dict(provenance, **origin)}
            return validate_state(result)
        start_file = state_dir/'start.json'
        prefix = tool+'_'+METHOD
        outputs.append((start_file, state(prefix+'_evaluation_start', hand_start, {'source_field': 'initial_pose'})))
        states, trajectories = [], []
        # Scissors evaluation files are numbered in reverse source order.
        indices = list(range(len(targets)))
        if tool == 'scissors_lite_4':
            indices.reverse()
        for number, index in enumerate(indices, 1):
            target = targets[index]
            hand = finger_pose(names, target.get('positions'), COUPLING)
            pose_file = state_dir/('pose_%02d.json' % number)
            outputs.append((pose_file, state(prefix+'_evaluation_pose_%02d' % number, hand,
                                             {'source_field': 'evaluation_poses', 'evaluation_poses_index': index})))
            motion_file = motion_dir/('start_to_pose_%02d.json' % number)
            motion = {'version': HAND_PATH_VERSION, 'unit': 'rad',
                      'name': prefix+'_evaluation_start_to_pose_%02d' % number,
                      'joint_names': list(HAND_JOINTS),
                      'points': [{'positions': [hand_start[n] for n in HAND_JOINTS]},
                                 {'positions': [hand[n] for n in HAND_JOINTS]}],
                      'source': dict(provenance, start_field='initial_pose',
                                     start_file=start_file.as_posix(), state_file=pose_file.as_posix(),
                                     evaluation_poses_index=index, timing='untimed')}
            outputs.append((motion_file, validate_hand_trajectory(motion)))
            states.append(pose_file.as_posix())
            trajectories.append(motion_file.as_posix())
        snapshots.append((source_file, raw))
        tools[tool] = {'method': METHOD, 'start': start_file.as_posix(), 'states': states,
                       'trajectories': trajectories, 'waypoints_per_trajectory': 2,
                       'arm_pose_file': arm_file.as_posix()}
    if set(tools) != set(TOOLS):
        raise ValueError('Supply all three evaluation JSONs')
    manifest = {'batch': BATCH, 'start_source': 'embedded initial_pose',
                'start_states': 3, 'target_states': 27, 'trajectories': 27, 'tools': tools}
    # Avoid silently replacing any user-edited exports.
    manifest_file = Path('assets/evaluation/20261211/manifest.json')
    for filename, _ in [*outputs, *snapshots, (manifest_file, manifest)]:
        if (root/filename).exists():
            raise FileExistsError('Output already exists: '+str(root/filename))
    for filename, raw in snapshots:
        destination = root/filename
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_bytes(raw)
    for filename, value in outputs:
        dump(root/filename, value)
    dump(root/manifest_file, manifest)
    return manifest


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('sources', type=Path, nargs='+')
    parser.add_argument('--root', type=Path, default=Path(__file__).resolve().parents[1])
    args = parser.parse_args()
    result = export_evaluation(args.sources, args.root)
    print('Exported %d start states, %d target states and %d independent trajectories.' %
          (result['start_states'], result['target_states'], result['trajectories']))
