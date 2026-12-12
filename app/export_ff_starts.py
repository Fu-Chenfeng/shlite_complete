#!/usr/bin/env python3
"""Export the six FF path starts as importable hand + Cartesian flange goals."""
import argparse
import json
import math
from pathlib import Path

from grasp_pose import flange_pose, unit
from graspit_capture import BASE_TO_PALM_TRANSLATION, BASE_TO_PALM_ORIENTATION
from robot_state_file import write_state

TASKS = ('scissors_lite_4', 'push_lite_3', 'spray_lite_4')
METHODS = ('local_pls_qp', 'common_qp')


def quaternion_rpy(quaternion):
    x, y, z, w = unit(quaternion, 'wrist quaternion')
    r00, r10, r20 = 1-2*(y*y+z*z), 2*(x*y+w*z), 2*(x*z-w*y)
    r11, r12 = 1-2*(x*x+z*z), 2*(y*z-w*x)
    r21, r22 = 2*(y*z+w*x), 1-2*(x*x+y*y)
    cy = math.hypot(r00, r10)
    if cy > 1e-9:
        return [math.atan2(r21, r22), math.atan2(-r20, cy), math.atan2(r10, r00)]
    return [math.atan2(-r12, r11), math.atan2(-r20, cy), 0.0]


def start_state(initial, method):
    # rh_wrist in the FF reference marks the palm base. G1M5 uses rh_palm.
    wrist = initial['wrist']['world']
    target = flange_pose({'translation': wrist['xyz_m'],
                          'orientation': unit(wrist['quaternion_xyzw'])},
                         BASE_TO_PALM_TRANSLATION, BASE_TO_PALM_ORIENTATION)
    # Push Common and Local use the reference placement raised 2 cm in world Z.
    if initial['task'] == 'push_lite_3':
        target['z'] += 0.02
    hand = dict(zip(initial['sim_joint_names'], initial['initial_q_rad']))
    for finger in ('FF', 'MF', 'RF'):
        hand['rh_%sJ1' % finger] = hand['rh_%sJ2' % finger]
    return {'name': initial['task'] + '_' + method + '_start',
            'arm_goal_mode': 'pose', 'arm': {}, 'hand': hand,
            'arm_pose': {'frame': 'world', 'link': 'ra_flange',
                         'position': [target[k] for k in ('x', 'y', 'z')],
                         'rpy': quaternion_rpy([target[k] for k in ('qx', 'qy', 'qz', 'qw')])}}


def export_starts(source, destination):
    destination = Path(destination)
    # Read everything before writing any output.
    states = [start_state(json.loads((Path(source) / 'data' / task / 'initial_pose.json').read_text()), method)
              for task in TASKS for method in METHODS]
    destination.mkdir(parents=True, exist_ok=True)
    for state in states:
        write_state(destination / (state['name'] + '.csv'), state)
    return states


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, default=Path('/home/chenfeng/REAL_ROBOT_FF'))
    parser.add_argument('--output', type=Path,
                        default=Path(__file__).resolve().parents[1] / 'assets/states/real_robot_ff')
    args = parser.parse_args()
    states = export_starts(args.source, args.output)
    print('Exported %d path starts (three distinct poses) to %s' % (len(states), args.output))
