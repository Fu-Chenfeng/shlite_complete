#!/usr/bin/env python3
"""Decode six FF synergy curves into untimed, finger-only task import files."""
import argparse
from bisect import bisect_right
import hashlib
import json
from pathlib import Path

from hand_trajectory_file import HAND_PATH_VERSION, validate_hand_trajectory
from export_ff_starts import TASKS, METHODS


def decode_path(tool, method):
    curve = tool['paths'][method]
    lo, hi = curve['candidate_rho_range']
    # Keep every original knot within the candidate range and both exact ends.
    scores = sorted({lo, hi, *(v for v in curve['rho'] if lo < v < hi)})
    names = list(tool['sim_joint_names'])
    coupled = tool['sim_coupled_distal']
    all_names = names + [n for n in coupled.values() if n not in names]
    neutral = next(iter(tool['placements'].values()))['neutral_rad']
    half = tool['normalized_action']['halfspan_rad']
    limits = [(max(lo, n-h), min(hi, n+h))
              for n, h, lo, hi in zip(neutral, half, tool['low_rad'], tool['high_rad'])]
    def posture(rho):
        knots = curve['rho']
        i = max(0, min(len(knots)-2, bisect_right(knots, rho)-1))
        w = (rho-knots[i])/(knots[i+1]-knots[i])
        q = [max(low, min(high, mean+axis[0]*rho+delta[i]+w*(delta[i+1]-delta[i])))
             for mean, axis, delta, low, high in zip(curve['q_bar_rad'], curve['s_lin_rad'],
                                                   curve['d_qp_rad'], tool['low_rad'], tool['high_rad'])]
        return q
    # The simulator also clips commands to a window around the initial posture.
    # Split at these crossings so interpolating the export reproduces the clamp.
    crossings = []
    for left, right in zip(scores, scores[1:]):
        for a, b, bounds in zip(posture(left), posture(right), limits):
            for bound in bounds:
                if min(a, b) < bound < max(a, b):
                    crossings.append(left+(right-left)*(bound-a)/(b-a))
    scores = sorted(set(scores+crossings))
    points = []
    for rho in scores:
        values = dict(zip(names, [max(lo, min(hi, q)) for q, (lo, hi) in zip(posture(rho), limits)]))
        for middle, distal in coupled.items():
            values[distal] = values[middle]
        points.append({'positions': [values[n] for n in all_names]})
    return all_names, points, scores


def export_paths(source, output):
    documents = []
    for task in TASKS:
        path = Path(source) / 'data' / task / 'synergies.json'
        raw = path.read_bytes()
        tool = json.loads(raw)['tools'][task]
        for method in METHODS:
            names, points, scores = decode_path(tool, method)
            document = {'version': HAND_PATH_VERSION, 'name': task+'_'+method, 'unit': 'rad',
                        'joint_names': names, 'points': points,
                        'source': {'tool': task, 'method': method, 'synergies_sha256': hashlib.sha256(raw).hexdigest(),
                                   'rho': scores, 'timing': 'untimed',
                                   'independent_trial_move_s': 5.0, 'independent_trial_hold_s': 2.0,
                                   'normalized_slew_per_second': tool['normalized_action']['slew_per_second']}}
            documents.append(validate_hand_trajectory(document))
    Path(output).mkdir(parents=True, exist_ok=True)
    for document in documents:
        (Path(output) / (document['name']+'.json')).write_text(json.dumps(document, indent=2, allow_nan=False)+'\n')
    return documents


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, default=Path('/home/chenfeng/REAL_ROBOT_FF'))
    parser.add_argument('--output', type=Path,
                        default=Path(__file__).resolve().parents[1] / 'assets/hand_trajectories/real_robot_ff')
    args = parser.parse_args()
    for document in export_paths(args.source, args.output):
        print('%s: %d finger waypoints' % (document['name'], len(document['points'])))
