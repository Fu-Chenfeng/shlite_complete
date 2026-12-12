# Evaluation poses from 2026-12-11

The three supplied JSON files contain Local PLS + QP evaluation poses for Push3,
Scissors4 and Spray4. Each has an embedded `initial_pose` and nine evaluation
targets. Common + QP lists are empty, so no Common exports are generated.

## States

[assets/states/evaluation_20261211/](../../states/evaluation_20261211/) contains
one folder per tool, then `local_pls_qp/`. Each folder contains `start.json` and
`pose_01.json` through `pose_09.json`: 30 states total, including the three starts.
Every hand angle comes from its evaluation JSON. The arm flange goal is copied
from the matching tool's current Local calibration `pose_01.json`; these source
files are recorded in the manifest. The evaluation JSONs themselves have no
Cartesian arm pose.

## Independent hand trajectories

[assets/hand_trajectories/evaluation_20261211/](../../hand_trajectories/evaluation_20261211/)
uses the same tool/method folders. Each contains `start_to_pose_01.json` through
`start_to_pose_09.json`: 27 trajectories total.

Each file contains exactly two waypoints: the JSON's embedded `initial_pose`,
then the selected evaluation target. No CSV start, extra starting waypoint,
other evaluation target, return motion or hold is added. The planner approaches
the first waypoint from the live hand state and generates timing.

Use **Import motion** beside the task-list **−** button for trajectories.
Use the state import beside **Capture live state** for states. Trajectories
command fingers only; states also provide the arm flange goal.

## Source and regeneration

[source/](source/) preserves the three Downloads JSONs byte for byte.
[manifest.json](manifest.json) lists every exported state and trajectory.
Indices in provenance are zero-based; target filenames are numbered 01–09.
Scissors states and trajectories use reversed source order: file 01 contains
source target 09, file 02 contains source target 08, through file 09 containing
source target 01. Each trajectory reaches the state with the same file number.
The embedded start is unchanged. Push and Spray retain source order.
The 13 source joint values are preserved in radians and expanded to 16 finger
joints using the supplied format's J1 = J2 coupling for index, middle and ring.

To export into another repository copy containing the calibration reference states:

```bash
python3 app/export_ff_evaluation_states.py assets/evaluation/20261211/source/*.json --root /path/to/copy
```

The exporter validates all three inputs before writing and refuses to overwrite
existing exports.
