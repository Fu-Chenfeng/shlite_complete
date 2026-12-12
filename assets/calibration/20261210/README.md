# Ten-pose sets from the revised 2026-12-10 archive

Each tool has two sets of ten poses, one for Local PLS + QP and one for
Common + QP. Each pose is saved as a state with an arm flange goal, and each
pose also has its own finger-only trajectory from the matching start state.

## Separate states

The 60 individual states are in
[`assets/states/calibration_20261210/`](../../states/calibration_20261210/).
Select a tool, then a method, then `pose_01.json` through `pose_10.json`.

In Custom trajectory, use **Import from file next to Capture live state**.
Select one or multiple state files. Open a task and use **Read hand goal** to
copy a selected pose's finger angles into it. Use **Read arm goal** to copy its
Cartesian flange goal. All 60 states use **X = 0.3 m, Y = −0.3 m** in the world
frame. Scissors Local states use **Z = 0.45 m** and Scissors Common states use
**Z = 0.5 m**. Push3 Common and Local states use **Z = 0.1018182 m**,
raised 0.02 m from the original reference grasp. Spray4 keeps its reference
flange Z, approximately 0.0967685 m. Each tool keeps the reference flange orientation. The flange goal
uses the `ra_flange` link; this is the end-of-arm frame shown in the task editor.

## Start-to-pose trajectories

Use the task-list **Import motion beside −** to load a file from these folders:

| Tool | Local PLS + QP | Common + QP |
| --- | --- | --- |
| Push3 | [10 trajectories](../../hand_trajectories/calibration_20261210/push_lite_3/local_pls_qp/) | [10 trajectories](../../hand_trajectories/calibration_20261210/push_lite_3/common_qp/) |
| Scissors4 | [10 trajectories](../../hand_trajectories/calibration_20261210/scissors_lite_4/local_pls_qp/) | [10 trajectories](../../hand_trajectories/calibration_20261210/scissors_lite_4/common_qp/) |
| Spray4 | [10 trajectories](../../hand_trajectories/calibration_20261210/spray_lite_4/local_pls_qp/) | [10 trajectories](../../hand_trajectories/calibration_20261210/spray_lite_4/common_qp/) |

Each folder contains `start_to_pose_01.json` through `start_to_pose_10.json`,
for 60 trajectories in total. Each file has exactly two waypoints: the hand
angles from the matching `<tool>_<method>_start.csv` in
[`assets/states/real_robot_ff/`](../../states/real_robot_ff/), then the hand
angles from the selected calibration state. CSV degree angles are converted
to radians. No other calibration poses, resets or holds are inserted.

The planner approaches the first waypoint from the live hand state and generates
motion timing. Double-click the imported task to request a total duration;
zero uses automatic timing. These trajectories command finger joints only.
The Cartesian flange goals remain in the separate states.

The six ordered pose-01-through-pose-10 calibration paths have been removed.
The older six synergy sweeps remain under
`assets/hand_trajectories/real_robot_ff/`.

## Angles and source data

The 13 supplied joint values are preserved in radians. Index, middle and ring
J1 angles are expanded using the supplied J1 = J2 coupling, giving 16 finger
joint angles in each state and waypoint. Pose numbers follow the source array
order, starting at 01. The degree CSV tables in this folder provide a readable
summary of all poses and the original reference grasp.

[`source/data/`](source/data/) retains the original JSON inputs byte for byte.
[`manifest.json`](manifest.json) lists every state and trajectory and records
source checksums. The source evaluation-pose lists are empty.

Regenerate the states and start-to-pose paths from the archive:

```bash
python3 app/export_ff_calibration_states.py --source /home/chenfeng/Downloads/data.zip
```

Or use the retained source:

```bash
python3 app/export_ff_calibration_states.py --source assets/calibration/20261210/source
```

The exporter reads the six start CSVs from this repository by default. Use
`--starts /path/to/start/states` to select another directory.
