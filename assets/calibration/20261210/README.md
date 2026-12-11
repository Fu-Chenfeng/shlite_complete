# Ten-pose sets from the revised 2026-12-10 archive

Each tool has two sets of ten poses, one for Local PLS + QP and one for
Common + QP. Each pose is saved as a state with an arm flange goal, and each
complete set is also saved as a finger-only trajectory with ten waypoints.

## Separate states

The 60 individual states are in
[`assets/states/calibration_20261210/`](../../states/calibration_20261210/).
Select a tool, then a method, then `pose_01.json` through `pose_10.json`.

In Custom trajectory, use **Import from file next to Capture live state**.
Select one or multiple state files. Open a task and use **Read hand goal** to
copy a selected pose's finger angles into it. Use **Read arm goal** to copy its
Cartesian flange goal. All 60 states use **X = 0.3 m, Y = −0.3 m** in the world
frame. Scissors Local states use **Z = 0.45 m** and Scissors Common states use
**Z = 0.5 m**. Push3 and Spray4 keep the flange Z
from the original reference grasp, approximately 0.0818182 m and 0.0967685 m,
respectively. Each tool keeps the reference flange orientation. The flange goal
uses the `ra_flange` link; this is the end-of-arm frame shown in the task editor.

## Ten-waypoint trajectories

Use the task-list **Import motion beside −** to load one of these files:

| Tool | Local PLS + QP | Common + QP |
| --- | --- | --- |
| Push3 | [Trajectory](../../hand_trajectories/calibration_20261210/push_lite_3_local_pls_qp.json) | [Trajectory](../../hand_trajectories/calibration_20261210/push_lite_3_common_qp.json) |
| Scissors4 | [Trajectory](../../hand_trajectories/calibration_20261210/scissors_lite_4_local_pls_qp.json) | [Trajectory](../../hand_trajectories/calibration_20261210/scissors_lite_4_common_qp.json) |
| Spray4 | [Trajectory](../../hand_trajectories/calibration_20261210/spray_lite_4_local_pls_qp.json) | [Trajectory](../../hand_trajectories/calibration_20261210/spray_lite_4_common_qp.json) |

Each path is **pose 01 → pose 02 → … → pose 10**, with no extra reference
poses, resets or holds. The files preserve the supplied waypoints; they do not
insert additional synergy samples. The planner adds an approach from the live
hand state to pose 01 and generates motion timing. Double-click the imported
task to request a total duration; zero uses automatic timing.
These six trajectory files contain finger joint angles only and do not command
an arm position. The Cartesian position changes apply only to the separate states.

The previous reset-and-measure calibration sequences and individual two-endpoint
trial files have been removed. The older six synergy sweeps remain available
under `assets/hand_trajectories/real_robot_ff/`.

## Angles and source data

The 13 supplied joint values are preserved in radians. Index, middle and ring
J1 angles are expanded using the supplied J1 = J2 coupling, giving 16 finger
joint angles in each state and waypoint. Pose numbers follow the source array
order, starting at 01. The degree CSV tables in this folder provide a readable
summary of all poses and the original reference grasp.

[`source/data/`](source/data/) retains the original JSON inputs byte for byte.
[`manifest.json`](manifest.json) lists every state and trajectory and records
source checksums. The source evaluation-pose lists are empty.

Regenerate the states and ten-waypoint paths from the archive:

```bash
python3 app/export_ff_calibration_states.py --source /home/chenfeng/Downloads/data.zip
```

Or use the retained source:

```bash
python3 app/export_ff_calibration_states.py --source assets/calibration/20261210/source
```
