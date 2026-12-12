# REAL_ROBOT_FF start states

Import these CSV files with **Custom trajectory → Import from file**, select
the resulting recording in a task editor, and use **Read arm goal** and
**Read hand goal**. Reading the arm goal selects the Cartesian pose mode.

There are six path starts: Local PLS + QP and Common + QP for each of
`scissors_lite_4`, `push_lite_3`, and `spray_lite_4`. Both methods for a tool
share the same recorded start, giving three distinct initial arrangements.

Source: `/home/chenfeng/REAL_ROBOT_FF/data/<tool>/initial_pose.json`.
These are the recorded initial arrangements, rather than the first synergy
score knots. Each file contains 16 hand joint angles, including the three
distal joints that follow J2, and a Cartesian arm-flange goal. The source
provides no UR5 arm joint angles.

The source `rh_wrist` palm-base reference maps to this setup's `rh_palm`.
The exporter converts its world position and quaternion to the world pose of
`ra_flange` using this assembly's fixed flange-to-palm transform. Coordinates
retain the source simulation world frame. The six files do not include an
arm motion plan or establish that those absolute poses are reachable in the
current scene. In particular, Scissors4's source wrist is at approximately
(1.000, 0.840, 0.503) m; register the source scene to the robot workspace
before planning if the world origins differ.

Push Common and Local start and open states use a +0.02 m world-Z adjustment
to the reference placement (flange Z = 0.1018182 m). Finger angles, X/Y and
orientation are preserved. Saved sequences and trajectories keep their recorded poses.

Regenerate the files from the source bundle:

```bash
python3 app/export_ff_starts.py --source /home/chenfeng/REAL_ROBOT_FF
```

For the general CSV/JSON state format, see [Custom trajectories](../../../contents.md#custom-trajectories).
