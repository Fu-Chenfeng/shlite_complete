# Finger trajectories for the task importer

In **Custom trajectory**, use **Import from file beside − in the task list**.
Choose one or more of these JSON files. Each adds one hand-only task. The
separate importer beside Capture live state continues to import static states.

| Tool | Local PLS + QP | Common + QP |
|---|---|---|
| Scissors4 | `scissors_lite_4_local_pls_qp.json` | `scissors_lite_4_common_qp.json` |
| Push3 | `push_lite_3_local_pls_qp.json` | `push_lite_3_common_qp.json` |
| Spray4 | `spray_lite_4_local_pls_qp.json` | `spray_lite_4_common_qp.json` |

Each file specifies all 16 finger joints in radians, including FF/MF/RF distal
coupling J1 = J2. It contains no arm or wrist pose. The arm stays where the
preceding task leaves it. Double-click an imported task to inspect its
waypoints or rename it.
The same task editor has **Duration (seconds, 0 = automatic)**. You can also
set a positive `duration_s` in a hand-trajectory JSON before importing it.

The curves are decoded from `REAL_ROBOT_FF/data/<tool>/synergies.json` across
each method's `candidate_rho_range`. They include the mean posture, linear
synergy and interpolated QP corrections, clipped to the source joint limits
and normalized action window around the selected initial posture. Extra knots
preserve action-window crossings exactly. Source file hashes and scores are
included for traceability.

## Timing and speed

These are untimed posture sweeps, not measured motion recordings. The source
experiment independently moves from reset to each selected posture over
**5 seconds**, then holds it for **2 seconds**. It does not supply timestamps
for traversing the whole curve. The exported normalized action slew limit is
**1.25 per second**; it is retained as source metadata, not interpreted as
1.25 rad/s or a measured sweep speed.

Planning first connects the current hand state to the first waypoint, checks
the full path for collisions, and generates timing with MoveIt's iterative
time parameterization using `planning.hand_velocity`,
`planning.hand_acceleration`, and the model joint limits. No 5-second sweep
duration is assumed. Simulation replay also applies `simulation.replay_speed`,
as it does for other saved tasks. Real replay uses 1× speed.

For an explicit duration, the requested time includes the approach to the
first waypoint. Requests materially shorter than the generated timing at the
configured speed/acceleration limits are rejected. Tiny live-replanning
differences, up to 10 ms and 0.5% above the request, retain the safe timing
and log the actual duration. Longer requests stretch that timing. An explicit
duration overrides the simulation replay-speed multiplier; saved replay
honours it within the same small timing margin. Save/load sequence preserves it.

Every distinct imported waypoint is preserved through timing, saving and
replay. A path that collides in the current arm/object arrangement is rejected.
Saved replay reconnects from the live hand state and follows the entire path.
If the hand is still settling while a plan is checked, execution discards
the stale plan and retries from fresh feedback up to five times. The 0.03 rad
start check remains active; persistent drift stops the task before sending
the affected motion goal. Each retry rechecks and retimes the full path.

Regenerate the six files:

```bash
python3 app/export_ff_hand_trajectories.py --source /home/chenfeng/REAL_ROBOT_FF
```
