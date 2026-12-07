# Editable task sequences

Use **Save sequence** and **Load sequence** in the Custom trajectory task
controls to store and restore JSON files here, or choose another folder.
Saving does not plan or execute motion. A sequence includes its name, task
order, nested loops and repeat counts, recorded states, embedded finger
trajectories, and requested durations. The source FF folder is not needed
when loading an embedded path on another machine.

Loading validates the complete file against the editor's robot joints and
limits before replacing the current tasks and recordings. A failed or
cancelled load preserves the current sequence. Empty drafts and unfinished
empty loops can be saved and loaded; they must be completed before planning.

You can also load a planned run's `trajectories/<run>/task.json`. If it has
`loop_structure`, the editor restores that editable tree rather than listing
every expanded repetition. Existing motion files and global configuration
are not changed by loading a sequence.

To set an imported finger path's duration, double-click its task and edit
**Duration (seconds, 0 = automatic)**. A positive duration covers the entire
movement, including the approach from the current hand state to the first
waypoint. It is preserved in sequence files and saved runs. Requested times
materially shorter than MoveIt's timing at the configured speed/acceleration
limits are rejected. Live replanning may retain safe generated timing up to
10 ms and 0.5% above the request, logging the actual duration. Explicit
durations take precedence over the simulation replay-speed
multiplier; automatic durations keep the normal replay-speed behavior.

## Included workflows

| Editable sequence | Completed simulation recording |
|---|---|
| [push_common.json](push_common.json) | [push_common](../trajectories/push_common/task.json) |
| [push_local.json](push_local.json) | [push_local](../trajectories/push_local/task.json) |
| [scissors_local.json](scissors_local.json) | [scissors_local](../trajectories/scissors_local/task.json) |
| [spray_common.json](spray_common.json) | [spray_common](../trajectories/spray_common/task.json) |
| [spray_local.json](spray_local.json) | [spray_local](../trajectories/spray_local/task.json) |
| [tool_handling.json](tool_handling.json) | Editable template |
