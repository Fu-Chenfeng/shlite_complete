# Project details and usage

For installation and a quick start, see [README.md](README.md).

- [Configuration and launchers](#configuration-and-launchers)
- [Simulation](#simulation)
- [Custom trajectories](#custom-trajectories)
- [Five-view camera tour](#five-view-camera-tour)
- [Real arm and hand](#real-arm--hand)
- [Shared trajectories and sequence](#shared-trajectories-and-sequence)
- [Project contents](#project-contents)


UR5 + four-finger Shadow Hand Lite (hand_g G1M5): Gazebo simulation, simulation
planning/saving, real control through the existing hand NUC, and one shared replay
workflow. Linux with Docker Engine, Docker Compose v2 and an X11/XWayland desktop.

## Configuration and launchers

The shared settings are in **[`config.yaml`](config.yaml)**: object model/mesh,
pose, dimensions, color, environment obstacles, robot startup/home pose, network
addresses and planning targets. `.env` contains Docker images, host UID/GID and
display settings. See [CONFIGURATION.md](docs/CONFIGURATION.md) for examples.

Grasp source: `grasp.mode: graspit` reads `grasp.capture_file` (a project-relative TXT or JSON file). Set `mode: manual` to use the YAML pose and
joint maps. JSON capture mode also reads the saved optimum gravity direction.
Capture mode maps the hand relative to `object.pose` and uses
`capture_tighten_degrees` for the stage-3 J2 bend (the joint before each tip). Generate a new plan after
changing the capture. See [configuration](docs/CONFIGURATION.md).

Set `robot.initial_z` to the robot mounting height above the table (metres;
currently `0.012`, restart to apply), independently of the object/grasp.

Set `object.grasp_z_offset: 0.02` to raise only the object and grasp target by
2 cm. Reset simulation recreates the session at arm home and its initial hand and
world/object positions, including this offset.

`object.hand_collision` controls Gazebo physical contacts and planning stages
2–5. Planning Stage 1 always checks hand-object collisions. Simulation replay
disables MoveIt collision checks; real replay retains robot-table checks and
requires the table model in its scene. See [collision settings](docs/CONFIGURATION.md).
Restart simulation after changing physical contact settings.

```bash
cd ~/shlite_complete
./robotctl init
# Review config.yaml (especially network) and the generated .env.
./robotctl gui
./robotctl verify-images
```

In Ubuntu's **Files** app, open **Home → shlite_complete**, right-click
**`Simulation.sh`** and choose **Run as a Program**. For real control, do the same
with **`Real-Control.sh`**. These executable launchers ship inside the project and find `robotctl` beside them,
so they work after copying or moving the folder without installation or path
updates. Each opens a native control panel with
Start, task check, step-by-step Replay, Status, Edit config.yaml and Shut down
buttons and a Saved trajectories dropdown. Simulation also offers Pick up
trajectory and Reset simulation. No commands need to be
typed for everyday sessions. The optional `./robotctl shortcuts` command only
regenerates the launchers inside the project; it writes no external shortcuts.

Both panels have a **World** dropdown with **tofu**, **tofu no collision**,
**tofu cell**, and **no object**. The **no object** world uses the tofu scene
without its tofu object, in both Gazebo and the real MoveIt scene.
Choose before starting: simulation loads that Gazebo
world, and real control uses its environment in the MoveIt scene. The choice
is kept for that panel's session, including simulation resets; it is not stored
in `config.yaml`. Shut down the session to choose another world.

Start real hardware launches ROS core, the NUC hand loop, UR5 driver, adapter and
MoveIt in order, waiting for readiness. Keep the hand clear during calibration;
start the External Control program on the pendant when prompted. Startup never
replays a task. Replay opens a terminal for Enter/q stage prompts. Simulation
shutdown and Reset stay available during startup, planning, replay and terminal prompts;
it cancels the task wait and stops the simulation container. For real hardware,
finish or quit the task and close its terminal before shutdown. Keep the panel
open until shutdown completes; real shutdown retains the original hand calibration.
SSH access must already work (unlock an encrypted key in your SSH agent first).

Host desktop controls require `python3-yaml`, `python3-gi`, `gir1.2-gtk-3.0`,
`xdg-utils` and a terminal such as `gnome-terminal`. The command-line workflow
below is also available; it requires `python3-yaml` but does not require GTK.

For image transfer and new-PC hardware setup, see
[TRANSFER.md](docs/TRANSFER.md) and [NEW_MACHINE.md](docs/NEW_MACHINE.md).
`up` starts idle workstation containers; hardware starts only with the explicit
`real nuc` and `real ur5` commands. Stop the old project's sessions before use.
The saved runs in `trajectories/` are included in the repository. Validation scope is recorded in [VALIDATION.md](docs/VALIDATION.md).

## Simulation

**Terminal 1:**

```bash
cd ~/shlite_complete
./robotctl sim up
./robotctl sim start
```

Wait for Gazebo, RViz and MoveIt. **Terminal 2:**

```bash
cd ~/shlite_complete
./robotctl sim plan       # plan, save and execute the five-stage task in Gazebo
```

Planning inputs are in `config.yaml`: `robot.home_joints` for the arm home,
`grasp` for the world-frame palm pose and both hand joint targets, and `planning`
for motion settings including the currently configured 0.20 m lift.
GraspIt plans save to a folder named after the input file, e.g. `trajectories/grasps/`.
Repeated saves add `_001`, `_002`, etc. Manual plans use `YYYY-MM-DD_HH-MM-SS`
(Tokyo time). Each folder has `arm/` and `hand/` inside; earlier runs are preserved.
Replay uses the latest completed five-stage run by default; set `trajectories.replay_run`
in `config.yaml` to a saved folder name to select another five-stage run.
To replay the currently saved task instead of generating another:

```bash
./robotctl sim check
./robotctl sim replay     # Enter before each stage; q quits between stages
# Or: ./robotctl sim run  # all stages, sequentially, without prompts
```

Shutdown, from another terminal:

```bash
./robotctl sim shutdown
```

The default **tofu** world is `assets/worlds/open.world`, copied from your usual
`my_world_no_ob.world`. To use the cell-obstacle variant:
`./robotctl sim start world:=/project/assets/worlds/cell.world`.

## Custom trajectories

Start simulation, wait for readiness, then click **Custom trajectory**.

1. On the left, **+** appends a task and **−** deletes the selected task. A new
   task copies the default pose captured when the editor opened, without another live-state read.
   **Import motion**, beside −, appends complete finger trajectories as
   hand-only tasks. Choose from the six files in
   `assets/hand_trajectories/real_robot_ff/`. These preserve all waypoints and
   do not command an arm or wrist pose. Double-click one to inspect its points.
   **Add loop** creates an expandable loop row. Double-click it to set its
   name and repeat count. Select the loop, then use **+**, **Import motion**,
   or **Add loop** to add subtasks inside it. Selecting an existing subtask
   adds new items to that same loop. Drag tasks to reorder them or move them
   inside/outside loops. Ctrl/Shift-select multiple tasks to move a group or
   press **−** to delete the selection. Selecting a loop and its children
   deletes the loop once. **Move into loop** and **Move out** remain available.
   **Save sequence** writes the editable task tree to JSON without planning
   or moving. **Load sequence** restores its tasks, loops, recorded states,
   embedded finger paths, and durations, replacing the current editor contents
   only after the entire file is validated. Files default to `sequences/`;
   you can also choose an existing run's `task.json`. Empty drafts can be
   saved, but empty loops must be completed before planning.
2. On the right, **Capture RViz state** records the editable goal pose shown in
   RViz's MotionPlanning display, including both arm and hand joints. Set the
   arm/hand goals using RViz's interactive markers or Joints tab before capture.
   **Capture live state** records the simulated robot's actual joint feedback.
   **Import from file**, beside Capture live state, loads one or more CSV or
   JSON state files into the same recorded-state list. Select a recording to
   inspect its angles or Cartesian arm goal. Files are validated against the
   current robot's joint names and limits before any recordings are added.
   **Ctrl/Shift-select** multiple recordings and drag them to the task list to
   create one task per state, in state-list order. Drop between existing tasks
   to insert there, inside a loop row to append subtasks, or on blank space to
   append to the root sequence. Full states create arm-then-hand tasks, preserving
   joint or Cartesian arm goals; finger-only states create hand-only tasks.
   The source recordings remain available. Select recordings and use
   **Delete state** to remove them from the recorded-state list.
3. Double-click a task to open its editor. Use **Specify arm goal using** to
   choose **Arm joint angles** or **End-of-arm position and orientation**.
   Pose targets describe the arm flange (`ra_flange`) in the **world** frame:
   XYZ in **metres**, roll/pitch/yaw in **degrees**. Joint angles are also in
   degrees, with joint limits shown in tooltips. **Use current state** refreshes
   the arm angles, flange pose and hand angles from simulation.
   Select a recorded state, then click
   **Read hand goal** or **Read arm goal** to copy only that group's angles.
   Edit any angle manually and click **Apply**. **Save state**, beside Use
   current state, exports the edited goal to CSV or JSON and adds it to the
   recorded-state list for reuse. Saving a state does not apply the task or
   execute motion. Choose **Move arm, then hand**, **Move hand, then arm**,
   **Hand only**, or **Arm only**. Single-group modes keep the other group
   in place and disable its editing controls. Entered goals are retained when
   switching modes, and the selected mode is preserved by sequence save/load.
4. Set the trajectory name, then click **Plan, execute & save**. The entire
   sequence is planned from consecutive endpoints before execution starts.
   Cartesian arm goals explicitly try multiple IK starting guesses using
   `planning.approach_ik_attempts` and `planning.approach_ik_timeout` (64 and
   0.1 seconds by default). Distinct solutions are checked for whole-robot
   collisions with the preceding task's finger pose. The planner then tries
   joint paths to the valid solutions and verifies the final Cartesian pose.
   The terminal reports seed progress, candidate attempts, and successful plans.
   Immediately before each movement, its path is replanned from the live
   robot state to the validated joint endpoint. Execution retains the
   0.03 rad start-state tolerance; the refreshed paths are saved in the run.
   If the robot drifts during planning, a stale plan is discarded and rebuilt
   from fresh feedback, with at most five attempts before stopping. No motion
   goal is sent until the start matches within 0.03 rad. Imported path retries
   repeat the full waypoint, collision and timing checks. A persistent-drift
   error identifies the joint and measured difference.
   **Plan & save** saves the planned sequence without moving the robot.

The default name is `custom_YYYY-MM-DD_HH-MM-SS` in Tokyo time. Runs are saved
under `trajectories/<name>/`, with suffixes to preserve existing runs. Each run
contains arm/hand trajectories, saved hand targets and a `task.json` with the
task sequence, captured states and planning settings. Custom runs appear in the
main **Saved trajectories** dropdown and use the same **Check saved task** and
**Replay saved task…** controls; replay prompts once per custom task.
Saved replay uses its existing workflow in simulation and real control:
the arm moves to each saved path's start before following it, while the hand
replans from live feedback to each saved joint goal.
Imported finger trajectory tasks reconnect from live feedback and follow the
full imported path instead of only its final joint goal.
Double-click an imported path to set **Duration (seconds, 0 = automatic)**.
Positive values specify the complete movement time, including the approach
to its first waypoint. MoveIt first generates timing within the configured
speed/acceleration limits. Requests materially shorter than that timing are rejected;
longer requests stretch the trajectory while preserving its waypoints.
If live replanning requires a slightly longer time, the safe generated timing
is retained and logged, up to 10 ms and 0.5% above the request. This avoids
stopping a loop for millisecond timing variation while preserving speed limits.
Explicit durations also apply during saved replay, overriding the simulation
replay-speed multiplier for that task. Automatic timing has no fixed 5-second
duration and keeps the usual replay-speed behavior.

### Loops

A loop executes all its subtasks in order for the specified total number of
repetitions: a count of 3 means three executions of the body. Loops may contain
ordinary arm/hand tasks, imported finger trajectories, and other loops. Each
iteration connects from the endpoint of the preceding task; execution still
refreshes each movement's start from live feedback with the 0.03 rad check.

The repeat-count editor accepts 1–1000. Planning rejects empty loops, more
than 10 nested levels, and sequences exceeding 10,000 expanded task executions.
Select a subtask and use **Move out** to place it immediately after its parent
loop. Select any task and use **Move into loop** to choose its destination;
a loop cannot be moved into itself or one of its descendants. Deleting a loop
removes its entire body.

Sequence JSON represents a loop as
`{"type": "loop", "name": "Repeat grasp", "repeat": 3, "tasks": [...]}`.
Planning expands repetitions into independent task occurrences with unique
trajectory filenames. Saved `task.json` retains the editable hierarchy in
`loop_structure`, while its `tasks` and `stages` contain the expanded execution
order. This preserves independently resolved arm endpoints for every repetition
and lets saved replay run the same repetitions in simulation or real control.

Restart an existing simulation after installing this feature to load the RViz
goal bridge. The bridge builds inside the simulation container at startup.

### Importing and saving states

The task-list importer accepts `hand_trajectory_v1` JSON: `name`, `unit: "rad"`,
all 16 `joint_names`, and `points` containing `positions` arrays in that order.
These paths are untimed. MoveIt generates timing using the hand velocity and
acceleration settings after checking the path in the current scene. The FF
source's 5-second move and 2-second hold apply to independent trials, not a
continuous sweep. See the [six finger paths](assets/hand_trajectories/real_robot_ff/README.md)
for conversion and speed details.

The separate importer beside **Capture live state** loads static states:

CSV files use `group,joint,value,unit`, with one joint per row. Specify every
arm and hand joint for this robot. Use `deg` or `rad` explicitly on each angle:

```csv
group,joint,value,unit
arm,ra_shoulder_pan_joint,-50,deg
arm,ra_shoulder_lift_joint,-120,deg
```

The example shows only the first two rows; include the remaining four arm
joints and all 16 hand joints. **Save state** writes a complete template.
For Cartesian arm goals, replace the arm joint rows with six `arm_pose` rows
whose joint fields are `x`, `y`, `z`, `roll`, `pitch`, and `yaw`. XYZ uses `m`;
rotation uses `deg` or `rad`. These describe `ra_flange` in `world`.

JSON state files use `version: "robot_state_v1"`, `unit: "rad"` or `"deg"`,
and `arm` and `hand` joint dictionaries. Optional `name` labels the recording.
For Cartesian goals, set `arm_goal_mode: "pose"`, `arm: {}`, and `arm_pose`
with `frame: "world"`, `link: "ra_flange"`, `position` in metres, and `rpy`
in radians. The top-level `unit` applies to joint dictionaries. Saving a
Cartesian goal omits cached arm joint angles, because they do not represent
the edited Cartesian target.

Six [REAL_ROBOT_FF start files](assets/states/real_robot_ff/README.md) are
included: two named paths per tool, sharing three distinct start poses.
State import defaults to `assets/states/`; open its `real_robot_ff/` subfolder
to select these files. They preserve the original world wrist
poses as converted flange goals, along with the hand angles. MoveIt resolves
the arm angles during planning; a source pose may need frame registration
to fit the current robot workspace. These CSV files are starting goals,
not planned or timed trajectories.

Command-line equivalents:

```bash
./robotctl sim custom-capture --source rviz
./robotctl sim custom-capture --source current
./robotctl sim custom-plan --sequence /project/path/to/sequence.json --execute
```

Sequence JSON uses `version: "custom_v1"`, `name`, and a nonempty `tasks` list.
Each task has `name`, `order` (`arm_hand` or `hand_arm`), and complete `arm` and
`hand` joint dictionaries in **radians**. Optional `arm_goal_mode: "pose"` uses
`arm_pose` with `frame: "world"`, `link: "ra_flange"`, `position: [x, y, z]`
in metres and `rpy: [roll, pitch, yaw]` in radians. Planning resolves pose targets
to arm joint endpoints for saved-path validation and replay. Saved `task.json` files can also serve
as sequence inputs. Collision checking uses the current MoveIt scene.
Imported finger tasks instead use `order: "hand"`, `arm: {}`, their final
`hand` joint map, and a complete `hand_path` in the `hand_trajectory_v1`
format. They contain no `arm_pose`. These tasks can be mixed with ordinary
arm/hand tasks in the same sequence.

## Five-view camera tour

In the simulation panel, click **5 views + home**. It plans the entire sequence
before moving, then executes and saves it:

1. Close the hand to the camera fist posture.
2. Move the arm home, then visit camera azimuths **0°, 72°, 144°, 216°, 288°** in order.
3. Return the arm home, keeping the fist closed throughout all arm movements.

The fist is defined by `camera_scan.fist_joint_angles`, independently of the
object's grasp settings. The planner checks the closing motion first, then
uses its end state for every arm IK and path check. The complete sequence is
planned before execution begins.
The two thumb-base joints are set to **THJ5 = 20° and THJ4 = 50°**, clearing the
thumb from all five fixed learning crops while retaining the distal settings.

All segments use collision checking, including hand-object checking even when
`object.hand_collision` is false. Several IK configurations are tried at each
view; if a later segment or return home fails, the planner tries another branch.
If no complete route is found within the search budget, it stops before motion.
Reset and shutdown remain available during the task.

`camera_scan` in `config.yaml` controls the orbit distance (0.4 m), elevation
(30°), yaw, image roll, pause at each view, IK attempts and planning budget.
`roll_degrees: 180` turns each view upside down around its optical axis while
preserving the optical center and viewing direction. Set it to `0` for the
original DefMapSim image orientation. Camera calibration
is relative to **ra_flange**: `mount_translation` is the depth optical center;
`mount_forward` and `mount_up` define its viewing direction and roll. The compact
D435 assembly has its optical center at `[0.0665, -0.0351122355, -0.083]` m in flange
coordinates and uses `roll_degrees: 0` for DefMapSim orientation. It has zero mount
pitch and sideways cant. The rear collar carries the camera above its rectangular
cable opening; the camera case is offset to centre the 300×300 learning crop on
the hand centreline at 0.4 m.
The printed collar, locating strip, support and M5×12 fasteners are fixed to
`rh_forearm`; the physical camera is `d435_link`, with
`d435_depth_optical_frame` at the calibrated left-IR viewpoint. Geometry is
bundled under `assets/meshes/wrist_camera/`. The assembly loads automatically
in simulation, with geometry and optical TF links in Gazebo, RViz and MoveIt.
The real-control container does not install it. Restart simulation after
robot-model changes. The
`object_center_local` default is the tofu model's convex-hull center in metres;
change it when changing the model. The world-space target includes the object's
pose and `grasp_z_offset`. `reference_offset_right` reproduces DefMapSim's calibrated
3.5 cm offset from its camera reference to the depth optical center.

The complete fist-held tour and return home have been checked at these exact
targets. See [mount validation](assets/meshes/wrist_camera/design/validation.json)
and [thumb clearance](assets/meshes/wrist_camera/design/thumb-clearance.json)
for collision checks and complete learning-crop visibility evidence.

After pressing **5 views + home**, five transparent yellow cones mark the camera views in Gazebo and RViz's
**Camera views** display. Each pointed tip is at the depth optical center;
its circular base extends 12 cm along the camera viewing direction, with a
4 cm radius. These are direction indicators, not calibrated camera fields of
view, and have no collision geometry. Planning updates them to match the
current targets. The cones stay hidden at simulation startup and are cleared
on reset.

Runs are stored as `trajectories/camera_views`, `camera_views_001`, and so on,
with arm/hand trajectory files and `camera_scan.json` containing the ordered
motions, camera poses and settings. They are marked separately in the saved-run
list and are not passed to the five-stage grasp replay. The attached camera and
frame have collision geometry; only their mating contacts are allowed.
**The live simulation does not yet render or record depth images.**

Optional terminal equivalents:

```bash
./robotctl sim camera-plan --execute  # Same as the button.
./robotctl sim camera-plan            # Plan and save without moving.
```

## Real arm + hand

Connect the laptop to the NUC network and the UR5 network. Check `config.yaml` and NUC
clock synchronization as described in [NEW_MACHINE.md](docs/NEW_MACHINE.md).
Finish and stop the simulation first. Keep the hand clear during calibration.

**Terminal 1:**

```bash
cd ~/shlite_complete
./robotctl real up
./robotctl real core
```

Wait for `started core service [/rosout]`. In **separate terminals**, each from
`~/shlite_complete`, run in order:

```bash
# Terminal 2: real hand hardware; wait for initialization
./robotctl real nuc

# Terminal 3: real UR5 driver; start the usual External Control program on the pendant
./robotctl real ur5

# Terminal 4: arm joint/action adapter
./robotctl real adapter

# Terminal 5: combined arm-and-hand MoveIt + RViz
./robotctl real moveit
```

Leave these terminals running. In **terminal 6**:

```bash
cd ~/shlite_complete
./robotctl real obstacles
./robotctl real check
./robotctl real status
```

Confirm RViz matches the physical assembly and the UR5's scaled trajectory
controller is `running`. Then replay:

```bash
./robotctl real replay    # Enter executes the next stage; q quits between stages
# Or: ./robotctl real run
```

Finish motion and quit replay. Keep the other terminals open, then run:

```bash
./robotctl real shutdown
```

This performs the original hand shutdown calibration, stops all ROS nodes on
this session's master, and stops the NUC and workstation containers. The laptop,
NUC and UR control box stay powered on. If calibration or SSH fails, the command
stops at that failure so you can inspect it. Do not close ROS core first.
If the real core has already exited, shutdown finishes container cleanup without
attempting calibration. Repeating shutdown is supported and does not contact a
running simulation master. After containers stop, the panel closes lingering
local launchers and SSH clients.

## Shared trajectories and sequence

Both modes use **`app/replay.py`** and **`trajectories/`**. Grasp recordings use
the following sequence; custom recordings use their saved task order:

1. Move `rh_THJ5`, `rh_THJ4`, and each finger's J4 to their full grasp targets;
   move other hand joints toward their targets by `planning.approach_hand_fraction`
   (for example, `0.6` means 60%), then move the arm so
   `rh_palm` reaches `grasp.translation` and `grasp.orientation`.
2. Close the fingers to `grasp.joint_angles`.
3. Apply `grasp.tightened_joint_angles` (capture mode: finger/thumb J2 joints +`capture_tighten_degrees`).
4. Lift the palm by `planning.lift_distance` (currently **0.20 m**) along world Z,
   rotating during the lift to align the captured gravity direction with world-down
   when `planning.lift_align_gravity` is enabled.
5. Return the arm to `robot.home_joints`, then set every hand joint to zero.

Replay prompts once before each stage; stages 1 and 5 each complete both actions
in order. New recordings replay the exact saved hand preparation posture.
A failed action stops the sequence. Real arm replay retains the saved timing;
simulation replay scales arm and hand motion with `simulation.replay_speed`
(default 3×). Hand motions use the absolute targets saved with the recording. Later config edits
apply to newly planned runs. Each run contains `task.json` with its five-stage
format and config snapshot; legacy recordings are rejected by this workflow.
See [TRAJECTORIES.md](docs/TRAJECTORIES.md) for files and settings.

## Project contents

| Path | Purpose |
|---|---|
| `config.yaml` | Object, scene, robot, network and planner definitions |
| `Simulation.sh`, `Real-Control.sh`, `app/control_panel.py` | Project launchers and button controls |
| `compose.yaml`, `.env.example`, `robotctl` | Compose services and host commands |
| `app/` | Planner, shared replay, controller adapter and diagnostics |
| `launch/` | Simulation, combined MoveIt and original UR driver launch |
| `assets/`, `config/` | Worlds, models and robot/controller configuration |
| `trajectories/<run>/arm`, `trajectories/<run>/hand` | Named or timestamped saved runs, included in the repository |
| `docker/` | Shadow startup and self-contained UR5 Dockerfile |
| `docs/` | New-machine registration, transfer and trajectory reference |
| `tests/`, `images.lock.json` | Offline validation and tested image identities |

No source directory outside this project is required. The existing NUC retains
its own `dexterous_hand` container, hand calibration and hardware configuration.
This project is a workstation transfer, not a NUC backup.

## License

Original project code and documentation are available under the [MIT license](LICENSE).
Upstream robot configuration and model files retain their original licenses;
see [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
