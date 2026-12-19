# shlite_complete

A Docker-based workspace for a **UR5 arm with a four-finger Shadow Hand Lite**
(`hand_g`, `G1M5`). It provides Gazebo/RViz simulation, GraspIt-driven grasp
planning, saved trajectories, and replay on simulation or real hardware through
an existing hand-control NUC.

The five-stage task approaches the grasp, closes and tightens the fingers,
lifts with optional gravity alignment, then returns home. Project launchers
provide button controls for planning, replay, reset and shutdown.

## Installation

Use a Linux x86_64 desktop with X11 or XWayland. ROS runs inside Docker.

1. Install **Docker Engine and Compose v2** using the
   [Docker Ubuntu installation guide](https://docs.docker.com/engine/install/ubuntu/).
   Configure [Docker access for your login user](https://docs.docker.com/engine/install/linux-postinstall/)
   so `docker info` and `docker compose version` work without `sudo`.
2. Install the host dependencies:

   ```bash
   sudo apt update
   sudo apt install git python3 python3-yaml python3-gi gir1.2-gtk-3.0 \
     xdg-utils x11-xserver-utils gnome-terminal openssh-client
   ```

3. Clone and initialize:

   ```bash
   git clone https://github.com/Fu-Chenfeng/shlite_complete.git
   cd shlite_complete
   ./robotctl init
   ```

4. Get the runtime images:

   ```bash
   docker compose --profile sim pull sim
   ./robotctl build  # Build the UR5 image for real control; optional for simulation.
   ```

   To reproduce the tested images exactly, use the image archive procedure in
   [TRANSFER.md](docs/TRANSFER.md) instead. Fresh image builds may differ from
   `images.lock.json`.

5. Review [`config.yaml`](config.yaml) for the grasp, object, robot and network
   settings, and `.env` for Docker/display settings. Allow the GUI connection:

   ```bash
   ./robotctl gui
   ```

## Run

Open **`Simulation.sh`** or **`Real-Control.sh`** from the project folder
(right-click → **Run as a Program** in Ubuntu Files), or run:

```bash
./Simulation.sh
# For real hardware: ./Real-Control.sh
```

Choose a **World** in either panel before starting; the choice belongs to that
session and is not saved in `config.yaml`.

In simulation, click **Start**, then **Pick up trajectory**, or select a saved
trajectory and **Replay**. Replay waits for Enter before each stage; `q` quits.
Saved runs are included under [`trajectories/`](trajectories/).

**Custom trajectory** opens a task sequence editor after simulation starts. Add or
remove tasks with **+ / −**, capture RViz states, and double-click tasks to edit
arm/hand angles or read recorded goals. New tasks reuse the default pose captured
when the editor opens; **Use current state** reads a fresh pose when needed.
Tasks support **Arm then hand**, **Hand then arm**, **Hand only**, and **Arm only**.
The unused group's controls are disabled in either single-group mode.
**Import from file** loads CSV/JSON goals;
**Save state** in the task editor exports the edited goal for reuse. Six
REAL_ROBOT_FF path starts are included under `assets/states/real_robot_ff/`.
Select an imported or captured recording and click **Delete state** below the
state list to remove it from the current workflow.
Use **Ctrl/Shift** to select multiple states and drag them into the task list.
Each becomes a separate task in state-list order; drop between tasks or into a loop.
The task-list **Import motion** button beside **−** loads the six complete,
finger-only paths in `assets/hand_trajectories/real_robot_ff/`.
**Add loop** groups subtasks with a repeat count; select a loop to add or import
its subtasks, and double-click it to edit the count.
Drag tasks to change their order or move them into loops. **Ctrl/Shift-select**
multiple tasks and press **−** to delete them together. State import opens
`assets/states/` by default.
**Save sequence / Load sequence** preserve editable workflows as JSON under
`sequences/`. Imported finger tasks also have a duration field; 0 keeps
automatic timing, while a positive value requests seconds within the motion limits.
The revised [2026-12-10 pose set](assets/calibration/20261210/README.md)
provides ten separate states with Cartesian flange goals per method and tool under
`assets/states/calibration_20261210/`, plus ten independent start-to-pose trajectories per set
under `assets/hand_trajectories/calibration_20261210/`.
The [2026-12-11 evaluation set](assets/evaluation/20261211/README.md) provides
three embedded start states, 27 target states and 27 independent start-to-pose
hand trajectories under the corresponding `evaluation_20261211/` folders.
The simulation panel's **Import JSON** opens a file browser for FF pose JSON.
It saves separate states under `assets/states/<filename>/` and finger-only
trajectories under `assets/hand_trajectories/<filename>/` (without `.json`).
Tool, method and calibration/evaluation subfolders keep the pose sets separate.
An adjacent `initial_pose.json` supplies the arm reference using the current
tool placement; without it the saved states contain fingers only. Import works
with simulation stopped and preserves existing files on repeat imports.
Plan, execute and save with a default name
of `custom_YYYY-MM-DD_HH-MM-SS`; see the [custom trajectory workflow](contents.md#custom-trajectories).

**5 views + home** plans, executes and saves a wrist-camera tour around the object
in simulation. Adjust `camera_scan` in `config.yaml`; see the
[camera tour workflow](contents.md#five-view-camera-tour). Image capture is not connected yet.

The latest printed wrist-camera frame and D435 assembly load automatically in
simulation, including visuals, collision geometry and calibrated optical TF
frames. The rear upper-crossbar bracket keeps the hand-cable opening below the
camera clear and aligns the 300×300 depth crop with the hand centreline.
Restart an existing session to load robot-model updates. The real-control
container does not install this assembly.

Ready-to-slice [STL and 3MF files](assets/meshes/wrist_camera/printable/README.txt)
are bundled under `assets/meshes/wrist_camera/printable/`, in millimetres at 100%
scale. See the [design notes](assets/meshes/wrist_camera/design/README.md) for
M5×12 hardware assumptions, validation and reproducible exports.

For real hardware, first configure the NUC/UR5 connections and clock synchronization
using [NEW_MACHINE.md](docs/NEW_MACHINE.md) and the
[real-control workflow](contents.md#real-arm--hand). Stop simulation before
starting real control.

## Documentation

- [Detailed introduction, workflow and project contents](contents.md)
- [Configuration reference](docs/CONFIGURATION.md)
- [Trajectory format and replay behavior](docs/TRAJECTORIES.md)
- [Image transfer](docs/TRANSFER.md) · [Validation](docs/VALIDATION.md)

## License

Original code and documentation: [MIT](LICENSE).
Robot/model assets retain their upstream licenses; see
[third-party notices](THIRD_PARTY_NOTICES.md).
