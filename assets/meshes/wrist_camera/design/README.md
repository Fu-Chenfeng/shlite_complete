# Recessed M5 collar concept

The two projecting screw ears have been replaced by side walls with recessed
tangential screws. Both M5 screws cross the 1.2 mm split and draw the halves
together. The blended outer contour is 147.6 mm wide, previously 170 mm.
Hole centers are at forearm X = ±67.2 mm, Y = 0, Z = 19.5 mm.

The design assumes **M5×12 socket cap screws**, head diameter 8.5 mm and height
5 mm, without washers. The printed through-holes are 6.0 mm in diameter and
each head enters through a 9.6 mm recess. Each opposite half
has an 8.3 mm across-flats hexagonal channel for a nominal 8 mm across-flats,
4 mm thick M5 nut. Hold the nut during assembly; the pocket prevents rotation.
The nut enters from forearm −Y, and the driver enters from +Y. The access
channels extend through the outer contour; they do not require a longer screw.
Check the actual screw head and nut dimensions before printing.

Only the insertion openings were enlarged (previously 5.5 mm through-holes and
9.1 mm head entries). The outer collar/support dimensions, hole centers,
M5×12 hardware, nut pockets and 6.8 mm camera mounting hole are unchanged.

The stack beneath the head is 4 mm printed web + 1.2 mm split + 2 mm printed
web + 4 mm nut = 11.2 mm. A 12 mm shaft extends 0.8 mm past the nut, inside
its access channel. The new head/nut pockets have at least approximately
1.8 mm of side cover locally. Clamp loading, layer orientation, material,
creep, fit and tightening torque have not been physically qualified.

The adapter interface, lower retaining lip, upper locating strip and official
D435 model are retained. The camera and seat have moved 80 mm toward the hand
and 10 mm radially outward. In `rh_forearm`, +Z points toward the hand and −Z
toward the UR5 arm: the optical origin is now Z = +40 mm instead of −40 mm.
The entire camera and support lie at Z > 0, leaving the arm side of the wrist
plane clear of those parts. The camera remains level across its width, with
8° pitch toward the hand axis. The same five 0.4 m optical viewpoints and
DefMapSim learning-crop alignment are retained. Each collar
half is a connected, closed Boolean solid. The printable export unions the
front collar, support and locator into one closed part; the rear clamp is a
second part. Physical fit and load strength remain unqualified.

`recessed_collar.py` and `housing-outline.json` reproduce the three changed
meshes without ROS or files from `output/`. Use Python with NumPy and
`manifold3d==3.3.2` installed, then run:

```sh
python assets/meshes/wrist_camera/design/recessed_collar.py /tmp/recessed-collar
```

`camera_support.py` reproduces the changed seat and conservative camera
planning envelope from the bundled `mount.json`, using only NumPy:

```sh
python assets/meshes/wrist_camera/design/camera_support.py /tmp/hand-side-camera
```

STL outputs use metres in `rh_forearm` coordinates. The collar generator checks
closed edges, connected collar halves and clearance from the modeled hardware.
`validation.json` records the independent full-manipulator path and depth checks.
These are sampled geometric checks, not a continuous swept-volume guarantee.
A separate 450-pose wrist stress check compares the old and new camera/support
under identical independent bend/roll sweeps. The new placement removes their
contacts with the wrist links in that check, but some extreme folds still
contact the forearm. It does not provide unrestricted wrist rotation.
The scan thumb posture uses THJ5 = 20° and THJ4 = 50° at the two thumb-base
joints, with THJ1/THJ2 unchanged. Separate thumb segmentation verifies zero thumb
pixels in all five 300×300 learning crops. Four crops contain no robot geometry;
the 0° crop retains base/shoulder background. Moving only the distal joints
THJ1/THJ2 cannot clear the proximal thumb segment. The projected thumb margin
for the base-joint adjustment is approximately 22 pixels.

The object is checked separately in both stereo views and color. The saved
final-view arm configuration was refined to avoid a right-camera obstruction.
The transition to 216° was also replanned after a dense full-robot check found
forearm-to-wrist-2 contact; this contact was independent of thumb posture.
See `thumb-clearance.json` for the posture and collision-check evidence.

Simulation enables the assembly with these production meshes at startup,
including visual/collision geometry and optical TF frames. The reusable xacro
macro remains optional, and the real-control container does not install it.

## Millimetre print exports

Ready-to-slice files are committed in [the printable directory](../printable/):
[two-part 3MF](../printable/d435_mount_mm.3mf),
[front frame STL](../printable/01_front_frame_mm.stl) and
[rear clamp STL](../printable/02_rear_clamp_mm.stl).

`export_print_parts.py` uses NumPy and `manifold3d==3.3.2` to generate two
watertight parts, translated onto the build plate without changing their size.
It corrects component winding and unions the overlapping front components,
then checks exported mesh topology, unchanged bounds and screw passages.

```sh
python assets/meshes/wrist_camera/design/export_print_parts.py output/camera-clamp-preview/printable-mm
```

The output contains `01_front_frame_mm.stl`, `02_rear_clamp_mm.stl`,
`d435_mount_mm.3mf`, printing notes and validation data. A ZIP bundle is written
beside the output directory. The front frame measures approximately
147.60 × 120.47 × 139.40 mm; the rear clamp is 147.60 × 57.80 × 25.00 mm.
Use these millimetre exports at 100% scale in the slicer, rather than the
metre-based simulation meshes. The 3MF contains both separate parts with an
8 mm layout gap, without a printer profile or generated supports. Check cradle
overhang supports, screw access and actual adapter fit before loading the mount.
