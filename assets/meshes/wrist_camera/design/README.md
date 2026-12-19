# Upper-crossbar D435 mount

The camera bracket is integrated with the **rear (+Y) collar half**, on its upper
blue cable bridge. The camera sits above the rectangular hand-cable exit. Its
bottom is at forearm Z=54 mm, level with the bridge top; its depth optical origin
is `[35.11223550686018, 83, 66.5]` mm in `rh_forearm`. Pitch, sideways cant and
horizontal toe-in are zero.

The camera case is intentionally offset by approximately 17.66 mm. The **centre
of DefMapSim's 300×300 learning crop**, rather than the case centre, crosses the
hand/wrist centreline X=0 at a 0.4 m optical depth. Native depth is 848×480;
aligned depth is 640×480, with the fixed crop `[255, 96, 300, 300]`.
The five world optical viewpoints remain 0°, 72°, 144°, 216° and 288°, at the
existing 0.4 m distance and 30° orbit elevation. That orbit elevation is distinct
from the camera's zero mount pitch.

## Hardware and cable access

Use two **M5×12 screws with 10 mm heads** and two **10×10×4.5 mm square M5 nuts**.
Both collar halves have 6.5 mm shaft-clearance holes. Head entries are 12.2 mm;
square-nut insertion channels are 10.8 mm wide. The metal nuts provide the
threads; the plastic bores are smooth. The nominal shaft stack is 11.7 mm,
leaving 0.3 mm of a 12 mm screw beyond the nut; no washers are included.

Screws enter from the thin rear/cable half (+Y), and nuts enter the front half
from −Y. Fit the collar and tighten these screws before attaching the camera.
The D435 uses its separate 1/4-20 screw through a 6.8 mm clearance hole in the
4 mm camera seat; select that screw for the actual camera socket engagement.
Camera USB exits from its side, with both case ends left open.

The full **50×40 mm hand-cable opening** and the 40 mm outward space checked in
the design remain below the camera and bracket. The opening runs from Z=6 to
46 mm, with plain rectangular corners and an open −Z entrance. Its 8 mm upper
bridge reaches Z=54 mm. The original front locating strip and lower retaining
lip remain. Collar width is 147.6 mm; M5 axes are X=±67.2, Y=0, Z=19.5 mm.

## Printing

Print one [front collar/locator](../printable/01_front_frame_mm.stl) and one
[rear collar/camera bracket](../printable/02_rear_clamp_mm.stl), or use the
[two-object 3MF](../printable/d435_mount_mm.3mf). The
[ZIP bundle](../d435_mount_print_mm.zip) includes both formats and the print notes.
All print files are **millimetres at 100% scale**; simulation STL assets are metres.

The front part combines `collar_left` and `locator_strip`, approximately
147.60×59.30×139.40 mm. The rear part combines `collar_right` and `support`,
approximately 147.60×79.40×77.00 mm. Both exports are closed, connected solids,
translated onto Z=0. The 3MF lays them out with an 8 mm gap and contains geometry
only: no printer profile or generated supports. Inspect cradle overhang supports
and keep supports out of the cable opening, screw bores and nut channels.
Physical fit, print tolerances and strength still require a test print.

## Reproduction and validation

Generators use NumPy and `manifold3d==3.3.2`, with bundled assets only:

```sh
python assets/meshes/wrist_camera/design/recessed_collar.py /tmp/d435-collar
python assets/meshes/wrist_camera/design/camera_support.py /tmp/d435-support
python assets/meshes/wrist_camera/design/export_print_parts.py assets/meshes/wrist_camera/printable
python assets/meshes/wrist_camera/design/validate_print_access.py
```

The collar/support generator outputs use metres in `rh_forearm`. The exporter
unions the configured `print_components`, checks topology, dimensions and screw
passages, and writes the millimetre files. `assembly-access.json` independently
checks screw/nut insertion, driver access, camera-screw passage and the complete
hand-cable exit volume against those exported solids.

`validation.json` records 1,680 fixture-path samples and 1,674 full-robot samples
at a maximum 0.5° joint interpolation step, with zero collisions. Actual adapter,
palm and folded-finger surfaces were also checked. Both stereo channels and
colour retain unobstructed object views. All five learning crops contain zero
thumb, camera or frame pixels; only the 0° crop retains base/shoulder background.
The scan thumb pose remains THJ5=20° and THJ4=50°, with THJ1/THJ2 unchanged.

![Five approved learning depth crops](depth-views.png)

`scan-view-states.json` contains the approved endpoint states and world optical
poses. `tests/check_wrist_camera_live.py` checks them against the installed
Gazebo/MoveIt model without executing the tour. These are sampled geometric
checks, not continuous collision or physical strength guarantees.

The official D435 CAD and calibration are retained. Simulation loads the model,
collision geometry and optical TF frames automatically. The real-control
container does not install this assembly. No live image-sensor plugin is added;
the depth evidence uses the existing DefMapSim offline renderer. Historical
validation records are named by their earlier dates and camera poses.
