SHLITE D435 MOUNT - MILLIMETRE PRINT FILES

Print one front frame and one rear clamp. Components in each closed part:
01_front_frame: collar_left, locator_strip
02_rear_clamp: collar_right, support
The camera bracket is integrated with 02_rear_clamp.
The 3MF contains both parts as separate objects with an 8 mm layout gap.
It includes geometry only, without a printer profile or generated supports.

01_front_frame_mm.stl : 147.60 x 59.30 x 139.40 mm
02_rear_clamp_mm.stl : 147.60 x 79.40 x 77.00 mm

Import STL files as millimetres at 100% scale. The simulation STL assets
are in metres and are not the files to send directly to a slicer.
Each print part is translated onto Z=0, with the collar base down.
Inspect overhangs and provide build-plate supports below the camera cradle.
Avoid filling the screw bores, nut channels and cable relief with supports.

Hardware: two M5x12 screws (10.0 mm head diameter, provisionally 5 mm high)
and two square M5 nuts (10.0 mm wide, 4.5 mm thick), no washers.
The metal nuts provide the M5 threads. The printed clamp holes are smooth
clearance bores; do not tap them or add another thread in the plastic.
Screw heads enter from the thin rear/cable half (+Y). Square nuts enter
the front nut-side half from -Y. Fit the collar around
the cables, insert the nuts, tighten the M5x12 screws, then attach
the camera. This keeps the nut insertion side accessible.
The camera uses its separate 1/4-20 mounting screw; select its engagement
length for the actual camera. Metal hardware and camera are not printed.

M5 through-holes: 6.5 mm. Head entry: 12.2 mm. Nut channel: 10.8 mm wide.
Cable relief: {"side": "centre of thin +Y collar half", "width_mm": 50.0, "height_mm": 40.0, "corner_radius_mm": 0.0, "z_min_mm": 6.0, "z_max_mm": 46.0, "upper_bridge_mm": 8.0, "entry": "open to -Z; insert existing cables without unplugging", "physical_cable_measurements_confirmed": false, "bridge_top_mm": 54.0, "leg_width_mm": 8.0, "corner_style": "plain rectangular opening; no circular corner cutouts", "dimensions_requested_by_user": true, "circular_corner_reliefs": false, "minimum_bridge_mm": 8.0}
Dimensions awaiting physical confirmation: none
Camera mounting hole: 6.8 mm. The camera bracket sits on the rear upper bridge.
The complete 50 x 40 mm hand-cable exit stays below the camera and bracket.
Camera USB exits from its side. Its 300 x 300 learning crop is aligned
with the hand centreline at 0.4 m; the camera case is intentionally offset.

Mesh validity and screw passages were checked. This is a fit prototype:
physical fit, material, print tolerances and load strength require testing.

3MF format reference: https://github.com/3MFConsortium/spec_core
