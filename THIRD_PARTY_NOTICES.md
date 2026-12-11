# Third-party notices

The root MIT license covers original shlite_complete project code and documentation.
Files carrying upstream copyright or license notices retain their original terms.

- `config/hand/*.yaml` contains Shadow Robot Company configuration. Its original
  copyright notices and BSD redistribution conditions are retained in each file.
- `config/ur_macro.xacro` is derived from the ROS-Industrial/Universal Robots
  `ur_description` model. The original author and contributor comments are
  retained. Its upstream license is included in `LICENSES/ur_description.txt`:
  https://github.com/ros-industrial/universal_robot/blob/noetic-devel/ur_description/LICENSE.
- ROS, Gazebo, MoveIt, the Shadow workstation image and UR driver are runtime
  dependencies with their own licenses. Their source and container image contents
  are not relicensed by this project's MIT license. Image archives are not stored
  in this Git repository.
- `assets/meshes/wrist_camera/d435.dae` is the original RealSense D435 visual
  mesh from `realsenseai/realsense-ros`, used under Apache-2.0. Its license is
  included as `assets/meshes/wrist_camera/LICENSE.realsense-ros`; source URL and
  hashes are recorded alongside it in `provenance.json`.
