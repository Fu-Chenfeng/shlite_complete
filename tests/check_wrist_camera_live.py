"""Read-only verification of the mounted camera in an already running simulation."""
import json
import copy
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
import rospy
import moveit_commander
import tf2_ros
from tf.transformations import quaternion_matrix, euler_matrix
from gazebo_msgs.srv import GetModelProperties, GetLinkState
from moveit_msgs.srv import GetPlanningScene, GetPlanningSceneRequest, GetStateValidity, GetPositionFK, GetPositionFKRequest
from moveit_msgs.msg import PlanningSceneComponents

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'app'))
from camera_views import camera_targets
from project_config import load_config

assert os.environ.get('SESSION_MODE') == 'sim'
rospy.init_node('wrist_camera_live_check', anonymous=True)
assert rospy.get_param('/use_sim_time', False)
assert rospy.get_param('/wrist_camera/ready', False)
moveit_commander.roscpp_initialize([])
try:
    robot = moveit_commander.RobotCommander()
    description = ET.fromstring(rospy.get_param('/robot_description'))
    for name in ['wrist_camera_mount_joint', 'd435_joint']:
        assert description.find("joint[@name='%s']" % name).get('type') == 'fixed'
    properties = rospy.ServiceProxy('/gazebo/get_model_properties', GetModelProperties)('ur5srh')
    assert properties.success, properties.status_message
    assert {'wrist_camera_mount', 'd435_link', 'ra_wrist_3_link'}.issubset(properties.body_names), properties.body_names
    buffer = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(buffer)
    def tf_matrix(parent, child):
        value = buffer.lookup_transform(parent, child, rospy.Time(0), rospy.Duration(15)).transform
        result = quaternion_matrix([value.rotation.x, value.rotation.y, value.rotation.z, value.rotation.w])
        result[:3, 3] = [value.translation.x, value.translation.y, value.translation.z]
        return result
    expected = np.asarray(json.loads((ROOT / 'assets/meshes/wrist_camera/mount.json').read_text())['forearm_from_optical_mm'])
    expected[:3, 3] *= .001
    np.testing.assert_allclose(tf_matrix('rh_forearm', 'd435_depth_optical_frame'), expected, atol=1e-9)
    np.testing.assert_allclose(tf_matrix('ra_flange', 'd435_depth_optical_frame'), camera_targets(load_config())['flange_from_optical'], atol=1e-9)
    origin = description.find("joint[@name='d435_joint']/origin")
    expected_body = euler_matrix(*np.fromstring(origin.get('rpy'), sep=' '))
    expected_body[:3, 3] = np.fromstring(origin.get('xyz'), sep=' ')
    # The vendor URDF lumps its fixed rh_forearm adapter into the last UR5
    # wrist body. Our two preserved fixture bodies remain separate.
    expected_body = tf_matrix('ra_wrist_3_link', 'rh_forearm') @ expected_body
    actual = rospy.ServiceProxy('/gazebo/get_link_state', GetLinkState)(
        'ur5srh::d435_link', 'ur5srh::ra_wrist_3_link')
    assert actual.success, actual.status_message
    pose = actual.link_state.pose
    body = quaternion_matrix([pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w])
    body[:3, 3] = [pose.position.x, pose.position.y, pose.position.z]
    np.testing.assert_allclose(body, expected_body, atol=.002)
    request = GetPlanningSceneRequest()
    request.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
    matrix = rospy.ServiceProxy('/get_planning_scene', GetPlanningScene)(request).scene.allowed_collision_matrix
    def allowed(first, second):
        if first in matrix.entry_names and second in matrix.entry_names:
            return matrix.entry_values[matrix.entry_names.index(first)].enabled[matrix.entry_names.index(second)]
        defaults = dict(zip(matrix.default_entry_names, matrix.default_entry_values))
        values = [defaults[name] for name in (first, second) if name in defaults]
        return all(values) if values else False
    assert allowed('wrist_camera_mount', 'rh_forearm')
    assert allowed('wrist_camera_mount', 'd435_link')
    for part in ['wrist_camera_mount', 'd435_link']:
        for other in ['ra_forearm_link', 'ra_wrist_3_link', 'rect_object', 'ground_plane_user']:
            assert not allowed(part, other), (part, other)
    validity = rospy.ServiceProxy('/check_state_validity', GetStateValidity)(robot_state=robot.get_current_state(), group_name='')
    fixture_contacts = [(c.contact_body_1, c.contact_body_2) for c in validity.contacts
                        if any(n in (c.contact_body_1, c.contact_body_2) for n in ['wrist_camera_mount', 'd435_link'])]
    assert not fixture_contacts, fixture_contacts
    checked_views = []
    provenance = json.loads((ROOT / 'assets/meshes/wrist_camera/provenance.json').read_text())
    states_file = ROOT / 'assets/meshes/wrist_camera' / provenance['approved_scan_view_states']
    if states_file.is_file():
        tour = json.loads(states_file.read_text())
        check = rospy.ServiceProxy('/check_state_validity', GetStateValidity)
        fk = rospy.ServiceProxy('/compute_fk', GetPositionFK)
        for view in tour['views']:
            values = view['joint_state']
            state = copy.deepcopy(robot.get_current_state())
            state.joint_state.position = [values.get(name, value) for name, value in
                                         zip(state.joint_state.name, state.joint_state.position)]
            result = check(robot_state=state, group_name='')
            assert result.valid, [(c.contact_body_1, c.contact_body_2) for c in result.contacts]
            request = GetPositionFKRequest()
            request.header.frame_id = 'world'
            request.fk_link_names = ['d435_depth_optical_frame']
            request.robot_state = state
            response = fk(request)
            assert response.error_code.val == 1, response.error_code
            pose = response.pose_stamped[0].pose
            actual_view = quaternion_matrix([pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w])
            actual_view[:3, 3] = [pose.position.x, pose.position.y, pose.position.z]
            np.testing.assert_allclose(actual_view, view['camera_optical_to_world'], atol=1e-4)
            checked_views.append(view['azimuth_degrees'])
    assert checked_views == [0, 72, 144, 216, 288], checked_views
    print('WRIST_CAMERA_CHECK=' + json.dumps({'fixed_bodies_in_gazebo':True,
        'optical_tf_matches_planner':True,'camera_body_relative_position_error_m':float(np.linalg.norm(body[:3,3]-expected_body[:3,3])),
        'fixture_collision_rules_checked':True,'fixture_contacts':fixture_contacts,
        'full_robot_state_valid':validity.valid,'approved_camera_view_states_valid':checked_views,'motion_executed':False}))
finally:
    moveit_commander.roscpp_shutdown()
