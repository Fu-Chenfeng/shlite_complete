#!/usr/bin/env python3
"""Install the simulation wrist assembly and configure its contact rules."""
import argparse
from pathlib import Path

MOUNT_LINK = 'wrist_camera_mount'
CAMERA_LINK = 'd435_link'
PARENT_LINK = 'rh_forearm'
INSTALL_MARKER = '<!-- shlite fixed wrist camera -->'
SIMULATION_MOUNT_CALL = '<xacro:shlite_wrist_camera parent="rh_forearm" enabled="true"/>'


def install_xacro(path):
    """Enable the sim container's assembly, preserving vendor source/license.

    The entrypoint invokes this installer only for SESSION_MODE=sim. Migrate
    the earlier implicit-disabled call when reusing an existing sim container.
    """
    path = Path(path)
    source = path.read_text()
    if INSTALL_MARKER in source:
        start = source.index(INSTALL_MARKER)
        tail = source[start:]
        previous = '<xacro:shlite_wrist_camera parent="rh_forearm"/>'
        updated = tail.replace(previous, SIMULATION_MOUNT_CALL, 1)
        if updated != tail:
            path.write_text(source[:start] + updated)
        return
    if source.count('</robot>') != 1:
        raise ValueError('Expected one robot element in ' + str(path))
    extension = '''
    <!-- shlite fixed wrist camera -->
    <xacro:include filename="/project/config/wrist_camera.urdf.xacro"/>
    <xacro:if value="${'$(arg side)' == 'right' and '$(arg robot_model)' == 'ur5'}">
        <xacro:shlite_wrist_camera parent="rh_forearm" enabled="true"/>
    </xacro:if>
'''
    path.write_text(source.replace('</robot>', extension + '</robot>'))


def mount_contact_matrix(original, robot_links):
    """Check the fixture against the robot/world; allow its two mating pairs."""
    from sim_contacts import contact_matrix
    names = sorted(set(robot_links) | {'rect_object', 'ground_plane_user'})
    result = original
    for part in (MOUNT_LINK, CAMERA_LINK):
        result = contact_matrix(result, [name for name in names if name != part],
                                part, allowed=False)
    result = contact_matrix(result, [PARENT_LINK, CAMERA_LINK], MOUNT_LINK, allowed=True)
    return result


def configure_contacts():
    import rospy
    import moveit_commander
    from moveit_msgs.msg import PlanningScene, PlanningSceneComponents
    from moveit_msgs.srv import (GetPlanningScene, GetPlanningSceneRequest,
                                ApplyPlanningScene, ApplyPlanningSceneRequest)
    rospy.init_node('wrist_camera_contacts')
    moveit_commander.roscpp_initialize([])
    try:
        rospy.wait_for_service('/get_planning_scene', timeout=120)
        rospy.wait_for_service('/apply_planning_scene', timeout=120)
        robot = moveit_commander.RobotCommander()
        names = robot.get_link_names()
        if not {MOUNT_LINK, CAMERA_LINK}.intersection(names):
            rospy.set_param('/wrist_camera/enabled', False)
            rospy.set_param('/wrist_camera/ready', True)
            rospy.loginfo('Wrist camera assembly disabled; no fixture geometry or collision rules loaded.')
            return
        if not {MOUNT_LINK, CAMERA_LINK, PARENT_LINK}.issubset(names):
            raise RuntimeError('Simulation robot description is missing the wrist camera assembly')
        request = GetPlanningSceneRequest()
        request.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        current = rospy.ServiceProxy('/get_planning_scene', GetPlanningScene)(request).scene
        diff = PlanningScene(is_diff=True)
        diff.robot_state.is_diff = True
        diff.allowed_collision_matrix = mount_contact_matrix(current.allowed_collision_matrix, names)
        if not rospy.ServiceProxy('/apply_planning_scene', ApplyPlanningScene)(
                ApplyPlanningSceneRequest(scene=diff)).success:
            raise RuntimeError('Could not apply wrist camera collision rules')
        rospy.set_param('/wrist_camera/enabled', True)
        rospy.set_param('/wrist_camera/ready', True)
        rospy.loginfo('Compact D435 and printed frame are fixed to rh_forearm; collision rules applied.')
        rospy.spin()
    finally:
        moveit_commander.roscpp_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--install-xacro', type=Path)
    args, _ = parser.parse_known_args()  # roslaunch adds __name/__log remappings.
    if args.install_xacro:
        install_xacro(args.install_xacro)
    else:
        configure_contacts()


if __name__ == '__main__':
    main()
