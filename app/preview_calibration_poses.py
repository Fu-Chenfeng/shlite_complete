#!/usr/bin/env python3
"""Animate supplied calibration poses in an isolated G1M5 RViz model."""
import argparse
import json
from pathlib import Path
import subprocess
import time
import xml.etree.ElementTree as ET

import numpy as np
import rospkg
import rospy
from sensor_msgs.msg import JointState
from std_msgs.msg import Header
from tf.transformations import euler_matrix, quaternion_matrix, euler_from_matrix
from visualization_msgs.msg import Marker


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--tool', default='push_lite_3', choices=('push_lite_3', 'scissors_lite_4', 'spray_lite_4'))
    parser.add_argument('--method', default='local_pls_qp', choices=('local_pls_qp', 'common_qp'))
    parser.add_argument('--hold-s', type=float, default=1.5)
    parser.add_argument('--transition-s', type=float, default=1.0)
    args = parser.parse_args(rospy.myargv()[1:])
    if args.hold_s <= 0 or args.transition_s <= 0:
        parser.error('Preview durations must be positive')
    source = Path(__file__).resolve().parents[1]/'assets/calibration/20261210/source/data'/args.tool
    initial = json.loads((source/'initial_pose.json').read_text())
    tool = json.loads((source/'synergies.json').read_text())['tools'][args.tool]
    poses = json.loads(next(source.glob('ff_*.json')).read_text())
    targets = poses['methods'][args.method]['calibration_poses']
    description = Path(rospkg.RosPack().get_path('sr_description'))
    raw = subprocess.check_output([
        'rosrun', 'xacro', 'xacro', str(description/'robots/sr_hand.urdf.xacro'),
        'hand_type:=hand_g', 'hand_version:=G1M5', 'side:=right',
        'fingers:=th,ff,mf,rf', 'tip_sensors:=th=pst,ff=pst,mf=pst,rf=pst',
        'mid_sensors:=none', 'prox_sensors:=none', 'palm_sensor:=none'], text=True)
    model = ET.fromstring(raw)
    by_name = {j.get('name'): j for j in model.findall('joint')}
    by_child = {j.find('child').get('link'): j for j in model.findall('joint')}

    def axis_in_palm(joint):
        axis = np.fromstring(joint.find('axis').get('xyz'), sep=' ')
        while joint is not None:
            origin = joint.find('origin')
            rpy = np.fromstring(origin.get('rpy', '0 0 0'), sep=' ') if origin is not None else [0, 0, 0]
            axis = euler_matrix(*rpy)[:3, :3].dot(axis)
            parent = joint.find('parent').get('link')
            if parent == 'rh_palm':
                return axis/np.linalg.norm(axis)
            joint = by_child.get(parent)
        raise ValueError('Joint is not below the palm')

    signs = {}
    for name in poses['joint_names']:
        reference = tool['sim_joint_reference'][name]
        axis = np.asarray(reference['axis_in_palm_at_zero'])
        dot = float(np.dot(axis/np.linalg.norm(axis), axis_in_palm(by_name[name])))
        if abs(dot) < .99:
            raise ValueError('Joint axis mismatch: '+name)
        signs[name] = 1 if dot > 0 else -1
    values = []
    for target in targets:
        q = {n: signs[n]*(v-tool['sim_joint_reference'][n]['zero_rad'])
             for n, v in zip(poses['joint_names'], target['positions'])}
        for middle, distal in tool['sim_coupled_distal'].items():
            q[distal] = q[middle]
        values.append(q)

    # The dataset wrist reference corresponds to this G1M5 model's palm frame.
    wrist = initial['wrist']['world']
    world_palm = quaternion_matrix(wrist['quaternion_xyzw'])
    world_palm[:3, 3] = wrist['xyz_m']
    mount = by_name['rh_WRJ1'].find('origin')
    forearm_palm = euler_matrix(*np.fromstring(mount.get('rpy', '0 0 0'), sep=' '))
    forearm_palm[:3, 3] = np.fromstring(mount.get('xyz', '0 0 0'), sep=' ')
    world_forearm = world_palm.dot(np.linalg.inv(forearm_palm))
    prefix = 'calibration_preview__'
    # A light material keeps the finger geometry readable in the preview.
    for visual in model.findall('link/visual'):
        material = visual.find('material')
        if material is not None:
            visual.remove(material)
        material = ET.SubElement(visual, 'material', name='preview_grey')
        ET.SubElement(material, 'color', rgba='.65 .70 .76 1')
    for element in model:
        if element.tag not in ('joint', 'link') or element.get('name') == 'world':
            continue
        original_name = element.get('name')
        element.set('name', prefix+original_name)
        if element.tag == 'joint':
            for tag in ('parent', 'child'):
                link = element.find(tag)
                if link.get('link') != 'world':
                    link.set('link', prefix+link.get('link'))
            mimic = element.find('mimic')
            if mimic is not None:
                mimic.set('joint', prefix+mimic.get('joint'))
            if original_name == 'rh_world_joint':
                element.find('origin').set('xyz', ' '.join(map(str, world_forearm[:3, 3])))
                element.find('origin').set('rpy', ' '.join(map(str, euler_from_matrix(world_forearm))))
    rospy.init_node('calibration_pose_preview')
    ns = '/calibration_pose_preview'
    rospy.set_param(ns+'/robot_description', ET.tostring(model, encoding='unicode'))
    rospy.set_param(ns+'/state_publisher/ignore_timestamp', True)
    publisher = subprocess.Popen(['rosrun', 'robot_state_publisher', 'robot_state_publisher',
                                 '__ns:='+ns, '__name:=state_publisher'])
    state_pub = rospy.Publisher(ns+'/joint_states', JointState, queue_size=1, latch=True)
    label_pub = rospy.Publisher(ns+'/label', Marker, queue_size=1, latch=True)
    label = Marker()
    label.header.frame_id = 'world'
    label.type, label.action = Marker.TEXT_VIEW_FACING, Marker.ADD
    label.pose.orientation.w = 1
    label.pose.position.x, label.pose.position.y, label.pose.position.z = world_palm[:3, 3]+[0, 0, .14]
    label.scale.z = .018
    label.color.r, label.color.g, label.color.b, label.color.a = .9, .95, 1, 1
    joint_names = list(values[0])
    started = time.monotonic()
    rospy.set_param(ns+'/started_wall', time.time())
    print('Previewing %s / %s: %d poses, in source order; visualization only.' %
          (args.tool, args.method, len(values)), flush=True)
    try:
        while not rospy.is_shutdown():
            slot = args.hold_s+args.transition_s
            elapsed = time.monotonic()-started
            index = int(elapsed/slot) % len(values)
            phase = elapsed % slot
            blend = max(0, min(1, (phase-args.hold_s)/args.transition_s))
            following = (index+1) % len(values)
            q = [(1-blend)*values[index][n]+blend*values[following][n] for n in joint_names]
            stamp = rospy.Time.now()
            state_pub.publish(JointState(header=Header(stamp=stamp),
                                         name=[prefix+n for n in joint_names], position=q))
            label.header.stamp = stamp
            label.text = '%s / %s\nPose %02d / %02d%s' % (
                args.tool, args.method, index+1, len(values),
                ' -> %02d' % (following+1) if blend > 0 else '')
            label_pub.publish(label)
            rospy.set_param(ns+'/current_pose', index+1)
            time.sleep(1/30)
    finally:
        publisher.terminate()


if __name__ == '__main__':
    main()
