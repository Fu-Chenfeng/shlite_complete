"""Headless, network-isolated Common scissors multi-seed planning check.

Uses the combined model with the wrist camera disabled. Synthetic joint states
and rejecting controller stubs supply read-only planning; no driver is launched.
"""
import copy
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
import xml.etree.ElementTree as ET
import xmlrpc.client

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'app'))
os.environ.update(ROS_MASTER_URI='http://127.0.0.1:11311', ROS_IP='127.0.0.1',
                  SHLITE_WORLD='assets/worlds/no_object.world')
os.environ.pop('ROS_HOSTNAME', None)
children, logs = [], []


def spawn(argv, name):
    log = open('/tmp/'+name+'.log', 'w+')
    logs.append(log)
    process = subprocess.Popen(argv, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    children.append(process)


try:
    spawn(['roscore'], 'custom-ik-core')
    master = xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI'])
    deadline = time.monotonic()+20
    while True:
        try:
            master.getPid('/custom_ik_check')
            break
        except OSError:
            if time.monotonic() > deadline:
                raise
            time.sleep(.1)
    import actionlib
    import moveit_commander
    import rospy
    from control_msgs.msg import FollowJointTrajectoryAction, FollowJointTrajectoryResult, JointTrajectoryControllerState
    from sensor_msgs.msg import JointState
    from custom_motion import configure_groups, plan_sequence
    from project_config import load_config

    rospy.init_node('custom_ik_offline_check', disable_signals=True)
    unexpected_goals, servers = [], []
    def reject(goal):
        unexpected_goals.append(goal)
        for server in servers:
            if server.is_active():
                server.set_aborted(FollowJointTrajectoryResult(error_code=-1))
    for prefix in ('ra', 'rh'):
        server = actionlib.SimpleActionServer('/%s_trajectory_controller/follow_joint_trajectory' % prefix,
            FollowJointTrajectoryAction, execute_cb=reject, auto_start=False)
        servers.append(server)
        server.start()
    config = load_config()
    spawn(['roslaunch', str(ROOT/'launch/real.launch'), 'gui:=false',
           'initial_z:='+str(config['robot']['initial_z']), 'initial_y:='+str(config['robot']['initial_y'])], 'custom-ik-model')
    deadline = time.monotonic()+30
    while not rospy.has_param('/robot_description'):
        if time.monotonic() > deadline:
            raise RuntimeError('Combined robot description did not load')
        time.sleep(.1)
    description = ET.fromstring(rospy.get_param('/robot_description'))
    names = [j.get('name') for j in description.findall('joint') if j.get('type') != 'fixed' and j.find('mimic') is None]
    links = {link.get('name') for link in description.findall('link')}
    assert not {'d435_link', 'wrist_camera_mount'}.intersection(links), 'Camera assembly must be disabled'
    original = json.loads((ROOT/'sequences/scissors_common_calibration.json').read_text())
    assert any(t.get('arm_goal_mode') == 'pose' and 'arm' in t['order'].split('_')
               and 'scissors_lite_4' in t['name'] for t in original['tasks']), 'Test must exercise Cartesian IK'
    home = original['tasks'][0]
    initial = dict(home['arm'], **home['hand'])
    positions = [initial.get(name, 0.0) for name in names]
    joint_pub = rospy.Publisher('/joint_states', JointState, queue_size=10)
    state_pubs = {p:rospy.Publisher('/%s_trajectory_controller/state' % p,
                                  JointTrajectoryControllerState, queue_size=10) for p in ('ra', 'rh')}
    def publish():
        while not rospy.is_shutdown():
            joints = JointState(name=names, position=positions)
            joints.header.stamp = rospy.Time.now()
            joint_pub.publish(joints)
            for prefix, publisher in state_pubs.items():
                message = JointTrajectoryControllerState()
                message.header.stamp = joints.header.stamp
                message.joint_names = [n for n in names if n.startswith(prefix+'_')]
                for point in (message.actual, message.desired, message.error):
                    point.positions = [initial.get(n, 0.0) for n in message.joint_names]
                publisher.publish(message)
            time.sleep(.02)
    threading.Thread(target=publish, daemon=True).start()
    rospy.wait_for_service('/compute_ik', timeout=60)
    rospy.wait_for_message('/joint_states', JointState, timeout=10)
    spawn([sys.executable, str(ROOT/'app/wrist_camera.py')], 'custom-ik-camera')
    deadline = time.monotonic()+30
    while not rospy.get_param('/wrist_camera/ready', False):
        if time.monotonic() > deadline:
            raise RuntimeError('Wrist camera collision rules were not applied')
        time.sleep(.1)
    subprocess.run([sys.executable, str(ROOT/'app/add_cell_obstacles.py')], check=True, timeout=30)
    moveit_commander.roscpp_initialize(sys.argv)
    robot = moveit_commander.RobotCommander()
    groups = {n:moveit_commander.MoveGroupCommander('right_'+n) for n in ('arm', 'hand')}
    configure_groups(groups, config['planning'])
    for repeat in range(3):
        document = copy.deepcopy(original)
        started = time.monotonic()
        planned = plan_sequence(robot, groups, document, config['planning'])
        assert len(planned) == 15, len(planned)
        assert not unexpected_goals, 'A read-only test attempted motion'
        print('COMMON IK CHECK %d/3 passed: %d tasks, %d actions, %.2f seconds, no motion' %
              (repeat+1, len(document['tasks']), len(planned), time.monotonic()-started), flush=True)
    moveit_commander.roscpp_shutdown()
except BaseException:
    for log in logs:
        log.flush()
        log.seek(0)
        print(log.name, log.read()[-5000:], file=sys.stderr)
    raise
finally:
    if 'rospy' in sys.modules:
        sys.modules['rospy'].signal_shutdown('Read-only IK check finished')
    for process in reversed(children):
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
