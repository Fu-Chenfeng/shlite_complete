"""Bound real arm execution time while accounting for the UR speed slider."""
from contextlib import contextmanager
import math
import os

from dynamic_reconfigure.client import Client
import rospy


@contextmanager
def real_arm_execution_timeout():
    # The active MoveIt process may predate the controller-list override.
    if os.environ.get('SESSION_MODE') != 'real' or rospy.get_param('/use_sim_time', False):
        yield
        return
    required = rospy.get_param('/shlite/arm_execution_duration_scaling', 3.0)
    if isinstance(required, bool) or not isinstance(required, (int, float)) or not math.isfinite(required) or required < 1:
        raise ValueError('Arm execution duration scaling must be finite and at least 1')
    controllers = rospy.get_param('/move_group/controller_list', [])
    arm = next((c for c in controllers if c.get('name', '').strip('/') == 'ra_trajectory_controller'), {})
    if 'allowed_execution_duration_scaling' in arm:
        if arm['allowed_execution_duration_scaling'] < required:
            raise RuntimeError('Loaded arm timeout override is too small; restart Real Control to load the new setting')
        yield
        return
    client = Client('/move_group/trajectory_execution', timeout=5)
    try:
        original = client.get_configuration(timeout=5)['allowed_execution_duration_scaling']
        changed = original < required
        try:
            if changed:
                client.update_configuration({'allowed_execution_duration_scaling': required})
                rospy.loginfo('Real arm execution timeout: %.2f x planned duration (restored after arm motion)', required)
            yield
        finally:
            if changed:
                client.update_configuration({'allowed_execution_duration_scaling': original})
    finally:
        client.close()
