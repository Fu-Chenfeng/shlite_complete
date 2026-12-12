"""Timeout changes are bounded to real arm execution and restored on failure."""
import os
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'app'))
import arm_execution_timeout as timeout


class ArmExecutionTimeoutTest(unittest.TestCase):
    def parameters(self, name, default=None):
        return {'/use_sim_time': False, '/move_group/controller_list': []}.get(name, default)

    def test_restores_original_timeout_after_success_and_failure(self):
        for fail in (False, True):
            client = Mock()
            client.get_configuration.return_value = {'allowed_execution_duration_scaling': 1.2}
            with self.subTest(fail=fail), patch.dict(os.environ, SESSION_MODE='real'), \
                    patch.object(timeout.rospy, 'get_param', side_effect=self.parameters), \
                    patch.object(timeout.rospy, 'loginfo'), patch.object(timeout, 'Client', return_value=client):
                try:
                    with timeout.real_arm_execution_timeout():
                        client.update_configuration.assert_called_once_with({'allowed_execution_duration_scaling': 3.0})
                        if fail:
                            raise RuntimeError('arm failed')
                except RuntimeError as exc:
                    self.assertTrue(fail)
                    self.assertEqual(str(exc), 'arm failed')
                self.assertEqual(client.update_configuration.call_args_list[-1].args,
                                 ({'allowed_execution_duration_scaling': 1.2},))
                self.assertEqual(client.update_configuration.call_count, 2)
                client.close.assert_called_once()

    def test_simulation_does_not_change_timeouts(self):
        with patch.dict(os.environ, SESSION_MODE='sim'), patch.object(timeout, 'Client') as client:
            with timeout.real_arm_execution_timeout():
                pass
            client.assert_not_called()

    def test_loaded_arm_override_needs_no_global_change(self):
        def parameters(name, default=None):
            if name == '/move_group/controller_list':
                return [{'name': 'ra_trajectory_controller', 'allowed_execution_duration_scaling': 3.0}]
            return self.parameters(name, default)
        with patch.dict(os.environ, SESSION_MODE='real'), \
                patch.object(timeout.rospy, 'get_param', side_effect=parameters), patch.object(timeout, 'Client') as client:
            with timeout.real_arm_execution_timeout():
                pass
            client.assert_not_called()

    def test_existing_larger_timeout_is_preserved(self):
        client = Mock()
        client.get_configuration.return_value = {'allowed_execution_duration_scaling': 4.0}
        with patch.dict(os.environ, SESSION_MODE='real'), \
                patch.object(timeout.rospy, 'get_param', side_effect=self.parameters), \
                patch.object(timeout, 'Client', return_value=client):
            with timeout.real_arm_execution_timeout():
                pass
            client.update_configuration.assert_not_called()
            client.close.assert_called_once()
