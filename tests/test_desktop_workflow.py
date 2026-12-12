"""Host-only configuration and desktop orchestration checks. Never starts ROS."""
import copy
import importlib.machinery
import importlib.util
import os
from pathlib import Path
import shutil
import subprocess
import json
import sys
import tempfile
import threading
import unittest
from unittest.mock import Mock, patch
import xml.etree.ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'app'))
import project_config as settings
from desktop_session import Cancelled, Session
from desktop_shortcuts import script_entries

loader = importlib.machinery.SourceFileLoader('desktop_test_robotctl', str(ROOT / 'robotctl'))
spec = importlib.util.spec_from_loader(loader.name, loader)
ctl = importlib.util.module_from_spec(spec)
loader.exec_module(ctl)


class RealNetworkTest(unittest.TestCase):
    def test_unassigned_address_blocks_startup_before_docker_or_ros(self):
        for command in ('preflight', 'up', 'core'):
            with self.subTest(command=command), \
                    patch.object(ctl.socket, 'socket') as socket_factory, \
                    patch.object(ctl, 'compose') as compose, \
                    patch.object(ctl, 'ensure_no_master') as master, \
                    patch.object(ctl, 'ros_command') as ros:
                socket_factory.return_value.__enter__.return_value.bind.side_effect = OSError('Cannot assign requested address')
                with self.assertRaisesRegex(ctl.UserError, '10.9.11.1.*not locally reachable'):
                    ctl.mode_command({'PC_IP': '10.9.11.1'}, 'real', command, [])
                compose.assert_not_called()
                master.assert_not_called()
                ros.assert_not_called()

    def test_callback_failure_reports_firewall_and_closes_listener(self):
        with patch.object(ctl.socket, 'socket') as socket_factory, \
                patch.object(ctl.socket, 'create_connection', side_effect=TimeoutError('timed out')):
            with self.assertRaisesRegex(ctl.UserError, 'firewall'):
                ctl.ensure_real_address({'PC_IP': '10.9.11.1'})
            socket_factory.return_value.__exit__.assert_called_once()

    def test_reachable_address_checks_callback_and_closes_sockets(self):
        with patch.object(ctl.socket, 'socket') as socket_factory, \
                patch.object(ctl.socket, 'create_connection') as connect:
            listener = socket_factory.return_value.__enter__.return_value
            listener.getsockname.return_value = ('10.9.11.1', 45678)
            ctl.ensure_real_address({'PC_IP': '10.9.11.1'})
            connect.assert_called_once_with(('10.9.11.1', 45678), timeout=3)
            connect.return_value.__exit__.assert_called_once()
            socket_factory.return_value.__exit__.assert_called_once()

    def test_simulation_and_real_cleanup_skip_address_check(self):
        with patch.object(ctl, 'ensure_real_address') as check, \
                patch.object(ctl, 'ensure_no_master'), patch.object(ctl, 'compose'):
            ctl.mode_command({}, 'sim', 'preflight', [])
            ctl.mode_command({}, 'real', 'stop-idle', [])
            check.assert_not_called()


class ConfigurationTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        shutil.copytree(ROOT / 'assets', self.root / 'assets')
        shutil.copy(ROOT / 'config.yaml', self.root / 'config.yaml')
        shutil.copy(ROOT / 'assets/grasps/261110/261110.txt', self.root / '261110.txt')
        shutil.copy(ROOT / 'grasps.json', self.root / 'grasps.json')
        grasp = yaml.safe_load((ROOT / 'config.yaml').read_text())['grasp']
        if grasp.get('mode') == 'graspit':
            capture = settings.project_path(grasp['capture_file'], ROOT).relative_to(ROOT)
            (self.root / capture).parent.mkdir(parents=True, exist_ok=True)
            shutil.copy(ROOT / capture, self.root / capture)
        self.config = settings.load_config(self.root)

    def write(self):
        (self.root / 'config.yaml').write_text(yaml.safe_dump(self.config))

    def test_panel_world_overrides_default_without_changing_config(self):
        original = (self.root / 'config.yaml').read_bytes()
        for world in ('open.world', 'cell.world', 'open_no_collision.world'):
            selection = 'assets/worlds/' + world
            with patch.dict(os.environ, {settings.WORLD_ENV: selection}):
                config = settings.load_config(self.root)
                self.assertEqual(config['simulation']['world'], selection)
                self.assertEqual(settings.world_model_names(config, root=self.root),
                                 settings.world_model_names(config, selection, self.root))
        self.assertEqual((self.root / 'config.yaml').read_bytes(), original)

    def test_world_dropdown_does_not_require_readable_config(self):
        (self.root / 'config.yaml').write_text('invalid: [')
        choices, default = settings.world_choices(self.root)
        self.assertEqual(default, 'assets/worlds/open.world')
        self.assertEqual([settings.world_label(world) for world in choices],
                         ['tofu', 'tofu no collision', 'tofu cell', 'no object'])

    def test_no_object_world_keeps_tofu_environment_without_adding_the_object(self):
        original = (self.root / 'config.yaml').read_bytes()
        tofu = settings.load_config(self.root)
        reference = copy.deepcopy(ET.parse(settings.prepare_simulation(tofu, root=self.root)).getroot())
        reference_scene = reference.find('world')
        reference_scene.remove(reference_scene.find("model[@name='rect_object']"))
        for plugin in reference_scene.findall("plugin[@name='shlite_hand_object_collisions']"):
            reference_scene.remove(plugin)
        selection = 'assets/worlds/no_object.world'
        with patch.dict(os.environ, {settings.WORLD_ENV: selection}):
            config = settings.load_config(self.root)
        self.assertFalse(config['object']['enabled'])
        result = ET.parse(settings.prepare_simulation(config, root=self.root)).getroot()
        self.assertEqual(ET.tostring(result), ET.tostring(reference))
        self.assertEqual((self.root / 'config.yaml').read_bytes(), original)
        # Explicit CLI world overrides also must not reinsert the configured object.
        result = ET.parse(settings.prepare_simulation(tofu, '/project/' + selection, self.root))
        self.assertIsNone(result.find("world/model[@name='rect_object']"))
        self.assertTrue(tofu['object']['enabled'])

    def test_selected_world_reaches_container_commands_in_both_modes(self):
        selected = 'assets/worlds/cell.world'
        for mode in ('sim', 'real'):
            with patch.dict(os.environ, {settings.WORLD_ENV: selected}), patch.object(ctl, 'compose') as compose:
                ctl.ros_command({'PC_IP': 'localhost', 'ROS_PORT': '11311'}, mode, ['python3', '/project/app/status.py'])
                command = compose.call_args.args[-1]
                self.assertIn('export SHLITE_WORLD=' + selected + ';', command)

    def test_physics_step_sets_world_timestep_and_matching_update_rate(self):
        original = (self.root / self.config['simulation']['world']).read_bytes()
        self.config['simulation']['physics_step'] = 0.00025
        world = ET.parse(settings.prepare_simulation(self.config, root=self.root))
        self.assertEqual(float(world.findtext('world/physics/max_step_size')), 0.00025)
        self.assertEqual(float(world.findtext('world/physics/real_time_update_rate')), 4000.0)
        self.assertEqual((self.root / self.config['simulation']['world']).read_bytes(), original)
        for value in (0, -0.001, float('nan'), '0.00025'):
            self.config['simulation']['physics_step'] = value
            self.write()
            with self.assertRaisesRegex(ValueError, 'simulation.physics_step'):
                settings.load_config(self.root)

    def test_object_dimensions_pose_color_and_mass_reach_generated_scene(self):
        obj = self.config['object']
        obj.update(visual_size=[0.1, 0.2, 0.3], collision_size=[0.09, 0.19, 0.29],
                   pose=[0.5, 0.1, 0.2, 0, 0, 0.5], color=[0, 1, 0, 1], mass=0.4,
                   mesh=None, collision_mesh=False, grasp_z_offset=0.0)
        original = (self.root / obj['model']).read_bytes()
        output = settings.prepare_simulation(self.config, root=self.root)
        model = ET.parse(output).find("world/model[@name='rect_object']")
        self.assertEqual(model.findtext('pose'), '0.5 0.1 0.2 0 0 0.5')
        self.assertEqual(model.findtext('link/visual/geometry/box/size'), '0.1 0.2 0.3')
        self.assertEqual(model.findtext('link/collision/geometry/box/size'), '0.09 0.19 0.29')
        self.assertEqual(model.findtext('link/visual/material/diffuse'), '0 1 0 1')
        self.assertEqual(model.findtext('link/inertial/mass'), '0.4')
        self.assertEqual((self.root / obj['model']).read_bytes(), original)
        restored = ET.parse(self.root / '.runtime/models/rect_object/model.sdf')
        self.assertEqual(restored.findtext('model/link/visual/geometry/box/size'), '0.1 0.2 0.3')

    def test_mesh_uses_container_path_and_separate_collision_box(self):
        self.config['object']['mesh'] = 'assets/models/tofu_real.stl'
        self.config['object']['mesh_scale'] = [0.001] * 3
        self.config['object']['collision_mesh'] = False
        model = settings.object_model(self.config, self.root)
        self.assertEqual(model.findtext('link/visual/geometry/mesh/uri'),
                         'file:///project/assets/models/tofu_real.stl')
        self.assertEqual(model.findtext('link/visual/geometry/mesh/scale'), '0.001 0.001 0.001')
        self.assertIsNotNone(model.find('link/collision/geometry/box'))

    def test_disabled_object_is_removed(self):
        self.config['object']['enabled'] = False
        world = ET.parse(settings.prepare_simulation(self.config, root=self.root))
        self.assertIsNone(world.find("world/model[@name='rect_object']"))
        self.assertIsNone(world.find("world/include[name='rect_object']"))

    def test_hand_collision_switch_adds_only_the_targeted_physics_filter(self):
        for enabled in (True, False):
            self.config['object']['hand_collision'] = enabled
            world = ET.parse(settings.prepare_simulation(self.config, root=self.root))
            plugin = world.find("world/plugin[@name='shlite_hand_object_collisions']")
            self.assertEqual(plugin is None, enabled)
            obj = world.find("world/model[@name='rect_object']")
            expected_geometry = 'mesh' if self.config['object'].get('collision_mesh') else 'box'
            self.assertIsNotNone(obj.find('link/collision/geometry/' + expected_geometry))
            self.assertIsNotNone(world.find("world/model[@name='ground_plane_user']/link/collision"))

    def test_cell_and_open_worlds_keep_their_environment_selection(self):
        self.config['environment'][0]['size'] = [1, 2, 0.01]
        self.config['environment'][1]['enabled'] = False
        for filename, expected in [('open.world', 2), ('cell.world', 5)]:
            world = ET.parse(settings.prepare_simulation(self.config, 'assets/worlds/' + filename, self.root))
            selected = settings.world_model_names(self.config, 'assets/worlds/' + filename, self.root)
            expected_names = {item['name'] for item in self.config['environment']
                              if item['enabled'] and item['name'] in selected} | {'rect_object'}
            self.assertEqual({model.get('name') for model in world.findall('world/model')}, expected_names)
            self.assertEqual(len(world.findall('world/model')), expected)
            self.assertEqual(world.findtext("world/model[@name='ground_plane_user']/link/visual/geometry/box/size"),
                             '1 2 0.01')
            self.assertIsNone(world.find("world/model[@name='cell_plane_user']"))

    def test_invalid_values_fail_with_a_config_error(self):
        for change in [lambda c: c['object'].update(collision_size=[-1, 1, 1]),
                       lambda c: c['object'].update(pose=[0, 0]),
                       lambda c: c['object'].update(enabled='false'),
                       lambda c: c['object'].update(hand_collision='false'),
                       lambda c: c['network'].update(ros_port=70000),
                       lambda c: c['planning'].update(lift_min_duration=float('nan')),
                       lambda c: c['grasp'].update(translation=[0, 1]),
                       lambda c: c['grasp'].update(orientation=[0, 0, 0, 0])]:
            self.config = copy.deepcopy(settings.load_config(ROOT))
            self.config['grasp']['mode'] = 'manual'
            change(self.config)
            self.write()
            with self.assertRaisesRegex(ValueError, 'Invalid config.yaml'):
                settings.load_config(self.root)

    def test_paths_must_be_inside_project_and_can_use_container_prefix(self):
        self.assertEqual(settings.project_path('/project/assets/models/tofu_real.stl', self.root),
                         self.root / 'assets/models/tofu_real.stl')
        with self.assertRaises(ValueError):
            settings.project_path('/etc/passwd', self.root)

    def test_network_yaml_overrides_legacy_dotenv_and_env_overrides_yaml(self):
        (self.root / '.env').write_text('PC_IP=old-address\nSSH_KEY=old-key\n')
        with patch.object(ctl, 'ROOT', self.root), patch.object(ctl, 'load_config', return_value=self.config), patch.dict(os.environ, {}, clear=True):
            self.assertEqual(ctl.configuration()['PC_IP'], self.config['network']['pc_ip'])
            with patch.dict(os.environ, {'PC_IP': 'test-host'}):
                self.assertEqual(ctl.configuration()['PC_IP'], 'test-host')

    def test_generated_world_and_robot_settings_are_forwarded_without_duplicate_args(self):
        cfg = ctl.configuration()
        with patch.object(ctl, 'ROOT', self.root), patch.object(ctl, 'ensure_no_master'), patch.object(ctl, 'load_config', return_value=self.config), patch.object(ctl, 'prepare_simulation', return_value=self.root / '.runtime/simulation.world'), patch.object(ctl, 'ros_command') as execute:
            ctl.mode_command(cfg, 'sim', 'start', ['gui:=false', 'world:=/project/assets/worlds/cell.world'])
            argv = execute.call_args.args[2]
            self.assertEqual([arg for arg in argv if arg.startswith('gui:=')], ['gui:=false'])
            self.assertIn('world:=/project/.runtime/simulation.world', argv)
            self.assertIn('initial_z:=0.012', argv)

    def test_project_launchers_work_after_moving_without_installation(self):
        moved = self.root / 'moved project #1'
        moved.mkdir()
        # A harmless stand-in records the requested panel instead of opening it.
        (moved / 'robotctl').write_text(
            'import json,sys\nfrom pathlib import Path\n'
            'Path(__file__).with_name("invocation.json").write_text(json.dumps(sys.argv[1:]))\n')
        for filename, entry in script_entries():
            script = moved / filename
            script.write_text(entry)
            script.chmod(0o755)
            self.assertNotIn(str(ROOT), entry)
            mode = 'sim' if filename == 'Simulation.sh' else 'real'
            subprocess.run([str(script)], cwd='/tmp', check=True)
            self.assertEqual(json.loads((moved / 'invocation.json').read_text()), ['panel', mode])

    def test_shutdown_uses_captured_network_without_loading_edited_config(self):
        (self.root / '.env').write_text('')
        (self.root / '.runtime').mkdir()
        captured = {'PC_IP': 'original-host', 'NUC_IP': 'original-nuc'}
        (self.root / '.runtime/real-environment.json').write_text(json.dumps(captured))
        with patch.object(ctl, 'ROOT', self.root), patch.object(ctl, 'configuration', side_effect=ValueError('edited config invalid')), patch.object(ctl, 'mode_command') as command, patch.object(sys, 'argv', ['robotctl', 'real', 'shutdown']):
            ctl.main()
            command.assert_called_once_with(captured, 'real', 'shutdown', [])

    def test_readiness_waits_for_ros_core_before_running_container_probe(self):
        cfg = ctl.configuration()
        with patch.object(ctl, 'master', side_effect=[ctl.UserError('starting'), Mock()]) as master, patch.object(ctl.time, 'sleep'), patch.object(ctl, 'ros_command') as execute:
            ctl.mode_command(cfg, 'sim', 'wait', ['sim'])
            self.assertEqual(master.call_count, 2)
            execute.assert_called_once_with(cfg, 'sim', ['python3', '/project/app/wait_ready.py', 'sim'])


class DesktopSessionTest(unittest.TestCase):
    def test_each_panel_keeps_its_own_world_for_commands_and_terminals(self):
        sim, real = Session('sim', Mock()), Session('real', Mock())
        sim.world = 'assets/worlds/cell.world'
        real.world = 'assets/worlds/open.world'
        self.assertEqual(sim.environment()[settings.WORLD_ENV], sim.world)
        self.assertEqual(real.environment()[settings.WORLD_ENV], real.world)
        sim.ready = True
        process = Mock(returncode=0)
        process.poll.return_value = 0
        with patch('desktop_session.shutil.which', return_value='/usr/bin/gnome-terminal'), \
                patch('desktop_session.subprocess.Popen', return_value=process) as spawn:
            sim.terminal_task('plan')
        self.assertEqual(spawn.call_args.kwargs['env'][settings.WORLD_ENV], sim.world)
        self.assertIn(settings.WORLD_ENV + '=' + sim.world, spawn.call_args.args[0])

    def test_reset_simulation_restores_readiness_without_hardware_commands(self):
        session = self.session('sim')
        session.active = session.ready = True
        session.reset()
        self.assertEqual(session.run.call_args_list, [
            unittest.mock.call('sim', 'shutdown', timeout=240, stopping=True),
            unittest.mock.call('init'), unittest.mock.call('validate-config'), unittest.mock.call('gui'),
            unittest.mock.call('sim', 'preflight'), unittest.mock.call('sim', 'up'),
            unittest.mock.call('sim', 'wait', 'sim'), unittest.mock.call('sim', 'collisions')])
        session.launch.assert_called_once_with('start')
        self.assertTrue(session.ready)

    def test_shutdown_during_reset_prevents_simulation_restarting(self):
        session = self.session('sim')
        session.active = session.ready = True
        session.run.side_effect = lambda *args, **kwargs: session.cancel.set()
        with self.assertRaises(Cancelled):
            session.reset()
        session.run.assert_called_once_with('sim', 'shutdown', timeout=240, stopping=True)
        session.launch.assert_not_called()
        self.assertFalse(session.active)
        self.assertFalse(session.ready)
        self.assertTrue(session.cancel.is_set())

    def test_reset_is_rejected_in_real_mode(self):
        session = self.session('real')
        with self.assertRaises(RuntimeError):
            session.reset()
        session.run.assert_not_called()

    def test_reset_is_available_when_simulation_is_not_ready(self):
        session = self.session('sim')
        session.active, session.ready = True, False
        session.reset()
        self.assertTrue(session.ready)

    def test_selected_replay_run_is_passed_to_check_and_task_terminal(self):
        from task_definition import TASK_VERSION
        from trajectory_store import create_run, finish_run
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            selected = create_run(root / 'trajectories', task_version=TASK_VERSION)
            finish_run(selected, True)
            session = self.session('sim')
            session.terminal_task = Mock()
            with patch('desktop_session.ROOT', root):
                session.replay('check', selected.name)
                session.replay('replay', selected.name)
            expected = '/project/trajectories/' + selected.name
            session.run.assert_called_once_with('sim', 'check', '--trajectory-root', expected)
            session.terminal_task.assert_called_once_with('replay', '--trajectory-root', expected)

    def test_reset_request_interrupts_waiting_task_before_restart(self):
        session = Session('sim', Mock())
        session.active = session.ready = True
        session.run = Mock()
        session.launch = Mock()
        waiting = threading.Event()
        finished = threading.Event()
        errors = []
        process = Mock(pid=12345, returncode=0)
        def poll():
            waiting.set()
            return None
        process.poll.side_effect = poll
        def task():
            try:
                with session.lock:
                    session.terminal_task('replay')
            except Cancelled:
                pass
            except Exception as exc:
                errors.append(exc)
        def reset():
            try:
                with session.lock:
                    session.reset()
            except Exception as exc:
                errors.append(exc)
            finally:
                finished.set()
        with patch('desktop_session.shutil.which', return_value='/usr/bin/gnome-terminal'), \
                patch('desktop_session.subprocess.Popen', return_value=process), \
                patch('desktop_session.os.killpg'):
            worker = threading.Thread(target=task, daemon=True)
            worker.start()
            self.assertTrue(waiting.wait(2))
            session.request_reset()
            restart = threading.Thread(target=reset, daemon=True)
            restart.start()
            self.assertTrue(finished.wait(3), 'Reset remained blocked on the task terminal')
            worker.join(1)
            restart.join(1)
        self.assertFalse(errors)
        self.assertTrue(session.ready)
        self.assertFalse(session.task_active)
        session.launch.assert_called_once_with('start')

    def test_failed_reset_keeps_shutdown_available(self):
        session = self.session('sim')
        session.active = session.ready = True
        session.run.side_effect = RuntimeError('reset failed')
        with self.assertRaisesRegex(RuntimeError, 'reset failed'):
            session.reset()
        self.assertTrue(session.active)
        self.assertFalse(session.ready)

    def test_simulation_shutdown_cancels_waiting_terminal_and_releases_lock(self):
        session = Session('sim', Mock())
        session.active = session.ready = True
        process = Mock(pid=12345, returncode=0)
        process.poll.return_value = None
        waiting = threading.Event()
        finished = threading.Event()
        errors = []
        def poll():
            waiting.set()
            return None
        process.poll.side_effect = poll
        def task():
            try:
                with session.lock:
                    session.terminal_task('replay')
            except Cancelled:
                pass
            except Exception as exc:
                errors.append(exc)
            finally:
                finished.set()
        with patch('desktop_session.shutil.which', return_value='/usr/bin/gnome-terminal'), \
                patch('desktop_session.subprocess.Popen', return_value=process), \
                patch('desktop_session.os.killpg') as terminate:
            worker = threading.Thread(target=task, daemon=True)
            worker.start()
            self.assertTrue(waiting.wait(2), 'Task never entered terminal wait')
            session.cancel.set()
            self.assertTrue(finished.wait(2), 'Shutdown remained blocked on the task terminal')
            worker.join(1)
            terminate.assert_called_once_with(process.pid, __import__('signal').SIGTERM)
        self.assertFalse(errors)
        self.assertFalse(session.task_active)
        self.assertTrue(session.lock.acquire(timeout=1))
        session.lock.release()

    def test_failed_terminal_start_does_not_leave_task_active(self):
        session = Session('sim', Mock())
        session.ready = True
        with patch('desktop_session.shutil.which', return_value='/usr/bin/gnome-terminal'), \
                patch('desktop_session.subprocess.Popen', side_effect=OSError('terminal unavailable')):
            with self.assertRaisesRegex(OSError, 'terminal unavailable'):
                session.terminal_task('plan')
        self.assertFalse(session.task_active)

    def session(self, mode):
        session = Session(mode, Mock())
        session.run = Mock()
        session.launch = Mock()
        return session

    def test_simulation_start_never_launches_hardware_or_motion(self):
        session = self.session('sim')
        session.start()
        self.assertEqual(session.launch.call_args_list, [unittest.mock.call('start')])
        self.assertTrue(session.ready)
        self.assertEqual(session.run.call_args_list, [
            unittest.mock.call('init'), unittest.mock.call('validate-config'), unittest.mock.call('gui'),
            unittest.mock.call('sim', 'preflight'), unittest.mock.call('sim', 'up'),
            unittest.mock.call('sim', 'wait', 'sim'), unittest.mock.call('sim', 'collisions')])

    def test_real_start_waits_for_each_dependency_without_replaying(self):
        session = self.session('real')
        events = []
        session.run.side_effect = lambda *args, **kwargs: events.append(args)
        session.launch.side_effect = lambda name: events.append(('launch', name))
        session.start()
        self.assertEqual(events[5:], [
            ('launch', 'core'), ('real', 'wait-core'), ('launch', 'nuc'), ('real', 'wait', 'hand'),
            ('launch', 'ur5'), ('real', 'wait', 'ur5'), ('launch', 'adapter'), ('launch', 'moveit'),
            ('real', 'wait', 'scene'), ('real', 'obstacles'),
            ('real', 'wait', 'real'), ('real', 'collisions')])
        self.assertTrue(session.ready)

    def test_real_scene_loads_even_when_robot_program_is_not_ready(self):
        session = self.session('real')
        events = []
        def execute(*args, **kwargs):
            events.append(args)
            if args == ('real', 'wait', 'real'):
                raise RuntimeError('robot program is not running')
        session.run.side_effect = execute
        with self.assertRaisesRegex(RuntimeError, 'robot program'):
            session.start()
        self.assertLess(events.index(('real', 'wait', 'scene')),
                        events.index(('real', 'obstacles')))
        self.assertLess(events.index(('real', 'obstacles')),
                        events.index(('real', 'wait', 'real')))
        self.assertFalse(session.ready)

    def test_hand_failure_prevents_ur5_start_and_leaves_shutdown_available(self):
        session = self.session('real')
        def execute(*args, **kwargs):
            if args == ('real', 'wait', 'hand'):
                raise RuntimeError('hand unavailable')
        session.run.side_effect = execute
        with self.assertRaisesRegex(RuntimeError, 'hand unavailable'):
            session.start()
        self.assertEqual(session.launch.call_args_list, [unittest.mock.call('core'), unittest.mock.call('nuc')])
        self.assertTrue(session.active)
        self.assertFalse(session.ready)

    def test_failed_preflight_does_not_mark_session_active(self):
        session = self.session('real')
        session.run.side_effect = RuntimeError('docker unavailable')
        with self.assertRaises(RuntimeError):
            session.start()
        self.assertFalse(session.active)
        session.launch.assert_not_called()

    def test_partial_container_start_keeps_shutdown_available(self):
        session = self.session('real')
        def execute(*args, **kwargs):
            if args == ('real', 'up'):
                raise RuntimeError('container start failed')
        session.run.side_effect = execute
        with self.assertRaises(RuntimeError):
            session.start()
        self.assertTrue(session.active)
        session.launch.assert_not_called()

    def test_failed_calibration_keeps_processes_and_session_for_retry(self):
        session = self.session('real')
        session.active = True
        process = Mock()
        session.children = [('nuc', process)]
        session.run.side_effect = RuntimeError('calibration failed')
        with self.assertRaises(RuntimeError):
            session.shutdown()
        session.run.assert_called_once_with('real', 'shutdown', timeout=240, stopping=True)
        process.wait.assert_not_called()
        self.assertTrue(session.active)

    def test_shutdown_before_hand_start_stops_only_workstation(self):
        session = self.session('real')
        session.active = True
        session.children = [('core', Mock())]
        session.shutdown()
        session.run.assert_called_once_with('real', 'stop-idle', timeout=240, stopping=True)
        self.assertFalse(session.active)

    def test_shutdown_reaps_lingering_ssh_only_after_container_cleanup(self):
        session = self.session('real')
        session.active = True
        process = Mock(pid=12345)
        process.wait.side_effect = [subprocess.TimeoutExpired('ssh', 10), 0]
        session.children = [('nuc', process)]
        with patch('desktop_session.os.killpg') as kill:
            session.shutdown()
            kill.assert_called_once_with(12345, __import__('signal').SIGTERM)
        session.run.assert_called_once_with('real', 'shutdown', timeout=240, stopping=True)
        self.assertEqual(session.children, [])
        self.assertFalse(session.active)

    def test_cancelled_start_never_launches_a_process(self):
        session = Session('real', Mock())
        session.cancel.set()
        with patch.object(session, 'spawn') as spawn:
            with self.assertRaises(Cancelled):
                session.launch('nuc')
            spawn.assert_not_called()


if __name__ == '__main__':
    unittest.main()
