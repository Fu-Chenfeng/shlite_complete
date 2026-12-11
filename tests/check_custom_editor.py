"""GTK interaction smoke check with fake robot I/O; run under Xvfb."""
import copy
import json
import math
from pathlib import Path
import sys
import tempfile
from unittest.mock import Mock, patch

import gi
gi.require_version('Gtk', '3.0')
from gi.repository import Gtk, GLib, Gdk

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'app'))
import custom_trajectory_editor as ui
from robot_state_file import read_state, write_state
from hand_trajectory_file import HAND_PATH_VERSION
from custom_trajectory import stages


def state(a=.1, h=.2, source='current'):
    return {'source': source, 'arm': {'a': a}, 'hand': {'h': h},
            'arm_pose': {'frame': 'world', 'link': 'ra_flange', 'position': [.3, .1, .4], 'rpy': [.1, .2, .3]},
            'bounds': {'a': [-2, 2], 'h': [-1, 1]}}


class Panel(Gtk.Window):
    def __init__(self):
        super().__init__(title='Test panel')
        self.session = Mock(ready=True)
        self.session.capture_state.side_effect = lambda source: state(1.1, .5, source) if source == 'rviz' else state()
        self.busy = self.stopping = self.resetting = False
        self.refresh_runs = Mock()
        self.session.terminal_task.side_effect = self.terminal
        self.document = None

    def terminal(self, command, *args):
        assert command == 'custom-plan'
        path = ui.ROOT / args[1][len('/project/'):]
        self.document = json.loads(path.read_text())
        assert '--execute' in args

    def work(self, action, on_success=None):
        result = action()
        if on_success:
            on_success(result)


def children(widget):
    result = [widget]
    if isinstance(widget, Gtk.Container):
        for child in widget.get_children():
            result.extend(children(child))
    return result


with tempfile.TemporaryDirectory() as folder:
    ui.ROOT = Path(folder)
    panel = Panel()
    editor = ui.create_editor(panel, Gtk, GLib)
    assert editor.import_tasks_button.get_label() == 'Import motion'
    assert not hasattr(editor, 'up_button') and not hasattr(editor, 'down_button')
    assert editor.task_view.get_selection().get_mode() == Gtk.SelectionMode.MULTIPLE
    (ui.ROOT/'assets/states').mkdir(parents=True)
    with patch.object(Gtk, 'FileChooserDialog') as chooser:
        chooser.return_value.run.return_value = Gtk.ResponseType.CANCEL
        editor.choose_files()
        chooser.return_value.set_current_folder.assert_called_once_with(str(ui.ROOT/'assets/states'))

    def deliver_drop(context, data, info, timestamp):
        with patch.object(editor.task_view, 'drag_get_data'):
            editor.drag_rows_drop(editor.task_view, context, 0, 0, timestamp)
        editor.drag_states_received(editor.task_view, context, 0, 0, data, info, timestamp)

    def drop_task_rows(paths, destination, position):
        selection = editor.task_view.get_selection()
        selection.unselect_all()
        for path in paths:
            selection.select_path(Gtk.TreePath.new_from_indices(path))
        data, context = Mock(), Mock()
        data.get_target.return_value = Gdk.Atom.intern('application/x-shlite-task-rows', False)
        editor.drag_task_rows_get(editor.task_view, context, data, 2, 0)
        data.get_data.return_value = data.set.call_args.args[2]
        target = (Gtk.TreePath.new_from_indices(destination), position) if destination is not None else None
        with patch.object(Gtk, 'drag_get_source_widget', return_value=editor.task_view), \
                patch.object(Gtk, 'drag_finish') as finish, \
                patch.object(editor.task_view, 'get_dest_row_at_pos', return_value=target):
            deliver_drop(context, data, 2, 10)
            finish.assert_called_with(context, True, False, 10)
    assert editor.sequence.initial['arm'] == {'a': .1}
    assert not editor.plan_button.get_sensitive()
    captures_before_add = panel.session.capture_state.call_count
    editor.add_button.clicked()
    assert panel.session.capture_state.call_count == captures_before_add, 'Adding a task must not capture live state'
    assert len(editor.sequence.tasks) == 1
    assert editor.plan_button.get_sensitive()
    editor.capture_button.clicked()
    assert len(editor.sequence.recordings) == 1
    assert 'State 1' in editor.details.get_text()
    errors = []
    def edit_dialog():
        try:
            dialog = next(w for w in Gtk.Window.list_toplevels() if isinstance(w, Gtk.Dialog))
            widgets = children(dialog)
            grids = [w for w in widgets if isinstance(w, Gtk.Grid)]
            arm = next(g for g in grids if g.get_child_at(0, 0).get_text() == 'a').get_child_at(1, 0)
            hand = next(g for g in grids if g.get_child_at(0, 0).get_text() == 'h').get_child_at(1, 0)
            arm.set_text('30')
            read_hand = next(w for w in widgets if isinstance(w, Gtk.Button) and w.get_label() == 'Read hand goal')
            read_hand.clicked()
            assert arm.get_text() == '30', 'Reading hand overwrote arm goal'
            assert abs(math.radians(float(hand.get_text())) - .5) < 1e-9
            read_arm = next(w for w in widgets if isinstance(w, Gtk.Button) and w.get_label() == 'Read arm goal')
            read_arm.clicked()
            assert abs(math.radians(float(arm.get_text())) - 1.1) < 1e-9
            assert abs(math.radians(float(hand.get_text())) - .5) < 1e-9
            arm.set_text('30')
            dialog.response(Gtk.ResponseType.OK)
        except Exception as exc:
            errors.append(exc)
            dialog.response(Gtk.ResponseType.CANCEL)
        return False
    GLib.idle_add(edit_dialog)
    editor.task_view.row_activated(Gtk.TreePath.new_from_indices([0]), editor.task_view.get_column(0))
    if errors:
        raise errors[0]
    assert abs(editor.sequence.tasks[0]['arm']['a'] - math.pi/6) < 1e-9
    assert abs(editor.sequence.tasks[0]['hand']['h'] - .5) < 1e-9
    def edit_pose():
        dialog = next(w for w in Gtk.Window.list_toplevels() if isinstance(w, Gtk.Dialog))
        try:
            widgets = children(dialog)
            mode = next(w for w in widgets if isinstance(w, Gtk.ComboBoxText) and w.get_active_id() == 'joints')
            mode.set_active_id('pose')
            pose_grid = next(w for w in widgets if isinstance(w, Gtk.Grid) and w.get_child_at(0, 0).get_text() == 'X (m)')
            assert abs(float(pose_grid.get_child_at(1, 0).get_text()) - .3) < 1e-9
            pose_grid.get_child_at(1, 0).set_text('.45')
            pose_grid.get_child_at(1, 5).set_text('90')
            dialog.response(Gtk.ResponseType.OK)
        except Exception as exc:
            errors.append(exc)
            dialog.response(Gtk.ResponseType.CANCEL)
        return False
    GLib.idle_add(edit_pose)
    editor.task_view.row_activated(Gtk.TreePath.new_from_indices([0]), editor.task_view.get_column(0))
    if errors:
        raise errors[0]
    assert editor.sequence.tasks[0]['arm_goal_mode'] == 'pose'
    assert editor.sequence.tasks[0]['arm_pose']['position'][0] == .45
    assert abs(editor.sequence.tasks[0]['arm_pose']['rpy'][2] - math.pi/2) < 1e-9
    mode_task_before = copy.deepcopy(editor.sequence.tasks[0])
    def edit_single_group_modes():
        dialog = next(w for w in Gtk.Window.list_toplevels() if isinstance(w, Gtk.Dialog))
        try:
            widgets = children(dialog)
            order = next(w for w in widgets if isinstance(w, Gtk.ComboBoxText) and w.get_active_id() == 'arm_hand')
            arm_grid = next(w for w in widgets if isinstance(w, Gtk.Grid) and w.get_child_at(0, 0).get_text() == 'a')
            hand_grid = next(w for w in widgets if isinstance(w, Gtk.Grid) and w.get_child_at(0, 0).get_text() == 'h')
            order.set_active_id('hand')
            assert not arm_grid.is_sensitive() and hand_grid.is_sensitive()
            order.set_active_id('arm')
            assert arm_grid.is_sensitive() and not hand_grid.is_sensitive()
            dialog.response(Gtk.ResponseType.OK)
        except Exception as exc:
            errors.append(exc)
            dialog.response(Gtk.ResponseType.CANCEL)
        return False
    GLib.idle_add(edit_single_group_modes)
    editor.task_view.row_activated(Gtk.TreePath.new_from_indices([0]), editor.task_view.get_column(0))
    if errors:
        raise errors[0]
    assert editor.sequence.tasks[0]['order'] == 'arm'
    assert editor.sequence.tasks[0]['hand'] == mode_task_before['hand']
    assert [a['group'] for a in stages(editor.sequence.document('arm_only'))[0]['actions']] == ['arm']
    editor.sequence.tasks[0] = mode_task_before
    editor.refresh_tasks()
    captures_before_add = panel.session.capture_state.call_count
    editor.add_button.clicked()
    assert panel.session.capture_state.call_count == captures_before_add
    assert editor.sequence.tasks[1]['arm'] == {'a': .1}, 'New tasks must use the editor opening pose'
    assert editor.sequence.tasks[1]['arm_goal_mode'] == 'joints'
    assert editor.sequence.tasks[1]['arm_pose']['position'] == [.3, .1, .4]
    editor.sequence.tasks[1]['arm']['a'] = -.2
    assert editor.sequence.tasks[0]['arm']['a'] > 0
    editor.remove_button.clicked()
    assert len(editor.sequence.tasks) == 1
    panel.busy = True
    editor.refresh()
    assert not editor.capture_button.get_sensitive()
    assert not editor.plan_button.get_sensitive()
    panel.busy = False
    editor.refresh()
    editor.plan_button.clicked()
    assert panel.document['name'].startswith('custom_')
    assert len(panel.document['tasks']) == 1
    assert len(panel.document['recordings']) == 1
    assert not list((ui.ROOT / '.runtime').glob('custom-*.json'))
    assert editor.import_button.get_label() == 'Import from file'
    saved_path = Path(folder) / 'edited.csv'
    editor.choose_files = Mock(return_value=[saved_path])
    original = copy.deepcopy(editor.sequence.tasks[0])

    def save_edited_state():
        dialog = next(w for w in Gtk.Window.list_toplevels() if isinstance(w, Gtk.Dialog))
        try:
            widgets = children(dialog)
            mode = next(w for w in widgets if isinstance(w, Gtk.ComboBoxText) and w.get_active_id() == 'pose')
            mode.set_active_id('joints')
            grid = next(w for w in widgets if isinstance(w, Gtk.Grid) and w.get_child_at(0, 0).get_text() == 'a')
            grid.get_child_at(1, 0).set_text('45')
            next(w for w in widgets if isinstance(w, Gtk.Button) and w.get_label() == 'Save state').clicked()
            saved = read_state(saved_path)
            assert abs(saved['arm']['a'] - math.pi/4) < 1e-9
            assert 'arm_pose' not in saved, 'Saved stale Cartesian pose over edited arm angles'
            assert len(editor.sequence.recordings) == 2
            assert editor.choose_files.call_args.kwargs['parent'] is dialog
        except Exception as exc:
            errors.append(exc)
        dialog.response(Gtk.ResponseType.CANCEL)
        return False

    GLib.idle_add(save_edited_state)
    editor.task_view.row_activated(Gtk.TreePath.new_from_indices([0]), editor.task_view.get_column(0))
    if errors:
        raise errors[0]
    assert editor.sequence.tasks[0] == original, 'Save state unexpectedly applied the task'
    editor.import_button.clicked()
    assert len(editor.sequence.recordings) == 3
    assert abs(editor.sequence.recordings[-1]['arm']['a'] - math.pi/4) < 1e-9
    bad_path = Path(folder) / 'incomplete.csv'
    bad_path.write_text('group,joint,value,unit\narm,a,0,deg\n')
    editor.choose_files.return_value = [saved_path, bad_path]
    editor.import_button.clicked()
    assert len(editor.sequence.recordings) == 3, 'Invalid batch was partially imported'
    assert editor.status.get_text().startswith('Import failed:')

    hand_path = Path(folder)/'fingers.json'
    write_state(hand_path, {'name': 'Finger pose', 'hand_only': True, 'arm': {}, 'hand': {'h': .65}})
    editor.choose_files.return_value = [hand_path]
    editor.import_button.clicked()
    assert editor.sequence.recordings[-1]['arm'] == {}
    def read_finger_state():
        dialog = next(w for w in Gtk.Window.list_toplevels() if isinstance(w, Gtk.Dialog))
        try:
            widgets = children(dialog)
            arm_grid = next(w for w in widgets if isinstance(w, Gtk.Grid) and w.get_child_at(0, 0).get_text() == 'a')
            hand_grid = next(w for w in widgets if isinstance(w, Gtk.Grid) and w.get_child_at(0, 0).get_text() == 'h')
            before = arm_grid.get_child_at(1, 0).get_text()
            next(w for w in widgets if isinstance(w, Gtk.Button) and w.get_label() == 'Read hand goal').clicked()
            assert abs(math.radians(float(hand_grid.get_child_at(1, 0).get_text()))-.65) < 1e-9
            next(w for w in widgets if isinstance(w, Gtk.Button) and w.get_label() == 'Read arm goal').clicked()
            assert arm_grid.get_child_at(1, 0).get_text() == before
            assert any(isinstance(w, Gtk.Label) and 'finger joints only' in w.get_text() for w in widgets)
        except Exception as exc:
            errors.append(exc)
        dialog.response(Gtk.ResponseType.CANCEL)
        return False
    GLib.idle_add(read_finger_state)
    editor.task_view.row_activated(Gtk.TreePath.new_from_indices([0]), editor.task_view.get_column(0))
    if errors:
        raise errors[0]

    pose_path = Path(folder) / 'ff_start.csv'
    pose = {**state(), 'arm': {}, 'arm_goal_mode': 'pose'}
    pose['arm_pose']['position'][0] = .55
    write_state(pose_path, pose)
    editor.choose_files.return_value = [pose_path]
    editor.import_button.clicked()

    def read_pose_file():
        dialog = next(w for w in Gtk.Window.list_toplevels() if isinstance(w, Gtk.Dialog))
        try:
            widgets = children(dialog)
            next(w for w in widgets if isinstance(w, Gtk.Button) and w.get_label() == 'Read arm goal').clicked()
            mode = next(w for w in widgets if isinstance(w, Gtk.ComboBoxText) and w.get_active_id() == 'pose')
            grid = next(w for w in widgets if isinstance(w, Gtk.Grid) and w.get_child_at(0, 0).get_text() == 'X (m)')
            assert abs(float(grid.get_child_at(1, 0).get_text()) - .55) < 1e-9
            saved_pose = Path(folder) / 'saved_pose.json'
            editor.choose_files.return_value = [saved_pose]
            next(w for w in widgets if isinstance(w, Gtk.Button) and w.get_label() == 'Save state').clicked()
            assert read_state(saved_pose)['arm'] == {}, 'Exported stale arm joints for Cartesian goal'
            dialog.response(Gtk.ResponseType.OK)
        except Exception as exc:
            errors.append(exc)
            dialog.response(Gtk.ResponseType.CANCEL)
        return False

    GLib.idle_add(read_pose_file)
    editor.task_view.row_activated(Gtk.TreePath.new_from_indices([0]), editor.task_view.get_column(0))
    if errors:
        raise errors[0]
    assert editor.sequence.tasks[0]['arm_pose']['position'][0] == .55
    assert editor.sequence.tasks[0]['arm_goal_mode'] == 'pose'
    panel.busy = True
    editor.refresh()
    assert not editor.import_button.get_sensitive()
    assert not editor.import_tasks_button.get_sensitive()
    panel.busy = False
    editor.refresh()
    path_file = Path(folder) / 'hand_trajectory.json'
    path_file.write_text(json.dumps({'version': HAND_PATH_VERSION, 'name': 'Finger sweep', 'unit': 'rad',
                                    'joint_names': ['h'], 'points': [{'positions': [q]} for q in (0, .4, .2)]}))
    editor.choose_files.return_value = [path_file]
    controls = editor.remove_button.get_parent().get_children()
    assert controls[controls.index(editor.remove_button)+1] is editor.import_tasks_button
    before = len(editor.sequence.tasks)
    editor.import_tasks_button.clicked()
    assert editor.choose_files.call_args.kwargs['trajectories'] is True
    assert len(editor.sequence.tasks) == before+1
    imported = editor.sequence.tasks[-1]
    assert imported['arm'] == {} and 'arm_pose' not in imported
    assert imported['order'] == 'hand' and len(imported['hand_path']['points']) == 3
    assert [a['group'] for a in stages(editor.sequence.document('test'))[-1]['actions']] == ['hand']
    def edit_imported_path():
        dialog = next(w for w in Gtk.Window.list_toplevels() if isinstance(w, Gtk.Dialog))
        try:
            widgets = children(dialog)
            table = next(w for w in widgets if isinstance(w, Gtk.TreeView))
            assert len(table.get_model()) == 3
            next(w for w in widgets if isinstance(w, Gtk.Entry)).set_text('Renamed sweep')
            next(w for w in widgets if isinstance(w, Gtk.SpinButton)).set_value(5)
            dialog.response(Gtk.ResponseType.OK)
        except Exception as exc:
            errors.append(exc)
            dialog.response(Gtk.ResponseType.CANCEL)
        return False
    GLib.idle_add(edit_imported_path)
    editor.task_view.row_activated(Gtk.TreePath.new_from_indices([before]), editor.task_view.get_column(0))
    if errors:
        raise errors[0]
    assert imported['name'] == 'Renamed sweep'
    assert imported['duration_s'] == 5
    editor.loop_button.clicked()
    loop_index = len(editor.sequence.tasks)-1
    loop = editor.sequence.tasks[loop_index]
    assert loop['type'] == 'loop' and loop['repeat'] == 2
    editor.add_button.clicked()
    assert len(loop['tasks']) == 1
    child = loop['tasks'][0]
    assert editor.selected_task_path() == (loop_index, 0)
    editor.choose_files.return_value = [path_file]
    editor.import_tasks_button.clicked()
    assert len(loop['tasks']) == 2 and 'hand_path' in loop['tasks'][1]

    def edit_loop():
        dialog = next(w for w in Gtk.Window.list_toplevels() if isinstance(w, Gtk.Dialog))
        try:
            widgets = children(dialog)
            next(w for w in widgets if isinstance(w, Gtk.Entry) and not isinstance(w, Gtk.SpinButton)).set_text('Repeat grasp')
            next(w for w in widgets if isinstance(w, Gtk.SpinButton)).set_value(3)
            dialog.response(Gtk.ResponseType.OK)
        except Exception as exc:
            errors.append(exc)
            dialog.response(Gtk.ResponseType.CANCEL)
        return False

    GLib.idle_add(edit_loop)
    editor.task_view.row_activated(Gtk.TreePath.new_from_indices([loop_index]), editor.task_view.get_column(0))
    if errors:
        raise errors[0]
    assert loop['repeat'] == 3 and loop['name'] == 'Repeat grasp'
    assert len(stages(editor.sequence.document('loop_check'))) == before+1+6
    editor.task_view.set_cursor(Gtk.TreePath.new_from_indices([loop_index, 0]))
    drop_task_rows([(loop_index, 0)], (loop_index, 1), Gtk.TreeViewDropPosition.AFTER)
    assert loop['tasks'][1] is child
    drop_task_rows([(loop_index, 1)], (loop_index, 0), Gtk.TreeViewDropPosition.BEFORE)
    assert loop['tasks'][0] is child
    editor.move_out_button.clicked()
    assert editor.sequence.tasks[loop_index+1] is child
    assert len(loop['tasks']) == 1

    def choose_loop():
        dialog = next(w for w in Gtk.Window.list_toplevels() if isinstance(w, Gtk.Dialog))
        dialog.response(Gtk.ResponseType.OK)
        return False

    GLib.idle_add(choose_loop)
    editor.move_in_button.clicked()
    assert loop['tasks'][-1] is child
    assert editor.selected_task_path() == (loop_index, 1)
    editor.loop_button.clicked()
    nested = loop['tasks'][-1]
    editor.add_button.clicked()
    assert editor.selected_task_path() == (loop_index, 2, 0)
    assert len(nested['tasks']) == 1

    def edit_nested_task():
        dialog = next(w for w in Gtk.Window.list_toplevels() if isinstance(w, Gtk.Dialog))
        try:
            title = next(w for w in children(dialog) if isinstance(w, Gtk.Entry))
            title.set_text('Nested action')
            dialog.response(Gtk.ResponseType.OK)
        except Exception as exc:
            errors.append(exc)
            dialog.response(Gtk.ResponseType.CANCEL)
        return False

    GLib.idle_add(edit_nested_task)
    editor.task_view.row_activated(Gtk.TreePath.new_from_indices([loop_index, 2, 0]), editor.task_view.get_column(0))
    if errors:
        raise errors[0]
    assert nested['tasks'][0]['name'] == 'Nested action'
    editor.task_view.set_cursor(Gtk.TreePath.new_from_indices([loop_index, 2]))
    editor.remove_button.clicked()
    assert len(loop['tasks']) == 2
    editor.name.set_text('Saved workflow')
    sequence_path = Path(folder)/'workflow.json'
    editor.choose_sequence_file = Mock(return_value=sequence_path)
    expected_tasks = copy.deepcopy(editor.sequence.tasks)
    recording_count = len(editor.sequence.recordings)
    terminal_calls = panel.session.terminal_task.call_count
    editor.sequence_save_button.clicked()
    assert editor.status.get_text().startswith('Task sequence saved')
    assert json.loads(sequence_path.read_text())['tasks'] == expected_tasks
    editor.sequence.tasks = []
    editor.sequence.recordings = []
    editor.name.set_text('Changed')
    editor.sequence_load_button.clicked()
    assert editor.sequence.tasks == expected_tasks
    assert editor.name.get_text() == 'Saved workflow'
    assert len(editor.sequence.recordings) == recording_count
    assert len(editor.recordings) == recording_count
    assert editor.sequence.tasks[before]['duration_s'] == 5
    assert editor.sequence.tasks[loop_index]['repeat'] == 3
    assert panel.session.terminal_task.call_count == terminal_calls
    invalid_sequence = Path(folder)/'invalid_sequence.json'
    invalid_sequence.write_text('{"version":"wrong"}')
    editor.choose_sequence_file.return_value = invalid_sequence
    editor.sequence_load_button.clicked()
    assert editor.status.get_text().startswith('Sequence load failed:')
    assert editor.sequence.tasks == expected_tasks
    assert editor.name.get_text() == 'Saved workflow'
    editor.choose_sequence_file.return_value = None
    editor.sequence_load_button.clicked()
    assert editor.sequence.tasks == expected_tasks
    assert editor.state_view.get_selection().get_mode() == Gtk.SelectionMode.MULTIPLE
    source_recordings = copy.deepcopy(editor.sequence.recordings)
    selected_indices = sorted({0, next(i for i, s in enumerate(source_recordings) if s.get('hand_only')),
                               len(source_recordings)-1})
    selection = editor.state_view.get_selection()
    selection.unselect_all()
    for index in reversed(selected_indices):
        selection.select_path(Gtk.TreePath.new_from_indices([index]))
    assert editor.selected_state_indices() == selected_indices
    data, context = Mock(), Mock()
    data.get_target.return_value = Gdk.Atom.intern('application/x-shlite-recorded-states', False)
    editor.drag_states_get(editor.state_view, context, data, 1, 0)
    payload = data.set.call_args.args[2]
    data.get_data.return_value = payload
    selected_states = [source_recordings[i] for i in selected_indices]
    expected_names = [s['name'] for s in selected_states]
    captures_before_drag = panel.session.capture_state.call_count
    with patch.object(Gtk, 'drag_get_source_widget', return_value=editor.state_view), \
            patch.object(Gtk, 'drag_finish') as finish:
        with patch.object(editor.task_view, 'get_dest_row_at_pos', return_value=(Gtk.TreePath.new_from_indices([0]), Gtk.TreeViewDropPosition.AFTER)):
            deliver_drop(context, data, 1, 10)
        finish.assert_called_with(context, True, False, 10)
        assert [t['name'] for t in editor.sequence.tasks[1:1+len(expected_names)]] == expected_names
        assert editor.sequence.tasks[2]['order'] == 'hand'
        after_drop = copy.deepcopy(editor.sequence.tasks)
        editor.drag_states_received(editor.task_view, context, 0, 0, data, 1, 10)
        assert editor.sequence.tasks == after_drop, 'Duplicate data delivery repeated a drop'
        loop_item = next(item for _, item in editor.task_rows() if item.get('type') == 'loop')
        loop_path = editor.find_task_path(loop_item)
        children_before = len(loop_item['tasks'])
        with patch.object(editor.task_view, 'get_dest_row_at_pos', return_value=(Gtk.TreePath.new_from_indices(loop_path), Gtk.TreeViewDropPosition.INTO_OR_AFTER)):
            deliver_drop(context, data, 1, 20)
        finish.assert_called_with(context, True, False, 20)
        assert [t['name'] for t in loop_item['tasks'][children_before:]] == expected_names
        assert editor.sequence.recordings == source_recordings
        assert panel.session.capture_state.call_count == captures_before_drag
        before_bad_drop = copy.deepcopy(editor.sequence.tasks)
        bad_states = copy.deepcopy(selected_states)
        bad_states[-1]['hand']['h'] = 99
        data.get_data.return_value = json.dumps({'states': bad_states}).encode()
        with patch.object(editor.task_view, 'get_dest_row_at_pos', return_value=None):
            deliver_drop(context, data, 1, 30)
        finish.assert_called_with(context, False, False, 30)
        assert editor.sequence.tasks == before_bad_drop
    assert editor.state_view.drag_source_get_target_list().find(data.get_target())[0]
    assert editor.task_view.drag_dest_get_target_list().find(data.get_target())[0]
    panel.busy = True
    editor.refresh()
    assert not editor.loop_button.get_sensitive()
    assert not editor.move_in_button.get_sensitive()
    assert not editor.move_out_button.get_sensitive()
    assert not editor.sequence_save_button.get_sensitive()
    assert not editor.sequence_load_button.get_sensitive()
    assert not editor.delete_state_button.get_sensitive()
    panel.busy = False
    editor.refresh()
    editor.state_view.get_selection().unselect_all()
    assert not editor.delete_state_button.get_sensitive()
    tasks_before_deletion = copy.deepcopy(editor.sequence.tasks)
    recordings_before = copy.deepcopy(editor.sequence.recordings)
    editor.capture_button.clicked()
    assert editor.delete_state_button.get_sensitive()
    editor.delete_state_button.clicked()
    assert editor.sequence.recordings == recordings_before
    assert len(editor.recordings) == len(recordings_before)
    assert editor.selected(editor.state_view) == len(recordings_before)-1

    editor.choose_files.return_value = [hand_path]
    source_before = hand_path.read_bytes()
    editor.import_button.clicked()
    editor.delete_state_button.clicked()
    assert editor.sequence.recordings == recordings_before
    assert hand_path.read_bytes() == source_before
    assert editor.sequence.tasks == tasks_before_deletion

    editor.state_view.set_cursor(1)
    editor.delete_state_button.clicked()
    expected_recordings = recordings_before[:1]+recordings_before[2:]
    assert editor.sequence.recordings == expected_recordings
    assert len(editor.recordings) == len(expected_recordings)
    editor.choose_sequence_file.return_value = sequence_path
    editor.sequence_save_button.clicked()
    assert json.loads(sequence_path.read_text())['recordings'] == expected_recordings
    editor.sequence_load_button.clicked()
    assert editor.sequence.recordings == expected_recordings

    count_before_delete = len(editor.sequence.recordings)
    selection = editor.state_view.get_selection()
    selection.unselect_all()
    selection.select_path(Gtk.TreePath.new_from_indices([0]))
    selection.select_path(Gtk.TreePath.new_from_indices([count_before_delete-1]))
    assert editor.delete_state_button.get_label() == 'Delete states'
    editor.delete_state_button.clicked()
    assert len(editor.sequence.recordings) == count_before_delete-2
    assert len(editor.recordings) == count_before_delete-2
    while editor.sequence.recordings:
        editor.state_view.set_cursor(0)
        editor.delete_state_button.clicked()
    assert len(editor.recordings) == 0
    assert editor.selected(editor.state_view) is None
    assert not editor.delete_state_button.get_sensitive()
    assert editor.details.get_text().startswith('No recorded states.')
    assert editor.sequence.tasks == tasks_before_deletion
    editor.destroy()
    panel.destroy()
print('GTK custom editor passed: imports, nested loops, durations, sequence save/load, editing and busy controls.')
