"""GTK custom trajectory editor; ROS work runs through the desktop session."""
import copy
import json
import math
import tempfile
from pathlib import Path

from custom_trajectory import Sequence, default_name, ARM_TIP_LINK, validate_arm_pose, is_loop
from desktop_session import ROOT
from robot_state_file import read_state, validate_state, write_state
from hand_trajectory_file import read_hand_trajectory, trajectory_task
from custom_sequence_file import read_sequence, write_sequence


def create_editor(panel, Gtk, GLib):
    from gi.repository import Gdk
    state_drag_target = 'application/x-shlite-recorded-states'
    task_drag_target = 'application/x-shlite-task-rows'

    class Editor(Gtk.Window):
        def __init__(self):
            super().__init__(title='Custom trajectory', transient_for=panel)
            self.set_destroy_with_parent(True)
            self.set_default_size(1120, 640)
            self.set_border_width(16)
            self.sequence = None
            self.bounds = {}
            self.closed = False
            self.connect('destroy', lambda *_: setattr(self, 'closed', True))
            self.connect('delete-event', self.hide_on_delete)
            outer = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=12)
            self.add(outer)
            naming = Gtk.Box(spacing=10)
            naming.pack_start(Gtk.Label(label='Trajectory name:'), False, False, 0)
            self.name = Gtk.Entry(text=default_name())
            naming.pack_start(self.name, True, True, 0)
            outer.pack_start(naming, False, False, 0)
            columns = Gtk.Paned(orientation=Gtk.Orientation.HORIZONTAL)
            columns.set_position(440)
            outer.pack_start(columns, True, True, 0)
            left, right = [Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=10) for _ in range(2)]
            columns.pack1(left, True, False)
            columns.pack2(right, True, False)
            left.pack_start(Gtk.Label(label='Tasks — drag to reorder; Ctrl/Shift-select; double-click to edit', xalign=0), False, False, 0)
            self.tasks = Gtk.TreeStore(str)
            self.task_view = Gtk.TreeView(model=self.tasks)
            self.task_view.get_selection().set_mode(Gtk.SelectionMode.MULTIPLE)
            self.task_view.append_column(Gtk.TreeViewColumn('Tasks', Gtk.CellRendererText(), text=0))
            self.task_view.connect('row-activated', self.edit_task)
            self.scrolled(left, self.task_view)
            controls = Gtk.Box(spacing=8)
            self.add_button = self.button('+', self.add_task, controls)
            self.add_button.set_tooltip_text('Append a task using the default pose captured when this editor opened.')
            self.remove_button = self.button('−', self.remove_task, controls)
            self.remove_button.set_tooltip_text('Delete the selected tasks and loops.')
            self.import_tasks_button = self.button('Import motion', self.import_tasks, controls)
            self.import_tasks_button.set_tooltip_text('Append complete finger trajectories as hand-only tasks.')
            self.loop_button = self.button('Add loop', self.add_loop, controls)
            self.loop_button.set_tooltip_text('Add a loop. Select its row to add or import subtasks; double-click to set repetitions.')
            left.pack_start(controls, False, False, 0)
            nesting = Gtk.Box(spacing=8)
            self.move_in_button = self.button('Move into loop', self.move_into_loop, nesting)
            self.move_out_button = self.button('Move out', self.move_out, nesting)
            left.pack_start(nesting, False, False, 0)
            sequence_files = Gtk.Box(spacing=8)
            self.sequence_save_button = self.button('Save sequence', self.save_sequence_file, sequence_files)
            self.sequence_save_button.set_tooltip_text('Save the editable tasks, loops and recorded states as JSON, without planning.')
            self.sequence_load_button = self.button('Load sequence', self.load_sequence_file, sequence_files)
            self.sequence_load_button.set_tooltip_text('Replace the current task list and recorded states with a saved JSON sequence.')
            left.pack_start(sequence_files, False, False, 0)
            right.pack_start(Gtk.Label(label='Recorded states — Ctrl/Shift-select and drag into Tasks', xalign=0), False, False, 0)
            captures = Gtk.Box(spacing=8)
            self.capture_button = self.button('Capture RViz state', lambda _: self.capture('rviz'), captures)
            self.current_button = self.button('Capture live state', lambda _: self.capture('current'), captures)
            self.import_button = self.button('Import from file', self.import_states, captures)
            self.import_button.set_tooltip_text('Import CSV or JSON arm and hand goals into recorded states.')
            right.pack_start(captures, False, False, 0)
            self.recordings = Gtk.ListStore(str)
            self.state_view = Gtk.TreeView(model=self.recordings)
            self.state_view.append_column(Gtk.TreeViewColumn('States', Gtk.CellRendererText(), text=0))
            self.state_view.get_selection().set_mode(Gtk.SelectionMode.MULTIPLE)
            self.state_view.get_selection().connect('changed', self.show_state)
            self._row_drag = {}
            self._pending_drop = None
            for view in (self.state_view, self.task_view):
                self._row_drag[view] = {'preserve': False, 'active': False, 'pressed': None}
                view.get_selection().set_select_function(lambda *_, v=view: not self._row_drag[v]['preserve'])
                view.connect('button-press-event', self.state_button_press)
                view.connect('button-release-event', self.state_button_release)
                view.connect('drag-begin', self.state_drag_begin)
                view.connect('drag-end', self.state_drag_end)
            targets = [Gtk.TargetEntry.new(state_drag_target, Gtk.TargetFlags.SAME_APP, 1)]
            task_targets = [Gtk.TargetEntry.new(task_drag_target, Gtk.TargetFlags.SAME_APP, 2)]
            self.state_view.enable_model_drag_source(Gdk.ModifierType.BUTTON1_MASK, targets, Gdk.DragAction.COPY)
            self.state_view.connect('drag-data-get', self.drag_states_get)
            self.task_view.drag_source_set(Gdk.ModifierType.BUTTON1_MASK, task_targets, Gdk.DragAction.MOVE)
            self.task_view.connect('drag-data-get', self.drag_task_rows_get)
            self.task_view.drag_dest_set(Gtk.DestDefaults.MOTION | Gtk.DestDefaults.HIGHLIGHT,
                                         targets+task_targets, Gdk.DragAction.COPY | Gdk.DragAction.MOVE)
            self.task_view.connect('drag-motion', self.drag_states_motion)
            self.task_view.connect('drag-drop', self.drag_rows_drop)
            self.task_view.connect('drag-leave', lambda view, *_: view.set_drag_dest_row(None, Gtk.TreeViewDropPosition.AFTER))
            self.task_view.connect('drag-data-received', self.drag_states_received)
            self.scrolled(right, self.state_view)
            state_controls = Gtk.Box(spacing=8)
            self.delete_state_button = self.button('Delete state', self.delete_state, state_controls)
            self.delete_state_button.set_tooltip_text('Remove the selected recorded state from this list.')
            right.pack_start(state_controls, False, False, 0)
            self.details = Gtk.Label(xalign=0, selectable=True)
            self.details.set_line_wrap(True)
            self.details.set_text('Set the goal pose in RViz, then capture it here.\nSelect a recording in the task window to read its hand or arm goal.')
            self.scrolled(right, self.details)
            footer = Gtk.Box(spacing=10)
            self.plan_button = self.button('Plan, execute & save', lambda _: self.plan(True), footer)
            self.plan_button.get_style_context().add_class('suggested-action')
            self.save_button = self.button('Plan & save', lambda _: self.plan(False), footer)
            outer.pack_start(footer, False, False, 0)
            self.status = Gtk.Label(label='Reading initial robot joint angles…', xalign=0)
            self.status.set_line_wrap(True)
            outer.pack_start(self.status, False, False, 0)
            self.show_all()
            self.capture('current', initial=True)

        def button(self, label, callback, box):
            button = Gtk.Button(label=label)
            button.connect('clicked', callback)
            box.pack_start(button, False, False, 0)
            return button

        def scrolled(self, box, widget):
            scroll = Gtk.ScrolledWindow()
            scroll.set_policy(Gtk.PolicyType.AUTOMATIC, Gtk.PolicyType.AUTOMATIC)
            scroll.add(widget)
            box.pack_start(scroll, True, True, 0)

        def refresh(self):
            ready = panel.session.ready and not (panel.busy or panel.stopping or panel.resetting)
            for button in (self.capture_button, self.current_button, self.import_button):
                button.set_sensitive(ready)
            self.import_button.set_sensitive(ready and self.sequence is not None)
            self.delete_state_button.set_sensitive(ready and self.sequence is not None
                                                   and self.selected(self.state_view) is not None)
            self.delete_state_button.set_label('Delete states' if len(self.selected_state_indices()) > 1 else 'Delete state')
            for button in (self.add_button, self.remove_button, self.import_tasks_button, self.loop_button,
                           self.move_in_button, self.move_out_button,
                           self.plan_button, self.save_button):
                button.set_sensitive(ready and self.sequence is not None)
            for button in (self.plan_button, self.save_button):
                button.set_sensitive(ready and self.sequence is not None and bool(self.sequence.tasks))
            self.task_view.set_sensitive(ready and self.sequence is not None)
            self.name.set_sensitive(ready)
            for button in (self.sequence_save_button, self.sequence_load_button):
                button.set_sensitive(self.sequence is not None and not (panel.busy or panel.stopping or panel.resetting))

        def capture(self, source, initial=False):
            self.status.set_text('Reading robot state…')
            def received(state):
                if self.closed:
                    return
                self.bounds = state['bounds']
                if self.sequence is None:
                    self.sequence = Sequence(state)
                if not initial:
                    recording = self.sequence.capture(state)
                    self.recordings.append([recording['name'] + ' — ' + source])
                    self.state_view.set_cursor(len(self.sequence.recordings) - 1)
                self.status.set_text('State captured.' if not initial else 'Add tasks with +. New tasks use the default pose captured when this editor opened.')
                self.refresh()
            panel.work(lambda: panel.session.capture_state(source), received)

        def choose_files(self, save=False, name=None, parent=None, trajectories=False):
            chooser = Gtk.FileChooserDialog(
                title='Save state' if save else 'Import motion' if trajectories else 'Import robot states',
                transient_for=parent or self, modal=True,
                action=Gtk.FileChooserAction.SAVE if save else Gtk.FileChooserAction.OPEN)
            chooser.add_buttons('Cancel', Gtk.ResponseType.CANCEL,
                                'Save' if save else 'Import', Gtk.ResponseType.OK)
            chooser.set_select_multiple(not save)
            folder = ROOT / ('assets/hand_trajectories/real_robot_ff' if trajectories else 'assets/states')
            if folder.is_dir():
                chooser.set_current_folder(str(folder))
            file_filter = Gtk.FileFilter()
            file_filter.set_name('Hand trajectories (*.json)' if trajectories else 'Robot states (*.csv, *.json)')
            for pattern in (('*.json', '*.JSON') if trajectories else ('*.csv', '*.json', '*.CSV', '*.JSON')):
                file_filter.add_pattern(pattern)
            chooser.add_filter(file_filter)
            if save:
                chooser.set_do_overwrite_confirmation(True)
                chooser.set_current_name(Path(name or 'robot_state').name + '.csv')
            try:
                if chooser.run() == Gtk.ResponseType.OK:
                    return [Path(p) for p in chooser.get_filenames()]
                return []
            finally:
                chooser.destroy()

        def add_recording(self, state):
            recording = self.sequence.capture(state)
            self.recordings.append([recording['name'] + ' — ' + recording['source']])
            self.state_view.set_cursor(len(self.sequence.recordings) - 1)
            return recording

        def delete_state(self, _):
            if self.sequence is None or panel.busy or panel.stopping or panel.resetting or not panel.session.ready:
                return
            indices = self.selected_state_indices()
            if not indices:
                return
            self.state_view.get_selection().unselect_all()
            for index in reversed(indices):
                self.sequence.recordings.pop(index)
                self.recordings.remove(self.recordings.get_iter(Gtk.TreePath.new_from_indices([index])))
            if self.sequence.recordings:
                self.state_view.set_cursor(min(indices[0], len(self.sequence.recordings)-1))
            else:
                self.details.set_text('No recorded states. Capture a state or import from file.')
            self.status.set_text('Deleted %d recorded state(s).' % len(indices))
            self.refresh()

        def choose_sequence_file(self, save=False):
            chooser = Gtk.FileChooserDialog(title='Save task sequence' if save else 'Load task sequence',
                transient_for=self, modal=True,
                action=Gtk.FileChooserAction.SAVE if save else Gtk.FileChooserAction.OPEN)
            chooser.add_buttons('Cancel', Gtk.ResponseType.CANCEL,
                                'Save' if save else 'Load', Gtk.ResponseType.OK)
            file_filter = Gtk.FileFilter()
            file_filter.set_name('Task sequences (*.json)')
            file_filter.add_pattern('*.json')
            file_filter.add_pattern('*.JSON')
            chooser.add_filter(file_filter)
            folder = ROOT/'sequences'
            if save:
                folder.mkdir(exist_ok=True)
                chooser.set_do_overwrite_confirmation(True)
                chooser.set_current_name(self.name.get_text().strip()+'.json')
            chooser.set_current_folder(str(folder if folder.is_dir() else ROOT))
            try:
                return Path(chooser.get_filename()) if chooser.run() == Gtk.ResponseType.OK else None
            finally:
                chooser.destroy()

        def save_sequence_file(self, _):
            if self.sequence is None:
                return
            try:
                document = self.sequence.editor_document(self.name.get_text())
                filename = self.choose_sequence_file(save=True)
                if filename is None:
                    return
                write_sequence(filename, document, self.sequence.initial, self.bounds)
                self.status.set_text('Task sequence saved to %s.' % filename)
            except (OSError, ValueError) as exc:
                self.status.set_text('Sequence save failed: ' + str(exc))

        def load_sequence_file(self, _):
            if self.sequence is None:
                return
            try:
                filename = self.choose_sequence_file()
                if filename is None:
                    return
                document = read_sequence(filename, self.sequence.initial, self.bounds)
                # Replace only after the entire file passes validation.
                self.state_view.get_selection().unselect_all()
                self.sequence.tasks = document['tasks']
                self.sequence.recordings = document['recordings']
                self.name.set_text(document['name'])
                self.recordings.clear()
                for state in self.sequence.recordings:
                    self.recordings.append([state['name']+' — '+state['source']])
                self.details.set_text('Select a recorded state to inspect its angles or Cartesian goal.')
                if self.sequence.recordings:
                    self.state_view.set_cursor(0)
                self.refresh_tasks()
                self.status.set_text('Loaded task sequence from %s. Tasks, loops and recorded states restored.' % filename)
            except (OSError, ValueError) as exc:
                self.status.set_text('Sequence load failed: ' + str(exc))

        def import_states(self, _):
            if self.sequence is None:
                return
            paths = self.choose_files()
            if not paths:
                return
            try:
                # Validate the whole selection before adding any recordings.
                states = [read_state(path, self.sequence.initial, self.bounds) for path in paths]
                for state in states:
                    self.add_recording(state)
                self.status.set_text('Imported %d state(s). Open a task and use Read arm goal / Read hand goal.' % len(states))
            except (OSError, ValueError) as exc:
                self.status.set_text('Import failed: ' + str(exc))

        def add_task(self, _):
            if self.sequence is None or panel.busy or panel.stopping or panel.resetting or not panel.session.ready:
                return
            destination = self.insertion_tasks()
            item = self.sequence.add(self.sequence.initial, tasks=destination)
            self.refresh_tasks(self.find_task_path(item))

        def import_tasks(self, _):
            if self.sequence is None:
                return
            paths = self.choose_files(trajectories=True)
            if not paths:
                return
            try:
                documents = [read_hand_trajectory(path, self.sequence.initial['hand'], self.bounds) for path in paths]
                tasks = [trajectory_task(document) for document in documents]
                self.insertion_tasks().extend(tasks)
                self.refresh_tasks(self.find_task_path(tasks[0]))
                self.status.set_text('Imported %d finger trajectory task(s). Arm stays at its current pose; timing uses hand velocity/acceleration settings.' % len(tasks))
            except (OSError, ValueError) as exc:
                self.status.set_text('Task import failed: ' + str(exc))

        def selected(self, view):
            _, paths = view.get_selection().get_selected_rows()
            if not paths:
                return None
            cursor, _ = view.get_cursor()
            return (cursor if cursor is not None and cursor in paths else paths[0]).get_indices()[0]

        def selected_state_indices(self):
            _, paths = self.state_view.get_selection().get_selected_rows()
            return sorted(path.get_indices()[0] for path in paths)

        def can_drop_states(self):
            return (self.sequence is not None and panel.session.ready
                    and not (panel.busy or panel.stopping or panel.resetting))

        def state_button_press(self, view, event):
            drag = self._row_drag[view]
            drag['pressed'] = None
            drag['preserve'] = False
            if event.button == 1 and not event.state & (Gdk.ModifierType.CONTROL_MASK | Gdk.ModifierType.SHIFT_MASK):
                hit = view.get_path_at_pos(int(event.x), int(event.y))
                if hit and view.get_selection().count_selected_rows() > 1 and view.get_selection().path_is_selected(hit[0]):
                    # TreeView normally clears the other rows on press, before
                    # it knows that the click is beginning a multi-row drag.
                    drag['pressed'] = hit[0]
                    drag['preserve'] = True
            return False

        def state_button_release(self, view, event):
            drag = self._row_drag[view]
            drag['preserve'] = False
            if event.button == 1 and drag['pressed'] is not None and not drag['active']:
                view.set_cursor(drag['pressed'])
            drag['pressed'] = None
            return False

        def state_drag_begin(self, view, *_):
            self._row_drag[view]['active'] = True

        def state_drag_end(self, view, *_):
            self._row_drag[view].update(preserve=False, active=False, pressed=None)

        def drag_states_get(self, view, context, data, info, timestamp):
            if not self.can_drop_states():
                return
            states = [self.sequence.recordings[i] for i in self.selected_state_indices()]
            data.set(data.get_target(), 8, json.dumps({'states': states}, allow_nan=False).encode('utf-8'))

        def drag_task_rows_get(self, view, context, data, info, timestamp):
            if not self.can_drop_states():
                return
            paths = self.sequence.selected_task_roots(self.selected_task_paths())
            rows = []
            for path in paths:
                items, index = self.task_location(path)
                rows.append({'path': path, 'identity': id(items[index])})
            data.set(data.get_target(), 8, json.dumps({'tasks': rows}).encode('utf-8'))

        def drop_location(self, view, x, y):
            destination = view.get_dest_row_at_pos(x, y)
            if not destination:
                return (), len(self.sequence.tasks)
            tree_path, position = destination
            path = tuple(tree_path.get_indices())
            items, index = self.task_location(path)
            if is_loop(items[index]) and position in (Gtk.TreeViewDropPosition.INTO_OR_BEFORE,
                                                      Gtk.TreeViewDropPosition.INTO_OR_AFTER):
                return path, len(items[index]['tasks'])
            if position in (Gtk.TreeViewDropPosition.AFTER, Gtk.TreeViewDropPosition.INTO_OR_AFTER):
                index += 1
            return path[:-1], index

        def drag_states_motion(self, view, context, x, y, timestamp):
            source = Gtk.drag_get_source_widget(context)
            if not self.can_drop_states() or source not in (self.state_view, self.task_view):
                Gdk.drag_status(context, Gdk.DragAction(0), timestamp)
                return True
            destination = view.get_dest_row_at_pos(x, y)
            view.set_drag_dest_row(*(destination or (None, Gtk.TreeViewDropPosition.AFTER)))
            Gdk.drag_status(context, Gdk.DragAction.MOVE if source is self.task_view else Gdk.DragAction.COPY, timestamp)
            return True

        def drag_rows_drop(self, view, context, x, y, timestamp):
            source = Gtk.drag_get_source_widget(context)
            if not self.can_drop_states() or source not in (self.state_view, self.task_view):
                Gtk.drag_finish(context, False, False, timestamp)
                return True
            target = task_drag_target if source is self.task_view else state_drag_target
            self._pending_drop = (context, x, y, timestamp)
            view.drag_get_data(context, Gdk.Atom.intern(target, False), timestamp)
            return True

        def drag_states_received(self, view, context, x, y, data, info, timestamp):
            # GTK can request data while checking hover targets. Only commit
            # data explicitly requested by the mouse-release drop handler.
            pending = self._pending_drop
            if pending is None or pending[0] is not context:
                return
            self._pending_drop = None
            _, x, y, timestamp = pending
            success = False
            try:
                if not self.can_drop_states():
                    raise ValueError('Wait until the session is ready to add tasks')
                source = Gtk.drag_get_source_widget(context)
                if source not in (self.state_view, self.task_view):
                    raise ValueError('Drag recorded states or tasks from this editor')
                raw = data.get_data()
                if not raw:
                    raise ValueError('No rows in this drag')
                payload = json.loads(raw.decode('utf-8'))
                parent, index = self.drop_location(view, x, y)
                if source is self.task_view:
                    paths = []
                    for row in payload['tasks']:
                        items, position = self.task_location(row['path'])
                        if id(items[position]) != row['identity']:
                            raise ValueError('Task list changed during the drag; try again')
                        paths.append(row['path'])
                    self._row_drag[self.task_view]['preserve'] = False
                    added = self.sequence.move_tasks(paths, parent=parent, index=index)
                    message = 'Moved %d task(s).' % len(added)
                else:
                    items = self.sequence.tasks
                    if parent:
                        parents, position = self.task_location(parent)
                        items = parents[position]['tasks']
                    added = self.sequence.add_states(payload['states'], tasks=items, index=index, bounds=self.bounds)
                    message = 'Added %d task(s) from recorded states, in state-list order.' % len(added)
                self.refresh_tasks(self.find_task_path(added[0]))
                selection = self.task_view.get_selection()
                selection.unselect_all()
                for item in added:
                    selection.select_path(Gtk.TreePath.new_from_indices(self.find_task_path(item)))
                self.status.set_text(message)
                success = True
            except (ValueError, KeyError, TypeError, UnicodeError) as exc:
                self.status.set_text('Cannot drop here: ' + str(exc))
            finally:
                view.set_drag_dest_row(None, Gtk.TreeViewDropPosition.AFTER)
                Gtk.drag_finish(context, success, False, timestamp)

        def remove_task(self, _):
            if not self.can_drop_states():
                return
            paths = self.sequence.selected_task_roots(self.selected_task_paths())
            if paths:
                self.sequence.remove_tasks(paths)
                self.refresh_tasks(paths[0][:-1]+(max(0, paths[0][-1]-1),))

        def selected_task_paths(self):
            _, paths = self.task_view.get_selection().get_selected_rows()
            return sorted(tuple(path.get_indices()) for path in paths)

        def selected_task_path(self):
            paths = self.selected_task_paths()
            cursor, _ = self.task_view.get_cursor()
            cursor = tuple(cursor.get_indices()) if cursor is not None else None
            return cursor if cursor in paths else paths[0] if paths else None

        def task_location(self, path):
            path = (path,) if isinstance(path, int) else tuple(path)
            return self.sequence.task_location(path)

        def task_rows(self, items=None, parent=()):
            items = self.sequence.tasks if items is None else items
            for index, item in enumerate(items):
                path = parent+(index,)
                yield path, item
                if is_loop(item):
                    yield from self.task_rows(item['tasks'], path)

        def find_task_path(self, target):
            return next(path for path, item in self.task_rows() if item is target)

        def insertion_tasks(self):
            path = self.selected_task_path()
            if path is None:
                return self.sequence.tasks
            items, index = self.task_location(path)
            return items[index]['tasks'] if is_loop(items[index]) else items

        def add_loop(self, _):
            if self.sequence is None:
                return
            item = self.sequence.add_loop(tasks=self.insertion_tasks())
            self.refresh_tasks(self.find_task_path(item))
            self.status.set_text('Loop added. Double-click to set repetitions. Drag tasks inside, or select the loop and use + or Import motion.')

        def move_out(self, _):
            path = self.selected_task_path()
            if path is None or len(path) < 2:
                self.status.set_text('Select a subtask inside a loop to move it out.')
                return
            items, index = self.task_location(path)
            parents, parent_index = self.task_location(path[:-1])
            parents.insert(parent_index+1, items.pop(index))
            self.refresh_tasks(path[:-2]+(parent_index+1,))

        def move_into_loop(self, _):
            selected = self.selected_task_path()
            if selected is None:
                return
            choices = [(path, item) for path, item in self.task_rows()
                       if is_loop(item) and path[:len(selected)] != selected]
            if not choices:
                self.status.set_text('Add a loop first, then select the task to move into it.')
                return
            dialog = Gtk.Dialog(title='Move into loop', transient_for=self, modal=True)
            dialog.add_buttons('Cancel', Gtk.ResponseType.CANCEL, 'Move', Gtk.ResponseType.OK)
            choice = Gtk.ComboBoxText()
            for number, (path, item) in enumerate(choices):
                choice.append(str(number), '%s — %s' % ('.'.join(str(i+1) for i in path), item['name']))
            choice.set_active(0)
            dialog.get_content_area().pack_start(choice, False, False, 12)
            dialog.show_all()
            if dialog.run() == Gtk.ResponseType.OK:
                target = choices[int(choice.get_active_id())][1]
                items, index = self.task_location(selected)
                item = items.pop(index)
                target['tasks'].append(item)
                self.refresh_tasks(self.find_task_path(item))
            dialog.destroy()

        def refresh_tasks(self, selected=0):
            self.tasks.clear()
            rows = {}
            for path, task in self.task_rows():
                detail = ('loop ×%d, %d subtasks' % (task['repeat'], len(task['tasks'])) if is_loop(task)
                          else 'hand only, %d points' % len(task['hand_path']['points']) if 'hand_path' in task
                          else task['order'].replace('_', ' → '))
                if 'duration_s' in task:
                    detail += ', %.2f s' % task['duration_s']
                rows[path] = self.tasks.append(rows.get(path[:-1]), ['%d. %s (%s)' % (path[-1]+1, task['name'], detail)])
            if self.sequence.tasks:
                selected = (max(0, selected),) if isinstance(selected, int) else tuple(selected)
                if selected not in rows:
                    selected = selected[:-1] if selected[:-1] in rows else next(iter(rows))
                self.task_view.expand_all()
                self.task_view.set_cursor(Gtk.TreePath.new_from_indices(selected))
            self.refresh()

        def show_state(self, _):
            self.refresh()
            index = self.selected(self.state_view)
            if index is None or self.sequence is None:
                return
            state = self.sequence.recordings[index]
            lines = [state['name'] + ' — angles in degrees']
            if len(self.selected_state_indices()) > 1:
                lines.insert(0, '%d states selected. Drag to Tasks to add them in list order.' % len(self.selected_state_indices()))
            for group in ('arm', 'hand'):
                lines.append(group.capitalize())
                lines.extend('%s: %.3f°' % (name, math.degrees(value)) for name, value in state.get(group, {}).items())
            if state.get('arm_goal_mode') == 'pose':
                pose = state['arm_pose']
                lines.extend(['Arm flange goal (world frame)',
                              'XYZ (m): ' + ', '.join('%.6f' % v for v in pose['position']),
                              'RPY (°): ' + ', '.join('%.3f' % math.degrees(v) for v in pose['rpy'])])
            self.details.set_text('\n'.join(lines))

        def edit_task(self, _, path, column):
            if self.sequence is None or panel.busy or not panel.session.ready:
                return
            selected_path = tuple(path.get_indices())
            items, index = self.task_location(selected_path)
            original = items[index]
            if is_loop(original):
                self.edit_loop(selected_path)
                return
            if 'hand_path' in original:
                self.edit_hand_path(selected_path)
                return
            dialog = Gtk.Dialog(title='Edit ' + original['name'], transient_for=self, modal=True)
            dialog.set_default_size(850, 650)
            dialog.add_buttons('Cancel', Gtk.ResponseType.CANCEL, 'Apply', Gtk.ResponseType.OK)
            body = dialog.get_content_area()
            body.set_spacing(10)
            body.set_border_width(12)
            title = Gtk.Entry(text=original['name'])
            body.pack_start(title, False, False, 0)
            order = Gtk.ComboBoxText()
            order.append('arm_hand', 'Move arm, then hand')
            order.append('hand_arm', 'Move hand, then arm')
            order.append('hand', 'Hand only')
            order.append('arm', 'Arm only')
            order.set_active_id(original['order'])
            body.pack_start(order, False, False, 0)
            states = Gtk.ComboBoxText()
            for number, state in enumerate(self.sequence.recordings):
                states.append(str(number), state['name'] + ' — ' + state['source'])
            selected = self.selected(self.state_view)
            if self.sequence.recordings:
                states.set_active(selected if selected is not None else len(self.sequence.recordings) - 1)
            body.pack_start(Gtk.Label(label='Recorded state to read:', xalign=0), False, False, 0)
            body.pack_start(states, False, False, 0)
            mode = Gtk.ComboBoxText()
            mode.append('joints', 'Arm joint angles')
            mode.append('pose', 'End-of-arm position and orientation')
            mode.set_active_id(original.get('arm_goal_mode', 'joints'))
            body.pack_start(Gtk.Label(label='Specify arm goal using:', xalign=0), False, False, 0)
            body.pack_start(mode, False, False, 0)
            columns = Gtk.Box(spacing=20)
            body.pack_start(columns, True, True, 0)
            fields = {'arm': {}, 'hand': {}}
            group_boxes = {}
            read_buttons = []
            arm_stack = Gtk.Stack()
            for group in ('arm', 'hand'):
                box = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=8)
                group_boxes[group] = box
                columns.pack_start(box, True, True, 0)
                button = self.button('Read %s goal' % group, lambda _, g=group: read(g), box)
                button.set_sensitive(bool(self.sequence.recordings))
                read_buttons.append(button)
                grid = Gtk.Grid(column_spacing=12, row_spacing=6)
                for row, (name, value) in enumerate((original[group] or self.sequence.initial[group]).items()):
                    field = Gtk.Entry(text='%.10f' % math.degrees(value))
                    field.set_width_chars(14)
                    lo, hi = self.bounds[name]
                    field.set_tooltip_text('Limits: %.3f° to %.3f°' % (math.degrees(lo), math.degrees(hi)))
                    grid.attach(Gtk.Label(label=name, xalign=0), 0, row, 1, 1)
                    grid.attach(field, 1, row, 1, 1)
                    fields[group][name] = field
                if group == 'arm':
                    arm_stack.add_named(grid, 'joints')
                    pose_grid = Gtk.Grid(column_spacing=12, row_spacing=6)
                    pose_fields = []
                    saved_pose = original.get('arm_pose')
                    values = (saved_pose['position'] + [math.degrees(v) for v in saved_pose['rpy']]) if saved_pose else [None] * 6
                    for row, (label, value) in enumerate(zip(('X (m)', 'Y (m)', 'Z (m)', 'Roll (°)', 'Pitch (°)', 'Yaw (°)'), values)):
                        field = Gtk.Entry(text='%.10f' % value if value is not None else '')
                        field.set_width_chars(14)
                        pose_grid.attach(Gtk.Label(label=label, xalign=0), 0, row, 1, 1)
                        pose_grid.attach(field, 1, row, 1, 1)
                        pose_fields.append(field)
                    pose_grid.attach(Gtk.Label(label='Arm flange (ra_flange), world frame', xalign=0), 0, 6, 2, 1)
                    arm_stack.add_named(pose_grid, 'pose')
                    self.scrolled(box, arm_stack)
                else:
                    self.scrolled(box, grid)
            error = Gtk.Label(label='All joint angles are in degrees.', xalign=0)
            error.set_line_wrap(True)
            body.pack_start(error, False, False, 0)
            def show_mode(*_):
                arm_stack.set_visible_child_name(mode.get_active_id())
                active = order.get_active_id().split('_')
                for group, box in group_boxes.items():
                    box.set_sensitive(group in active)
                mode.set_sensitive('arm' in active)
                error.set_text('Hand only: the arm stays in place.' if active == ['hand'] else
                               'Arm only: the hand stays in place.' if active == ['arm'] else
                               'Joint angles and roll/pitch/yaw are in degrees; XYZ is in metres in the world frame.')
            mode.connect('changed', show_mode)
            order.connect('changed', show_mode)
            def fill_arm_pose(state):
                if 'arm_pose' in state:
                    values = state['arm_pose']['position'] + [math.degrees(v) for v in state['arm_pose']['rpy']]
                    for field, value in zip(pose_fields, values):
                        field.set_text('%.10f' % value)
            def read(group):
                selection = states.get_active_id()
                if selection is None:
                    error.set_text('Capture and select a recorded state first.')
                    return
                recording = self.sequence.recordings[int(selection)]
                if group == 'arm' and recording.get('hand_only'):
                    error.set_text('This state contains finger joints only. Use Read hand goal.')
                    return
                if group == 'arm':
                    if recording.get('arm_goal_mode') == 'pose':
                        mode.set_active_id('pose')
                    elif 'arm_pose' not in recording:
                        mode.set_active_id('joints')
                for name, field in fields[group].items():
                    if name in recording.get(group, {}):
                        field.set_text('%.10f' % math.degrees(recording[group][name]))
                if group == 'arm':
                    fill_arm_pose(recording)
                error.set_text('%s goal read from %s.' % (group.capitalize(), recording['name']))
            def current(_):
                def received(state):
                    if not dialog.get_visible():
                        return
                    self.bounds = state['bounds']
                    for group, entries in fields.items():
                        for name, field in entries.items():
                            field.set_text('%.10f' % math.degrees(state[group][name]))
                    fill_arm_pose(state)
                    error.set_text('Current simulation state loaded.')
                panel.work(lambda: panel.session.capture_state('current'), received)
            def edited_task():
                task = copy.deepcopy(original)
                task.update(name=title.get_text().strip(), order=order.get_active_id())
                active = task['order'].split('_')
                task.setdefault('arm_goal_mode', 'joints')
                if 'arm' in active:
                    task['arm_goal_mode'] = mode.get_active_id()
                if not task['name']:
                    raise ValueError('Enter a task name.')
                for group, entries in fields.items():
                    if not task[group]:
                        task[group] = copy.deepcopy(self.sequence.initial[group])
                    if group not in active:
                        continue
                    if group == 'arm' and task['arm_goal_mode'] == 'pose':
                        continue
                    for name, field in entries.items():
                        angle = math.radians(float(field.get_text()))
                        lo, hi = self.bounds[name]
                        if not math.isfinite(angle) or angle < lo - 1e-9 or angle > hi + 1e-9:
                            raise ValueError('%s must be between %.3f° and %.3f°.' % (name, math.degrees(lo), math.degrees(hi)))
                        task[group][name] = max(lo, min(hi, angle))
                if 'arm' in active and task['arm_goal_mode'] == 'pose':
                    values = [float(field.get_text()) for field in pose_fields]
                    task['arm_pose'] = validate_arm_pose({'frame': 'world', 'link': ARM_TIP_LINK,
                                                        'position': values[:3],
                                                        'rpy': [math.radians(v) for v in values[3:]]})
                return task

            def save_state(_):
                try:
                    state = edited_task()
                    state.pop('order', None)
                    if state['arm_goal_mode'] == 'pose':
                        state['arm'] = {}
                    state = validate_state(state, self.sequence.initial, self.bounds)
                    paths = self.choose_files(save=True, name=state['name'], parent=dialog)
                    if not paths:
                        return
                    filename = paths[0]
                    write_state(filename, state)
                    state['source'] = 'saved: ' + filename.name
                    recording = self.add_recording(state)
                    states.append(str(len(self.sequence.recordings) - 1), recording['name'] + ' — ' + recording['source'])
                    states.set_active(len(self.sequence.recordings) - 1)
                    for button in read_buttons:
                        button.set_sensitive(True)
                    error.set_text('State saved to %s and added to recorded states.' % filename)
                except (OSError, ValueError) as exc:
                    error.set_text('Save failed: ' + str(exc))

            state_controls = Gtk.Box(spacing=8)
            self.button('Use current state', current, state_controls)
            self.button('Save state', save_state, state_controls)
            body.pack_start(state_controls, False, False, 0)
            dialog.show_all()
            show_mode()
            while dialog.run() == Gtk.ResponseType.OK:
                if panel.busy or not panel.session.ready:
                    error.set_text('Wait until simulation is ready before applying this task.')
                    continue
                try:
                    task = edited_task()
                    items[index] = task
                    self.refresh_tasks(selected_path)
                    break
                except ValueError as exc:
                    error.set_text(str(exc))
            dialog.destroy()

        def edit_loop(self, path):
            items, index = self.task_location(path)
            loop = items[index]
            dialog = Gtk.Dialog(title='Edit loop', transient_for=self, modal=True)
            dialog.add_buttons('Cancel', Gtk.ResponseType.CANCEL, 'Apply', Gtk.ResponseType.OK)
            body = dialog.get_content_area()
            body.set_border_width(12)
            body.set_spacing(10)
            title = Gtk.Entry(text=loop['name'])
            body.pack_start(title, False, False, 0)
            body.pack_start(Gtk.Label(label='Repeat count:', xalign=0), False, False, 0)
            repeat = Gtk.SpinButton.new_with_range(1, 1000, 1)
            repeat.set_value(loop['repeat'])
            repeat.set_numeric(True)
            body.pack_start(repeat, False, False, 0)
            note = Gtk.Label(label='All subtasks run in order on every repetition.\nSelect this loop in the task list to add or import subtasks.\nUse Move into loop / Move out to organize existing tasks.', xalign=0)
            body.pack_start(note, False, False, 0)
            dialog.show_all()
            while dialog.run() == Gtk.ResponseType.OK:
                if title.get_text().strip():
                    repeat.update()
                    loop.update(name=title.get_text().strip(), repeat=repeat.get_value_as_int())
                    self.refresh_tasks(path)
                    break
                note.set_text('Enter a loop name.')
            dialog.destroy()

        def edit_hand_path(self, path):
            selected_path = path
            items, index = self.task_location(path)
            task = items[index]
            path = task['hand_path']
            dialog = Gtk.Dialog(title='Edit ' + task['name'], transient_for=self, modal=True)
            dialog.set_default_size(1050, 550)
            dialog.add_buttons('Cancel', Gtk.ResponseType.CANCEL, 'Apply', Gtk.ResponseType.OK)
            body = dialog.get_content_area()
            body.set_border_width(12)
            body.set_spacing(10)
            title = Gtk.Entry(text=task['name'])
            body.pack_start(title, False, False, 0)
            note = Gtk.Label(label='Finger-only trajectory — arm stays in place. Angles below are in degrees.\nDuration includes the approach to the first waypoint. Durations requiring excessive speed/acceleration are rejected.', xalign=0)
            note.set_line_wrap(True)
            body.pack_start(note, False, False, 0)
            timing = Gtk.Box(spacing=10)
            timing.pack_start(Gtk.Label(label='Duration (seconds, 0 = automatic):', xalign=0), False, False, 0)
            duration = Gtk.SpinButton.new_with_range(0, max(86400, task.get('duration_s', 0)), .1)
            duration.set_digits(2)
            duration.set_numeric(True)
            duration.set_value(task.get('duration_s', 0))
            timing.pack_start(duration, False, False, 0)
            body.pack_start(timing, False, False, 0)
            model = Gtk.ListStore(int, *([float]*len(path['joint_names'])))
            view = Gtk.TreeView(model=model)
            for i, name in enumerate(['Point']+path['joint_names']):
                view.append_column(Gtk.TreeViewColumn(name, Gtk.CellRendererText(), text=i))
            for i, point in enumerate(path['points'], 1):
                model.append([i]+[round(math.degrees(v), 4) for v in point['positions']])
            self.scrolled(body, view)
            dialog.show_all()
            while dialog.run() == Gtk.ResponseType.OK:
                if title.get_text().strip():
                    task['name'] = title.get_text().strip()
                    duration.update()
                    if duration.get_value() > 0:
                        task['duration_s'] = duration.get_value()
                    else:
                        task.pop('duration_s', None)
                    self.refresh_tasks(selected_path)
                    break
                note.set_text('Enter a task name.')
            dialog.destroy()

        def plan(self, execute):
            if self.sequence is None:
                return
            try:
                document = self.sequence.document(self.name.get_text())
            except ValueError as exc:
                self.status.set_text(str(exc))
                return
            document['recordings'] = copy.deepcopy(self.sequence.recordings)
            def run():
                runtime = ROOT / '.runtime'
                runtime.mkdir(exist_ok=True)
                with tempfile.NamedTemporaryFile(mode='w', suffix='.json', prefix='custom-', dir=runtime, delete=False) as stream:
                    json.dump(document, stream, indent=2)
                    filename = Path(stream.name)
                try:
                    args = ['--sequence', '/project/' + filename.relative_to(ROOT).as_posix()]
                    if execute:
                        args.append('--execute')
                    panel.session.terminal_task('custom-plan', *args)
                finally:
                    filename.unlink(missing_ok=True)
            self.status.set_text('Planning custom trajectory… Follow progress in the task terminal.')
            panel.work(run, lambda _: self.completed())

        def completed(self):
            if not self.closed:
                self.status.set_text('Task terminal closed. Saved runs are listed in the main panel; check the terminal result for success.')
                panel.refresh_runs()
                self.refresh()

    return Editor()
