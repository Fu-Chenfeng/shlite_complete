"""Real Ctrl/Shift selection, state drops, task reordering and bulk deletion.

Run with xvfb-run and the host's python3-gi. XTest supplies real mouse events.
"""
import ctypes
from pathlib import Path
import sys
from unittest.mock import Mock

import gi
gi.require_version('Gtk', '3.0')
from gi.repository import Gtk, GLib

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'app'))
from custom_trajectory_editor import create_editor


class Panel(Gtk.Window):
    def __init__(self):
        super().__init__()
        self.session = Mock(ready=True)
        self.session.capture_state.return_value = {
            'source': 'current', 'arm': {'a': .1}, 'hand': {'h': .2},
            'bounds': {'a': [-2, 2], 'h': [-1, 1]}}
        self.busy = self.stopping = self.resetting = False

    def work(self, action, on_success=None):
        result = action()
        if on_success:
            on_success(result)


panel = Panel()
panel.show_all()
editor = create_editor(panel, Gtk, GLib)
for i in range(3):
    editor.add_recording({'source': 'test', 'name': 'Pose %d' % (i+1),
                          'arm': {'a': .1+i*.1}, 'hand': {'h': .2+i*.1}})
editor.state_view.get_selection().unselect_all()
x11 = ctypes.CDLL('libX11.so.6')
xtest = ctypes.CDLL('libXtst.so.6')
x11.XOpenDisplay.argtypes = [ctypes.c_char_p]
x11.XOpenDisplay.restype = ctypes.c_void_p
x11.XFlush.argtypes = [ctypes.c_void_p]
x11.XStringToKeysym.argtypes = [ctypes.c_char_p]
x11.XStringToKeysym.restype = ctypes.c_ulong
x11.XKeysymToKeycode.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
x11.XKeysymToKeycode.restype = ctypes.c_uint
xtest.XTestFakeMotionEvent.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_ulong]
xtest.XTestFakeButtonEvent.argtypes = [ctypes.c_void_p, ctypes.c_uint, ctypes.c_int, ctypes.c_ulong]
xtest.XTestFakeKeyEvent.argtypes = [ctypes.c_void_p, ctypes.c_uint, ctypes.c_int, ctypes.c_ulong]
display = x11.XOpenDisplay(None)
errors, completed = [], []


def later(delay, callback):
    def run():
        try:
            callback()
        except Exception as exc:
            errors.append(exc)
            Gtk.main_quit()
        return False
    GLib.timeout_add(delay, run)


def row_point(view, index, bottom=False):
    x, y = view.get_bin_window().get_origin()[-2:]
    row = view.get_background_area(Gtk.TreePath.new_from_indices([index]), None)
    return x+50, y+row.y+(row.height-2 if bottom else row.height//2)


def click_row(view, index, modifier=None):
    xtest.XTestFakeMotionEvent(display, 0, *row_point(view, index), 0)
    key = x11.XKeysymToKeycode(display, x11.XStringToKeysym(modifier)) if modifier else None
    if key:
        xtest.XTestFakeKeyEvent(display, key, 1, 0)
    xtest.XTestFakeButtonEvent(display, 1, 1, 0)
    xtest.XTestFakeButtonEvent(display, 1, 0, 0)
    if key:
        xtest.XTestFakeKeyEvent(display, key, 0, 0)
    x11.XFlush(display)


def drag(source, source_index, destination, destination_index, done):
    start = row_point(source, source_index)
    if destination_index is None:
        x, y = destination.get_bin_window().get_origin()[-2:]
        end = x+70, y+30
    else:
        end = row_point(destination, destination_index, bottom=True)
    print('Drag:', start, '->', end, flush=True)
    xtest.XTestFakeMotionEvent(display, 0, *start, 0)
    xtest.XTestFakeButtonEvent(display, 1, 1, 0)
    x11.XFlush(display)
    def move(step=1):
        xy = [round(a+(b-a)*step/25) for a, b in zip(start, end)]
        xtest.XTestFakeMotionEvent(display, 0, *xy, 0)
        x11.XFlush(display)
        if step < 25:
            later(25, lambda: move(step+1))
        else:
            xtest.XTestFakeButtonEvent(display, 1, 0, 0)
            x11.XFlush(display)
            later(500, done)
    later(25, move)


def select_states():
    click_row(editor.state_view, 0)
    later(150, ctrl_state)


def ctrl_state():
    click_row(editor.state_view, 2, b'Control_L')
    later(150, check_ctrl)


def check_ctrl():
    assert editor.selected_state_indices() == [0, 2]
    click_row(editor.state_view, 0)
    later(150, shift_state)


def shift_state():
    click_row(editor.state_view, 2, b'Shift_L')
    later(150, drag_states)


def drag_states():
    assert editor.selected_state_indices() == [0, 1, 2]
    drag(editor.state_view, 0, editor.task_view, None, select_tasks)


def select_tasks():
    assert [t['name'] for t in editor.sequence.tasks] == ['Pose 1', 'Pose 2', 'Pose 3'], ([t['name'] for t in editor.sequence.tasks], editor.status.get_text())
    click_row(editor.task_view, 0)
    later(150, ctrl_task)


def ctrl_task():
    click_row(editor.task_view, 1, b'Control_L')
    later(150, drag_tasks)


def drag_tasks():
    assert editor.selected_task_paths() == [(0,), (1,)]
    drag(editor.task_view, 0, editor.task_view, 2, check_reorder)


def check_reorder():
    assert [t['name'] for t in editor.sequence.tasks] == ['Pose 3', 'Pose 1', 'Pose 2'], ([t['name'] for t in editor.sequence.tasks], editor.status.get_text())
    click_row(editor.task_view, 0)
    later(150, ctrl_delete)


def ctrl_delete():
    click_row(editor.task_view, 2, b'Control_L')
    later(150, finish)


def finish():
    assert editor.selected_task_paths() == [(0,), (2,)]
    editor.remove_button.clicked()
    assert [t['name'] for t in editor.sequence.tasks] == ['Pose 1']
    assert len(editor.sequence.recordings) == 3
    assert panel.session.capture_state.call_count == 1
    completed.append(True)
    Gtk.main_quit()


later(400, select_states)
later(10000, Gtk.main_quit)
Gtk.main()
editor.destroy()
panel.destroy()
if errors:
    raise errors[0]
assert completed, 'Timed out during mouse selection/drag checks'
print('Real mouse checks passed: Ctrl/Shift selection, recorded states to tasks, multi-task reordering, and bulk deletion.')
