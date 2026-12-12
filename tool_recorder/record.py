"""Sensor acquisition and manual markers, saved in REAL_ROBOT_FF result format."""

import math
from pathlib import Path
import statistics
import threading
import time

from ff_output import FFStore, safe_name

METHODS = ("local_pls_qp", "common_qp")


def finite_number(value):
    number = float(value)
    if not math.isfinite(number):
        raise ValueError("A finite number is required")
    return number


def parse_adc(frame, column=None):
    try:
        return finite_number(frame if column is None else frame.split(",")[column])
    except (ValueError, IndexError):
        return None


class Recorder:
    def __init__(self, folder, metadata, window=0.5, minimum=5, notify=print):
        self.folder = Path(folder)
        self.folder.mkdir(parents=True, exist_ok=True)
        self.metadata = metadata
        self.window, self.minimum, self.notify = window, minimum, notify
        self.origin = time.monotonic()
        self.lock = threading.RLock()
        self.active = None
        self.trajectory = ""
        self.stores = {}
        self.total = self.valid = 0
        self.last_adc = self.last_valid_s = None
        self.error = None
        self.closed = False

    @property
    def output_folder(self):
        return self.folder / safe_name(self.trajectory)

    def select_trajectory(self, name):
        if self.active:
            raise ValueError("End or invalidate the current trial first")
        if not name.strip():
            raise ValueError("Select a trajectory first")
        self.trajectory = name

    def start(self, method, rho=None, target=None, pose=None):
        if self.active:
            raise ValueError("End or invalidate the current trial first")
        if self.error:
            raise ValueError("Sensor stopped: " + self.error)
        if not self.trajectory:
            raise ValueError("Select a trajectory first")
        if method not in METHODS:
            raise ValueError("Select an FF method")
        phase = self.metadata["phase"]
        if phase not in ("calibration", "evaluation"):
            raise ValueError("Choose calibration or evaluation")
        rho = finite_number(rho)
        target = finite_number(target) if target is not None and str(target).strip() else None
        if phase == "calibration" and target is not None:
            raise ValueError("Target ADC is only used for evaluation")
        if pose is not None and (pose["rho"] != rho or pose["pose_stage"] != phase):
            raise ValueError("Pose, score and recording type do not match")
        if pose is not None and "target_adc" in pose and target != pose["target_adc"]:
            raise ValueError("Target ADC does not match the selected evaluation pose")
        if self.trajectory in self.stores and not self.stores[self.trajectory].present():
            self.stores.pop(self.trajectory).close()
        if self.trajectory not in self.stores:
            definition = next((row for row in self.metadata.get("trajectory_choices", [])
                               if row["name"] == self.trajectory), dict(method=method))
            self.stores[self.trajectory] = FFStore(self.folder, self.trajectory, self.metadata, definition)
        self.store = self.stores[self.trajectory]
        row = self.store.start(phase, method, rho, target, pose)
        self.active = dict(id=row["id"], rho=rho, status="recording", sample_count=0,
                           achieved_adc=None, support="unknown")
        self.report_row = row
        self.samples = []
        self.window_start = self.window_end = None
        return row["id"]

    def mark(self, now=None):
        if not self.active:
            raise ValueError("Start a trial first")
        if self.window_start is not None:
            raise ValueError("This trial already has a measurement")
        now = time.monotonic() if now is None else now
        self.window_start, self.window_end = now, now + self.window
        self.active["status"] = "measuring"

    def ingest(self, frame, value, now=None):
        now = time.monotonic() if now is None else now
        self.total += 1
        if value is not None:
            self.valid += 1
            self.last_adc, self.last_valid_s = value, now-self.origin
        if (self.active and self.active["status"] == "measuring"
                and self.window_start <= now < self.window_end and value is not None):
            self.samples.append(value)
        self.tick(now)

    def tick(self, now=None):
        now = time.monotonic() if now is None else now
        if self.active and self.active["status"] == "measuring" and now >= self.window_end:
            enough = len(self.samples) >= self.minimum
            self.active.update(status="measured" if enough else "insufficient_samples",
                               achieved_adc=statistics.median(self.samples) if enough else None,
                               sample_count=len(self.samples))
            self.notify("Measurement ready")

    def finish(self, support="unknown", note="", forced_status=None):
        if not self.active:
            raise ValueError("No active trial")
        if not forced_status and self.active["status"] not in ("measured", "insufficient_samples"):
            raise ValueError("Mark a measurement and wait for it to finish, or invalidate the trial")
        raw_status = forced_status or ("completed" if self.active["status"] == "measured" else "insufficient_samples")
        try:
            self.store.finish(self.report_row, raw_status, self.active["achieved_adc"], support, note,
                              self.active["sample_count"])
        except ValueError:
            if not self.store.present():
                self.active = None
            raise
        result = dict(self.report_row)
        self.active = None
        return result

    def sensor_failed(self, error):
        self.error = str(error)
        if self.active:
            self.finish(note=self.error, forced_status="sensor_error")

    def close(self):
        if self.closed:
            return
        try:
            if self.active and self.store.present():
                self.finish(note="Recorder closed before trial ended", forced_status="interrupted")
            self.active = None
        finally:
            for store in self.stores.values():
                store.close()
            self.closed = True


def acquire(recorder, stop, device=None, column=None):
    try:
        partial = b""
        discard = device is not None  # Discard a possibly incomplete first line.
        while not stop.is_set():
            if device is None:
                if stop.wait(0.02):
                    break
                value = round(500 + 80 * math.sin(time.monotonic()), 2)
                frame = str(value)
            else:
                chunk = device.read_until(b"\n", size=512)
                if not chunk:
                    with recorder.lock:
                        recorder.tick()
                    continue
                if discard:
                    discard = not chunk.endswith(b"\n")
                    continue
                partial += chunk
                if len(partial) > 512:
                    frame, value = "<overlong frame>", None
                    discard = not chunk.endswith(b"\n")
                    partial = b""
                elif not chunk.endswith(b"\n"):
                    with recorder.lock:
                        recorder.tick()
                    continue
                else:
                    frame = partial.decode("ascii", errors="backslashreplace").strip()
                    partial = b""
                    value = parse_adc(frame, column)
            with recorder.lock:
                recorder.ingest(frame, value)
    except Exception as error:
        with recorder.lock:
            recorder.sensor_failed(error)
        print(f"\nSensor stopped: {error}. Close the recorder window after checking the result.", flush=True)


