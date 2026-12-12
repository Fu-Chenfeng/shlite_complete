#!/usr/bin/env python3
"""Select a trajectory label and record manually marked tool sensor data."""

import argparse
import hashlib
import json
from pathlib import Path
import threading
import time

from record import METHODS, Recorder, acquire, finite_number


def pose_options(path, tool, method):
    """Load explicit exported scores; never infer rho from joint angles."""
    raw = path.read_bytes()
    document = json.loads(raw)
    if document.get("task") != tool:
        raise ValueError(f"Pose file tool does not match {tool}: {path}")
    data = document.get("methods", {}).get(method)
    if not isinstance(data, dict):
        raise ValueError(f"Pose file has no method {method}: {path}")
    result = {}
    for stage in ("calibration", "evaluation"):
        poses = data.get(stage + "_poses", [])
        if not isinstance(poses, list):
            raise ValueError(f"Invalid {stage} pose list: {path}")
        result[stage] = []
        for index, pose in enumerate(poses, 1):
            if not isinstance(pose, dict) or "rho" not in pose:
                raise ValueError(f"Missing rho for {stage} pose {index}: {path}")
            result[stage].append(dict(pose_index=index, pose_stage=stage,
                rho=finite_number(pose["rho"]), poses_file=path.name,
                poses_sha256=hashlib.sha256(raw).hexdigest()))
            if "target_adc" in pose:
                result[stage][-1]["target_adc"] = finite_number(pose["target_adc"])
    return result


def load_choices(path):
    data = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(data, list) or not data:
        raise ValueError("Trajectory list must be a nonempty JSON array")
    names = set()
    for row in data:
        if not isinstance(row, dict) or any(not isinstance(row.get(k), str) or not row[k].strip()
                                            for k in ("name", "tool", "method")):
            raise ValueError("Each trajectory needs name, tool and method strings")
        if row["method"] not in METHODS or row["name"] in names:
            raise ValueError("Trajectory names must be unique and methods must be local_pls_qp or common_qp")
        names.add(row["name"])
        if row.get("default_phase", "calibration") not in ("calibration", "evaluation"):
            raise ValueError("default_phase must be calibration or evaluation")
        if "pose_file" in row:
            if not isinstance(row["pose_file"], str) or not row["pose_file"].strip():
                raise ValueError("pose_file must be a nonempty filename")
            row["poses"] = pose_options(path.parent / row["pose_file"], row["tool"], row["method"])
        if "evaluation_pose_file" in row:
            extra = pose_options(path.parent / row["evaluation_pose_file"], row["tool"], row["method"])
            row.setdefault("poses", {})["evaluation"] = extra["evaluation"]
        if "evaluation_targets" in row:
            targets = row["evaluation_targets"]
            poses = row.get("poses", {}).get("evaluation", [])
            if not isinstance(targets, list) or len(targets) != len(poses) or not poses:
                raise ValueError("evaluation_targets must contain one ADC value per evaluation pose")
            targets = [finite_number(value) for value in targets]
            if any(a >= b for a, b in zip(targets, targets[1:])):
                raise ValueError("Evaluation targets must be in increasing ADC order")
            for pose, target in zip(poses, targets):
                if "target_adc" in pose and pose["target_adc"] != target:
                    raise ValueError("Evaluation target does not match the pose file")
                pose["target_adc"] = target
        if "target_range" in row:
            bounds = row["target_range"]
            if not isinstance(bounds, list) or len(bounds) != 2:
                raise ValueError("target_range needs two ADC values")
            row["target_range"] = [finite_number(value) for value in bounds]
            if row["target_range"][0] >= row["target_range"][1]:
                raise ValueError("target_range must have increasing ADC endpoints")
            if any(not row["target_range"][0] <= pose["target_adc"] <= row["target_range"][1]
                   for pose in row.get("poses", {}).get("evaluation", []) if "target_adc" in pose):
                raise ValueError("Evaluation target is outside target_range")
        if row.get("evaluation_order") == "rho_ascending":
            row.get("poses", {}).get("evaluation", []).sort(key=lambda pose: pose["rho"])
    return data


class Window:
    def __init__(self, root, recorder, choices, stop, worker):
        import tkinter as tk
        from tkinter import ttk, messagebox

        self.root, self.recorder, self.stop, self.worker = root, recorder, stop, worker
        self.messagebox = messagebox
        self.choices = {row["name"]: row for row in choices}
        root.title("Tool data recorder — manual markers")
        root.minsize(640, 560)
        body = ttk.Frame(root, padding=16)
        body.pack(fill="both", expand=True)
        body.columnconfigure(1, weight=1)
        ttk.Label(body, text="SIMULATED SENSOR" if recorder.metadata["sensor"] == "demo" else "ARDUINO SENSOR",
                  font=("Sans", 13, "bold")).grid(row=0, column=0, columnspan=2, sticky="w")
        ttk.Label(body, text="Select the label matching the trajectory you run on the robot.").grid(
            row=1, column=0, columnspan=2, sticky="w", pady=(4, 12))
        self.selection = tk.StringVar(value=choices[0]["name"])
        ttk.Label(body, text="Trajectory").grid(row=2, column=0, sticky="w")
        self.trajectory_box = ttk.Combobox(body, state="readonly", textvariable=self.selection,
                                          values=list(self.choices), width=40)
        self.trajectory_box.grid(row=2, column=1, sticky="ew", pady=4)
        self.trajectory_box.bind("<<ComboboxSelected>>", self.select)
        self.details = tk.StringVar()
        ttk.Label(body, textvariable=self.details).grid(row=3, column=0, columnspan=2, sticky="w")
        self.phase = tk.StringVar(value=choices[0].get("default_phase", "calibration"))
        ttk.Label(body, text="Recording type").grid(row=4, column=0, sticky="w")
        self.phase_box = ttk.Combobox(body, state="readonly", textvariable=self.phase,
                                     values=("calibration", "evaluation"))
        self.phase_box.grid(row=4, column=1, sticky="ew", pady=4)
        self.phase_box.bind("<<ComboboxSelected>>", self.update_poses)
        self.pose_selection = tk.StringVar()
        ttk.Label(body, text="FF pose / score rho").grid(row=5, column=0, sticky="w")
        self.pose_box = ttk.Combobox(body, state="readonly", textvariable=self.pose_selection, width=40)
        self.pose_box.grid(row=5, column=1, sticky="ew", pady=4)
        self.pose_box.bind("<<ComboboxSelected>>", self.choose_pose)
        self.pose_choices = {}
        self.rho, self.target = tk.StringVar(), tk.StringVar()
        self.inputs = []
        for index, (label, value) in enumerate((("Selected rho", self.rho),
                                               ("Target ADC (optional)", self.target)), 6):
            ttk.Label(body, text=label).grid(row=index, column=0, sticky="w")
            entry = ttk.Entry(body, textvariable=value)
            entry.grid(row=index, column=1, sticky="ew", pady=4)
            self.inputs.append(entry)
        self.inputs[0].configure(state="readonly")
        controls = ttk.Frame(body)
        controls.grid(row=8, column=0, columnspan=2, sticky="ew", pady=12)
        self.start_button = ttk.Button(controls, text="1. Start trial", command=lambda: self.action(self.start))
        self.start_button.pack(side="left", padx=(0, 8))
        self.measure_button = ttk.Button(controls, text="2. Mark measurement", command=lambda: self.action(recorder.mark))
        self.measure_button.pack(side="left")
        self.contact = tk.StringVar(value="yes")
        ttk.Label(body, text="Contact maintained?").grid(row=9, column=0, sticky="w")
        ttk.Combobox(body, state="readonly", textvariable=self.contact,
                     values=("yes", "no", "unknown")).grid(row=9, column=1, sticky="ew")
        self.note = tk.StringVar()
        ttk.Label(body, text="Note / invalidation reason").grid(row=10, column=0, sticky="w")
        ttk.Entry(body, textvariable=self.note).grid(row=10, column=1, sticky="ew", pady=8)
        endings = ttk.Frame(body)
        endings.grid(row=11, column=0, columnspan=2, sticky="w")
        self.end_button = ttk.Button(endings, text="3. End & save trial", command=lambda: self.action(self.finish))
        self.end_button.pack(side="left", padx=(0, 8))
        self.invalid_button = ttk.Button(endings, text="Invalidate trial", command=lambda: self.action(self.invalidate))
        self.invalid_button.pack(side="left", padx=(0, 8))
        self.status = tk.StringVar()
        ttk.Label(body, textvariable=self.status, wraplength=590, justify="left").grid(
            row=12, column=0, columnspan=2, sticky="w", pady=12)
        self.feedback = tk.StringVar(value="Ready. Start a trial before marking a measurement.")
        ttk.Label(body, textvariable=self.feedback, wraplength=590).grid(row=13, column=0, columnspan=2, sticky="w")
        self.output = tk.StringVar()
        ttk.Label(body, textvariable=self.output, wraplength=590).grid(
            row=14, column=0, columnspan=2, sticky="w", pady=12)
        ttk.Label(body, text="Markers use your click time. Robot motion and completion are not detected.",
                  wraplength=590).grid(row=15, column=0, columnspan=2, sticky="w")
        ttk.Button(body, text="Stop recording & close", command=self.close).grid(row=16, column=0, columnspan=2, pady=12)
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.select()
        self.refresh()

    def action(self, operation):
        try:
            with self.recorder.lock:
                operation()
        except (ValueError, OSError) as error:
            self.messagebox.showerror("Recorder", str(error), parent=self.root)

    def select(self, _event=None):
        with self.recorder.lock:
            self.recorder.select_trajectory(self.selection.get())
        row = self.choices[self.selection.get()]
        self.phase.set(row.get("default_phase", "calibration"))
        self.details.set(f"Tool: {row['tool']}    Method: {row['method']}")
        self.output.set("FF results: " + str(self.recorder.output_folder.resolve()))
        self.update_poses()

    def update_poses(self, _event=None):
        row = self.choices[self.selection.get()]
        stage = "evaluation" if self.phase.get() == "evaluation" else "calibration"
        options = row.get("poses", {}).get(stage, [])
        self.pose_choices = {f"Pose {pose['pose_index']:02d} | rho = {pose['rho']:.9g}": pose
                             for pose in options}
        self.pose_box.configure(values=list(self.pose_choices))
        self.pose_selection.set(next(iter(self.pose_choices), "No exported poses for this selection"))
        self.target.set("")
        self.choose_pose()

    def choose_pose(self, _event=None):
        pose = self.pose_choices.get(self.pose_selection.get())
        self.rho.set(repr(pose["rho"]) if pose else "")
        self.target.set(str(pose["target_adc"]) if pose and "target_adc" in pose else "")

    def selected_pose(self):
        row = self.choices[self.selection.get()]
        pose = self.pose_choices.get(self.pose_selection.get())
        if "poses" in row and pose is None:
            raise ValueError("No poses exported for this stage. Select calibration or provide an evaluation export.")
        return pose

    def start(self):
        row = self.choices[self.selection.get()]
        pose = self.selected_pose()
        self.recorder.metadata.update(tool=row["tool"], phase=self.phase.get())
        trial_id = self.recorder.start(row["method"], self.rho.get(), self.target.get().strip() or None, pose=pose)
        for box in (self.trajectory_box, self.phase_box, self.pose_box):
            box.configure(state="disabled")
        for entry in self.inputs:
            entry.configure(state="disabled")
        self.start_button.configure(state="disabled")
        self.contact.set("yes")
        self.note.set("")
        self.feedback.set(f"{trial_id} started. Run the robot, wait for a steady hold, then mark measurement.")

    def finish(self):
        row = self.recorder.finish(self.contact.get(), self.note.get())
        self.feedback.set(f"Saved {row['id']}: {row['status']}; measured ADC = {row['achieved_y']}")

    def invalidate(self):
        if not self.note.get().strip():
            raise ValueError("Enter an invalidation reason in the note field")
        self.recorder.finish(note=self.note.get(), forced_status="invalid")
        self.feedback.set("Unmeasurable trial saved; sensor acquisition continues.")

    def refresh(self):
        with self.recorder.lock:
            r = self.recorder
            active = r.active
            age = None if r.last_valid_s is None else time.monotonic() - r.origin - r.last_valid_s
            health = r.error or ("waiting for readings" if age is None else
                                f"last valid reading {age:.2f} s ago")
            text = f"ADC: {r.last_adc} | Valid samples: {r.valid}\nSensor: {health}"
            if active:
                text += f"\n{active['id']} — {active['status']} | measurement: {active['achieved_adc']} ADC"
                if active["status"] in ("measured", "insufficient_samples"):
                    text += f" ({active['sample_count']} samples)"
            self.status.set(text)
            for box in (self.trajectory_box, self.phase_box, self.pose_box):
                box.configure(state="disabled" if active else "readonly")
            self.inputs[0].configure(state="disabled" if active else "readonly")
            preset_target = self.pose_choices.get(self.pose_selection.get(), {}).get("target_adc")
            self.inputs[1].configure(state="disabled" if active else "readonly" if preset_target is not None else "normal")
            missing_pose = "poses" in self.choices[self.selection.get()] and not self.pose_choices
            self.start_button.configure(state="disabled" if active or r.error or missing_pose else "normal")
            self.measure_button.configure(state="normal" if active and active["status"] == "recording" else "disabled")
            self.end_button.configure(state="normal" if active and active["status"] in
                                      ("measured", "insufficient_samples") else "disabled")
            self.invalid_button.configure(state="normal" if active else "disabled")
        self.root.after(100, self.refresh)

    def close(self):
        self.stop.set()
        self.worker.join()
        with self.recorder.lock:
            self.recorder.close()
        self.root.destroy()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sensor = parser.add_mutually_exclusive_group(required=True)
    sensor.add_argument("--demo", action="store_true", help="Simulated ADC, no serial dependency")
    sensor.add_argument("--port", help="Arduino serial device")
    parser.add_argument("--baudrate", type=int, default=115200)
    parser.add_argument("--column", type=int)
    parser.add_argument("--trajectories", type=Path, default=Path(__file__).with_name("trajectories.json"))
    parser.add_argument("--output", type=Path, help="Results root; existing trajectory datasets are continued")
    args = parser.parse_args()
    if args.baudrate < 1:
        parser.error("Baudrate must be positive")
    try:
        choices = load_choices(args.trajectories)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    try:
        import tkinter as tk
    except ImportError:
        parser.error("Tk is required for the window. On Ubuntu: sudo apt install python3-tk")
    try:
        root = tk.Tk()
    except tk.TclError as error:
        parser.error(f"Cannot open recorder window: {error}. Run on your desktop with a display.")
    root.withdraw()
    device = recorder = None
    worker = None
    stop = threading.Event()
    try:
        if not args.demo:
            try:
                import serial
            except ImportError:
                parser.error("Install requirements.txt in this folder first (pyserial)")
            device = serial.Serial(args.port, args.baudrate, timeout=0.04, exclusive=True)
            time.sleep(2)
            device.reset_input_buffer()
        folder = args.output or Path(__file__).with_name("results_demo" if args.demo else "results")
        recorder = Recorder(folder, dict(tool="selected_per_trial", phase="calibration",
            sensor="demo" if args.demo else "serial", port=args.port, baudrate=args.baudrate,
            column=args.column, trajectory_choices=choices), notify=lambda message: None)
        worker = threading.Thread(target=acquire, args=(recorder, stop, device, args.column), daemon=True)
        Window(root, recorder, choices, stop, worker)
        worker.start()
        root.deiconify()
        root.mainloop()
    except (OSError, RuntimeError) as error:
        from tkinter import messagebox
        messagebox.showerror("Recorder", str(error), parent=root)
    finally:
        stop.set()
        if worker and worker.ident is not None:
            worker.join()
        if recorder:
            recorder.close()
        if device:
            device.close()
        try:
            root.destroy()
        except tk.TclError:
            pass


if __name__ == "__main__":
    main()
