"""The CSV and JSON formats consumed by REAL_ROBOT_FF's results viewer."""

import csv
from datetime import datetime, timezone
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import re
from statistics import mean, stdev


# Same names and order as REAL_ROBOT_FF/protocol.py:summarize.
FIELDS = ("id", "phase", "method", "level", "repeat", "status", "preflight_failures", "issued", "rho", "target_y", "unit",
          "achieved_y", "support", "support_note", "inverse_clipped", "software_limited_joints", "abs_error_y",
          "failure_kind", "last_invalid_serial_status", "effort_joint", "effort_value", "effort_limit",
          "action_error_code", "attempt", "reason", "original_status", "unmeasurable_note",
          "unmeasurable_calibration_ids", "calibration_gap_confirmed", "calibration_gap_check_note")
CAL_FIELDS = ("id", "method", "rho", "achieved_y", "support", "status", "failure_kind", "reason", "unmeasurable_note",
              "effort_joint", "effort_value", "effort_limit")


def utc_now():
    return datetime.now(timezone.utc).isoformat()


def safe_name(name):
    if re.fullmatch(r"[A-Za-z0-9_-]{1,100}", name):
        return name
    return (re.sub(r"[^A-Za-z0-9_-]+", "_", name)[:80] or "trajectory") + "_" + hashlib.sha256(name.encode()).hexdigest()[:12]


def write_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    temporary.replace(path)


def write_csv(path, fields, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + ".tmp")
    with temporary.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)
    temporary.replace(path)


def number(value):
    if value is None or value == "":
        return None
    value = float(value)
    return value if math.isfinite(value) else None


def fit(rows):
    points = sorted((r for r in rows if r["status"] == "completed" and r["support"] == "yes"
                     and r["rho"] is not None and r["achieved_y"] is not None), key=lambda r: r["rho"])
    model = dict(calibration_ids=[r["id"] for r in points], raw_rho=[r["rho"] for r in points],
                 raw_y=[r["achieved_y"] for r in points])
    if len(set(model["raw_rho"])) < 3:
        return dict(model, status="unavailable", reason="Need at least three distinct measured scores")

    def monotone(direction):
        blocks = []
        for index, point in enumerate(points):
            blocks.append([index, 1, point["rho"], point["achieved_y"]])
            while len(blocks) > 1:
                previous, current = blocks[-2:]
                same_input = points[current[0]-1]["rho"] == points[current[0]]["rho"]
                if not same_input and direction * (current[3]/current[1] - previous[3]/previous[1]) > 0:
                    break
                blocks.pop()
                previous[1] += current[1]
                previous[2] += current[2]
                previous[3] += current[3]
        fitted, knots, error = [], [], 0.0
        for start, count, scores, outputs in blocks:
            output = outputs/count
            fitted.extend([output]*count)
            knots.append((output, scores/count))
            error += sum((p["achieved_y"]-output)**2 for p in points[start:start+count])
        return error, fitted, knots

    increasing, decreasing = monotone(1), monotone(-1)
    tolerance = 2.220446049250313e-16 * max(increasing[0], decreasing[0]) * len(points)
    if abs(increasing[0]-decreasing[0]) <= tolerance:
        return dict(model, status="unavailable", reason="No identifiable monotonic direction")
    direction = 1 if increasing[0] < decreasing[0] else -1
    _, fitted, knots = increasing if direction == 1 else decreasing
    knots = sorted(knots)
    return dict(model, status="available", direction=direction, fitted_y=fitted,
                map_y=[p[0] for p in knots], map_rho=[p[1] for p in knots],
                inverse_domain_y=[knots[0][0], knots[-1][0]])


class FFStore:
    def __init__(self, root, trajectory, metadata, definition):
        self.folder = root / safe_name(trajectory)
        self.folder.mkdir(parents=True, exist_ok=True)
        self.definition = definition
        self.path = self.folder / "session.json"
        try:
            self.guard = self.path.open("x+", encoding="utf-8")
        except FileExistsError:
            self.guard = self.path.open("r+", encoding="utf-8")
        try:
            fcntl.flock(self.guard, fcntl.LOCK_EX | fcntl.LOCK_NB)
            self.guard.seek(0)
            text = self.guard.read()
            mode = "mock" if metadata.get("sensor") == "demo" else "hardware"
            expected = dict(task=metadata["tool"], unit="adc_counts", mode=mode,
                            methods=[definition["method"]])
            source_hashes = sorted({p["poses_sha256"] for poses in definition.get("poses", {}).values() for p in poses})
            if text:
                self.session = json.loads(text)
                if any(self.session.get(key) != value for key, value in expected.items()):
                    raise ValueError("Existing trajectory has a different tool/method/sensor mode; choose another output folder")
                if not set(self.session.get("sha256", {}).get("pose_exports", [])).issubset(source_hashes):
                    raise ValueError("Pose exports changed; use a new trajectory label/output folder")
                self.session["sha256"]["pose_exports"] = source_hashes
                self.guard.seek(0)
                self.guard.write(json.dumps(self.session, indent=2) + "\n")
                self.guard.truncate()
                self.guard.flush()
            else:
                self.session = dict(protocol="manual_tool_adc_ff_v1", created_utc=utc_now(),
                                    phase_directories=True, sha256={"pose_exports": source_hashes}, **expected)
                self.guard.write(json.dumps(self.session, indent=2) + "\n")
                self.guard.flush()
            self.rows = self.read_rows()
            self.publish()
        except BaseException:
            self.guard.close()
            raise

    def read_rows(self):
        path = self.folder / "evaluation/trials.csv"
        rows = []
        if path.exists():
            with path.open(newline="", encoding="utf-8") as handle:
                reader = csv.DictReader(handle)
                if tuple(reader.fieldnames or ()) != FIELDS:
                    raise ValueError(f"Incompatible FF trials header: {path}")
                rows = list(reader)
        # A measurement exists only while BOTH its result and CSV row exist.
        # Never recover a user-deleted measurement from a cached report.
        rows = [row for row in rows if row["phase"] in ("calibration", "evaluation")
                and re.fullmatch(r"(?:cal|eval)-\d+", row["id"] or "")
                and (self.folder / row["phase"] / "trials" / row["id"] / "result.json").is_file()]
        keep = {(row["phase"], row["id"]) for row in rows}
        for phase in ("calibration", "evaluation"):
            for result in (self.folder / phase / "trials").glob("*/result.json"):
                if (phase, result.parent.name) not in keep:
                    result.unlink()
                    if not any(result.parent.iterdir()):
                        result.parent.rmdir()
        numeric = ("level", "repeat", "rho", "target_y", "achieved_y", "abs_error_y", "effort_value", "effort_limit")
        for row in rows:
            for key in numeric:
                row[key] = number(row[key])
            for key in ("level", "repeat"):
                if row[key] is not None:
                    row[key] = int(row[key])
            for key in set(FIELDS) - set(numeric):
                if row[key] == "":
                    row[key] = None
        return rows

    def new_row(self, phase, method, level, rho, repeat=1, target=None):
        row = dict.fromkeys(FIELDS)
        prefix = "cal" if phase == "calibration" else "eval"
        index = 1 + max((int(r["id"].split("-")[-1]) for r in self.rows if r["phase"] == phase), default=0)
        row.update(id=f"{prefix}-{index:04d}", phase=phase, method=method, level=level,
                   rho=rho, repeat=repeat, target_y=target, unit="adc_counts", status="pending", support="unknown")
        return row

    def present(self):
        try:
            return self.path.stat().st_ino == os.fstat(self.guard.fileno()).st_ino
        except (OSError, ValueError):
            return False

    def planned_rows(self, phase, recorded):
        """Count missing planned trials without writing fake measurement rows."""
        planned = list(recorded)
        for pose in self.definition.get("poses", {}).get(phase, []):
            matching = [r for r in recorded if r["level"] == pose["pose_index"]-1]
            target = next((r["target_y"] for r in matching if r["target_y"] is not None), pose.get("target_adc"))
            for repeat in range(1, 4 if phase == "evaluation" else 2):
                if not any(r["repeat"] == repeat for r in matching):
                    planned.append(dict(phase=phase, level=pose["pose_index"]-1, rho=pose["rho"],
                                        repeat=repeat, target_y=target, status="pending", support="unknown"))
        return planned

    def start(self, phase, method, rho, target, pose):
        if not self.present():
            raise ValueError("Dataset was deleted; start a new recording")
        self.rows = self.read_rows()
        self.publish()
        if phase == "evaluation" and target is not None and self.definition.get("target_range"):
            lo, hi = self.definition["target_range"]
            if not lo <= target <= hi:
                raise ValueError("Target ADC is outside the configured target_range")
        level = pose["pose_index"]-1 if pose else None
        matching = [r for r in self.rows if r["phase"] == phase and r["method"] == method
                    and (r["level"] == level if level is not None else r["rho"] == rho)]
        if phase == "evaluation":
            previous = {r["target_y"] for r in matching if r["target_y"] is not None}
            if target is not None and previous and previous != {target}:
                raise ValueError("This evaluation pose already has a different target ADC")
        row = self.new_row(phase, method, level, rho,
                           max((r["repeat"] for r in matching), default=0)+1, target)
        row.update(status="unfinished", rho=rho, target_y=target)
        return row

    def finish(self, row, raw_status, achieved, support, note, sample_count=0):
        if not self.present():
            raise ValueError("Dataset was deleted; the current trial was discarded")
        self.rows = self.read_rows()
        matching = [r for r in self.rows if r["phase"] == row["phase"] and r["method"] == row["method"]
                    and (r["level"] == row["level"] if row["level"] is not None else r["rho"] == row["rho"])]
        fresh = self.new_row(row["phase"], row["method"], row["level"], row["rho"],
                             max((r["repeat"] for r in matching), default=0)+1, row["target_y"])
        row.update(id=fresh["id"], repeat=fresh["repeat"])
        statuses = {"completed": "completed", "invalid": "unmeasurable",
                    "insufficient_samples": "unmeasurable", "sensor_error": "unmeasurable",
                    "interrupted": "interrupted"}
        status = statuses[raw_status]
        row.update(status=status, achieved_y=achieved if status == "completed" else None,
                   support=support, support_note=note or None,
                   failure_kind=raw_status if status != "completed" else None,
                   reason=note or (raw_status if status != "completed" else None),
                   unmeasurable_note=note or raw_status if status == "unmeasurable" else None)
        row["abs_error_y"] = abs(achieved-row["target_y"]) if status == "completed" and row["target_y"] is not None else None
        write_json(self.folder / row["phase"] / "trials" / row["id"] / "result.json",
                   dict(row, window_samples=sample_count, completed_utc=utc_now()))
        self.rows.append(row)
        self.publish()

    def publish(self):
        if not self.present():
            return
        calibration = [r for r in self.rows if r["phase"] == "calibration"]
        evaluation = [r for r in self.rows if r["phase"] == "evaluation"]
        calibration_plan = self.planned_rows("calibration", calibration)
        evaluation_plan = self.planned_rows("evaluation", evaluation)
        target_range = self.definition.get("target_range")
        if target_range is None and evaluation_plan and all(r["target_y"] is not None for r in evaluation_plan):
            targets = [r["target_y"] for r in evaluation_plan]
            if min(targets) < max(targets):
                target_range = [min(targets), max(targets)]
        width = target_range[1]-target_range[0] if target_range else None
        for row in self.rows:
            row["abs_error_y"] = (abs(row["achieved_y"]-row["target_y"])
                                  if row["status"] == "completed" and row["target_y"] is not None else None)
        model = fit(calibration) if calibration else dict(status="unavailable", reason="No calibration measurements",
                                                       calibration_ids=[], raw_rho=[], raw_y=[])
        method = self.definition["method"]
        report = [{k: r.get(k) for k in CAL_FIELDS} for r in calibration]
        inverse = dict(created_utc=utc_now(), session_created_utc=self.session["created_utc"],
                       task=self.session["task"], unit="adc_counts", target_range=target_range,
                       paths_sha256=None, mode=self.session["mode"], models={method: model},
                       calibration_trials=report, calibration_results_sha256={}, calibration_notes_sha256={})
        write_json(self.folder / "calibration/inverse.json", inverse)
        write_csv(self.folder / "calibration/measurements.csv", ("rho", "adc"),
                  (dict(rho=r["rho"], adc=r["achieved_y"] if r["status"] == "completed"
                        and r["support"] == "yes" else None) for r in calibration))

        def nmae(rows):
            errors = [r["abs_error_y"] for r in rows if r["abs_error_y"] is not None]
            return 100*mean(errors)/width if errors and width else None

        done = [r for r in evaluation if r["status"] == "completed"]
        held = [r for r in done if r["support"] == "yes"]
        targets = []
        for target in sorted({r["target_y"] for r in evaluation if r["target_y"] is not None}):
            rows = [r for r in evaluation_plan if r["target_y"] == target]
            completed = [r for r in rows if r["status"] == "completed"]
            values = [r["achieved_y"] for r in completed]
            targets.append(dict(target_y=target, planned=len(rows), completed=len(completed),
                unmeasurable=sum(r["status"] == "unmeasurable" for r in rows),
                supported=sum(r["support"] == "yes" for r in completed),
                achieved_mean_y=mean(values) if values else None,
                achieved_sd_y=stdev(values) if len(values)>1 else None, nmae_percent=nmae(completed)))
        reached = (max(0, min(target_range[1], max(r["achieved_y"] for r in held))-
                       max(target_range[0], min(r["achieved_y"] for r in held))) if held and target_range else None)
        metrics = dict(planned=len(evaluation_plan), issued=None, issuance_unknown=len(evaluation),
            preflight_failures=None, states={s:sum(r["status"]==s for r in evaluation_plan) for s in sorted({r["status"] for r in evaluation_plan})},
            completed=len(done), supported=len(held), unmeasurable=sum(r["status"]=="unmeasurable" for r in evaluation),
            support_unknown=sum(r["support"]=="unknown" for r in done), endpoint_clipped=None, software_limited=None,
            nmae_percent=nmae(done), supported_nmae_percent=nmae(held), supported_reached_width_y=reached,
            supported_coverage_percent=100*reached/width if reached is not None else None, by_target=targets,
            calibration_counts=dict(planned=len(calibration_plan), preflight_failures=None,
                completed=sum(r["status"]=="completed" for r in calibration),
                unmeasurable=sum(r["status"]=="unmeasurable" for r in calibration),
                supported=sum(r["status"]=="completed" and r["support"]=="yes" for r in calibration)), calibration=model)
        summary = dict(mode=self.session["mode"], session_created_utc=self.session["created_utc"],
                       task=self.session["task"], unit="adc_counts", target_range=target_range,
                       methods={method: metrics}, calibration_trials=report, in_domain_paired_supported=None)
        write_csv(self.folder / "evaluation/trials.csv", FIELDS, self.rows)
        write_json(self.folder / "evaluation/summary.json", summary)

    def close(self):
        try:
            if self.present():
                self.rows = self.read_rows()
                self.publish()
        finally:
            self.guard.close()
