# Tool data recorder

Select a trajectory and FF pose, then record the tool's terminal ADC using manual
markers. No ROS or robot-control connection is used.

From this folder:

```bash
python3 gui.py --demo
```

For an Arduino:

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python gui.py --port /dev/tds_arduino
```

Replace the serial device as needed. Defaults: 115200 baud, one numeric reading
per line. Use `--column -1` for the last field of a CSV serial stream. The GUI
requires Tk (`sudo apt install python3-tk` on Ubuntu if missing).

Select trajectory, recording type and pose. Rho fills from the bundled
REAL_ROBOT_FF export. Reset the hand and tool, click **Start trial**, execute the
pose separately, then click **Mark measurement** during the steady hold. Keep
it steady for 0.5 seconds. Select the contact assessment and **End & save trial**.
Invalidate with a reason if the trial cannot be measured.

## Output

Only the FF-format dataset is saved, under the selected trajectory's name:

```text
results/<trajectory>/
  session.json
  calibration/
    measurements.csv
    inverse.json
    trials/<trial_id>/result.json
  evaluation/
    trials.csv
    summary.json
    trials/<trial_id>/result.json
```

`calibration/measurements.csv` has exactly `rho,adc`. Unmeasured or unsupported
scores have a blank ADC. Load it into the FF HTML ADC calibration panel, with
the same tool/method/posture condition used for measurement.

`evaluation/trials.csv` uses the same column names and order as
`REAL_ROBOT_FF/protocol.py`'s output: `target_y`, `achieved_y`, `support`, etc.
Both calibration and evaluation records appear there, as in the reference.
`unit` is `adc_counts`; values are never mislabeled as radians or millimetres.
The summary includes planned/completed/supported/unmeasurable counts, per-target
means and sample standard deviations, and nMAE. The inverse file fits either
increasing or decreasing ADC responses using the HTML report's isotonic method.

Select the **trajectory folder** in the FF HTML **saved-results** panel to plot
it. Each folder contains a single tool and method. The acquisition remains
manual: controller state, command issuance, effort and ROS timing are unknown,
so their fields are blank/null. The recorder cannot verify the prescribed
6.5–7.0-second window relative to robot motion. `completed` denotes an accepted
manual measurement, not verified controller completion.

The same trajectory folder is continued after restarting. Saved trials remain
until you delete them; retakes get new IDs. CSVs contain only trials you actually
saved, with no pre-created placeholder rows. Planned counts are calculated in
the summary; evaluation poses are planned for three repeats each.
Trial result JSON files also preserve the measurement sample count.
No custom history CSVs, event logs, raw telemetry files or timestamped session
folders are generated. Demo runs go to `results_demo/` to keep them separate
from hardware. `--output PATH` chooses another persistent results root.

## Pose choices and evaluation

`trajectories.json` supplies the dropdown. Its `pose_file` paths point to
bundled copies under `ff_poses/`; the source folder is never queried at runtime.
The six calibration presets contain ten poses each. Three evaluation presets
are also included from your downloaded JSON files: **push_local_evaluation**,
**scissors_local_evaluation**, and **spray_local_evaluation**. Each contains nine
Local PLS evaluation scores, unchanged from the JSON. Selecting one switches
the recording type to evaluation. Scissors lists the smallest rho first, while
preserving the original JSON pose numbers so saved records keep their identity.
Selecting the other presets follows their source order. Select the pose and record while you execute
your existing trajectory. No fitting or target ADC is required. The saved
evaluation row contains the selected rho and measured ADC; target/error fields
remain blank when no target is supplied.

To add other evaluation poses
without losing the calibration list, copy the FF evaluation export here and add
`evaluation_pose_file` to the same preset. For example:

```json
{
  "name": "push_local_calibration",
  "tool": "push_lite_3",
  "method": "local_pls_qp",
  "pose_file": "ff_poses/push_lite_3/ff_ros_poses_zero_margin_reference_j2_20261210T034609303Z_603854c.json",
  "evaluation_pose_file": "my_evaluation_export.json",
  "target_range": [100, 900]
}
```

`target_range` is the actual prescribed ADC range, not an example range to copy.
The target ADC field is optional; the standard FF pose export contains rho but
does not include its target ADC. If you want error metrics, supply the actual
prescribed targets. If a pose explicitly
contains `target_adc`, it fills automatically. A score remains associated with
one target across its three repeats. Without an explicit range, the range is
available once every planned evaluation pose has a known target. If the range
is unknown or has zero width, nMAE is null rather than guessed.

Changed calibration exports or a different tool/method cannot be mixed into an
existing dataset. Additional evaluation exports can be added later. Only one
recorder may update a trajectory at a time.

## Deleting data

Delete a trial's `calibration/trials/<id>/` or `evaluation/trials/<id>/` folder
to remove that measurement. On the next save, close or restart, it is removed
from the CSV, calibration fit and summary. Deleting rows from `evaluation/trials.csv`
also removes their corresponding result files. Deleting that entire CSV clears
all saved trials for this trajectory. Nothing is recovered from cached summaries.

Delete the whole `results/<trajectory>/` folder to clear the dataset. An open
recorder will not recreate it from memory on save or close. Starting a new trial
explicitly creates a fresh dataset. These deletion rules apply to `results_demo/`
too. Restart older recorder processes after updating to use these rules.

## Tests

```bash
python3 -m unittest discover -s . -p 'test_*.py' -v
```
