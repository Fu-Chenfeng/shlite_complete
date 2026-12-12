import csv
import json
import shutil
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

from ff_output import FIELDS, fit
from gui import Window, load_choices
from record import Recorder, acquire, parse_adc


class RecorderTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name) / 'results'
        self.choices = load_choices(Path(__file__).with_name('trajectories.json'))
        self.definition = next(r for r in self.choices if r['name'] == 'push_local_calibration')
        self.metadata = dict(tool='push_lite_3', phase='calibration', sensor='demo',
                             trajectory_choices=self.choices)
        self.r = Recorder(self.root, self.metadata, notify=lambda message: None)
        self.addCleanup(self.r.close)
        self.r.select_trajectory('push_local_calibration')

    @property
    def folder(self):
        return self.root / 'push_local_calibration'

    def rows(self):
        with (self.folder / 'evaluation/trials.csv').open(newline='') as handle:
            return list(csv.DictReader(handle))

    def start(self, index=0):
        pose = self.definition['poses']['calibration'][index]
        return self.r.start('local_pls_qp', pose['rho'], pose=pose)

    def measure(self, values=(100, 101, 900, 102, 103)):
        now = self.r.origin + 10
        self.r.mark(now)
        self.r.ingest('before', 9999, now - .01)
        for index, value in enumerate(values):
            self.r.ingest(str(value), value, now + index*.05)
        self.r.ingest('invalid', None, now + .3)
        self.r.ingest('boundary', 9999, now + .5)

    def test_required_structure_schema_and_terminal_median(self):
        trial_id = self.start()
        self.measure()
        result = self.r.finish('yes')
        self.assertEqual(result['achieved_y'], 102)
        self.assertEqual(result['unit'], 'adc_counts')
        self.assertIsNone(result['issued'])
        self.assertEqual(len(self.rows()), 1)
        self.assertEqual(self.rows()[0]['status'], 'completed')
        self.assertEqual(tuple(self.rows()[0]), FIELDS)
        expected = {'session.json', 'calibration/measurements.csv', 'calibration/inverse.json',
                    'evaluation/trials.csv', 'evaluation/summary.json',
                    f'calibration/trials/{trial_id}/result.json'}
        self.assertEqual({p.relative_to(self.folder).as_posix() for p in self.folder.rglob('*') if p.is_file()}, expected)
        self.assertFalse((self.root / 'by_trajectory').exists())
        sample = json.loads((self.folder / f'calibration/trials/{trial_id}/result.json').read_text())
        self.assertEqual(sample['window_samples'], 5)
        with (self.folder / 'calibration/measurements.csv').open(newline='') as handle:
            measurements = list(csv.DictReader(handle))
        self.assertEqual(measurements[0]['adc'], '102')
        self.assertEqual(len(measurements), 1)

    def test_restart_preserves_measurements_and_retakes(self):
        self.start()
        self.measure()
        self.r.finish('yes')
        created = json.loads((self.folder / 'session.json').read_text())['created_utc']
        self.r.close()
        self.r = Recorder(self.root, self.metadata, notify=lambda message: None)
        self.addCleanup(self.r.close)
        self.r.select_trajectory('push_local_calibration')
        self.start()
        self.measure((200, 201, 202, 203, 204))
        result = self.r.finish('yes')
        self.assertEqual(result['repeat'], 2)
        rows = [r for r in self.rows() if r['status'] == 'completed']
        self.assertEqual([float(r['achieved_y']) for r in rows], [102, 202])
        self.assertEqual(len({r['id'] for r in rows}), 2)
        self.assertEqual(json.loads((self.folder / 'session.json').read_text())['created_utc'], created)

    def test_failed_and_unsupported_measurements(self):
        self.start()
        self.measure((1, 2))
        result = self.r.finish('yes')
        self.assertEqual(result['status'], 'unmeasurable')
        self.assertIsNone(result['achieved_y'])
        self.start(1)
        self.measure()
        self.r.finish('no')
        with (self.folder / 'calibration/measurements.csv').open(newline='') as handle:
            self.assertTrue(all(not row['adc'] for row in csv.DictReader(handle)))
        self.start(2)
        self.r.sensor_failed(OSError('unplugged'))
        self.assertEqual(self.rows()[2]['failure_kind'], 'sensor_error')
        with self.assertRaises(ValueError):
            self.start(3)

    def test_interrupted_trial_is_saved(self):
        self.start()
        self.r.close()
        row = self.rows()[0]
        self.assertEqual(row['status'], 'interrupted')
        self.assertEqual(row['achieved_y'], '')

    def test_state_and_pose_validation(self):
        with self.assertRaises(ValueError):
            self.r.mark()
        with self.assertRaises(ValueError):
            self.r.start('local_pls_qp', 'nan')
        self.start()
        with self.assertRaises(ValueError):
            self.r.select_trajectory('other')
        with self.assertRaises(ValueError):
            self.r.finish()
        self.r.mark()
        with self.assertRaises(ValueError):
            self.r.mark()

    def test_evaluation_three_repeat_plan_and_nmae(self):
        self.definition['target_range'] = [100, 200]
        self.definition['poses']['evaluation'] = [
            dict(self.definition['poses']['calibration'][i], pose_stage='evaluation', target_adc=target)
            for i, target in enumerate((100, 200))]
        self.metadata['phase'] = 'evaluation'
        for i in range(2):
            pose = self.definition['poses']['evaluation'][i]
            self.r.start('local_pls_qp', pose['rho'], pose['target_adc'], pose=pose)
            self.measure(tuple(pose['target_adc'] + d for d in (8, 9, 10, 11, 12)))
            self.r.finish('yes')
        summary = json.loads((self.folder / 'evaluation/summary.json').read_text())
        metrics = summary['methods']['local_pls_qp']
        self.assertEqual(metrics['planned'], 6)
        self.assertEqual(metrics['completed'], 2)
        self.assertEqual(metrics['supported'], 2)
        self.assertAlmostEqual(metrics['nmae_percent'], 10)
        self.assertEqual([r['planned'] for r in metrics['by_target']], [3, 3])
        rows = [r for r in self.rows() if r['phase'] == 'evaluation' and r['status'] == 'completed']
        self.assertEqual([r['abs_error_y'] for r in rows], ['10.0', '10.0'])
        result = json.loads((self.folder / 'evaluation/trials/eval-0001/result.json').read_text())
        self.assertEqual(result['abs_error_y'], 10)

    def test_unknown_target_range_does_not_invent_nmae(self):
        self.metadata['phase'] = 'evaluation'
        self.r.start('local_pls_qp', .5, 100)
        self.measure()
        self.r.finish('yes')
        summary = json.loads((self.folder / 'evaluation/summary.json').read_text())
        self.assertIsNone(summary['target_range'])
        self.assertIsNone(summary['methods']['local_pls_qp']['nmae_percent'])

    def test_isotonic_fits_both_directions_and_repeated_scores(self):
        for direction in (1, -1):
            rows = [dict(id=str(i), rho=rho, achieved_y=direction*y, status='completed', support='yes')
                    for i, (rho, y) in enumerate(((0, 1), (0, 3), (1, 4), (2, 6)))]
            model = fit(rows)
            self.assertEqual(model['status'], 'available')
            self.assertEqual(model['direction'], direction)
            self.assertEqual(model['map_y'], sorted(model['map_y']))
        rows = [dict(id=str(i), rho=i, achieved_y=5, status='completed', support='yes') for i in range(3)]
        self.assertEqual(fit(rows)['status'], 'unavailable')

    def test_demo_background_acquisition_finishes_without_input(self):
        stop = threading.Event()
        worker = threading.Thread(target=acquire, args=(self.r, stop))
        worker.start()
        try:
            with self.r.lock:
                self.start()
                self.r.mark()
            deadline = time.monotonic() + 3
            while time.monotonic() < deadline:
                with self.r.lock:
                    if self.r.active['status'] == 'measured':
                        break
                stop.wait(.02)
            with self.r.lock:
                self.assertGreaterEqual(self.r.active['sample_count'], 5)
                result = self.r.finish('yes')
            self.assertEqual(result['status'], 'completed')
        finally:
            stop.set()
            worker.join()

    def test_serial_partial_invalid_frames(self):
        stop = threading.Event()
        class Device:
            chunks = iter((b'discard\n', b'12', b'3\n', b'NaN\n', b'x'*512, b'more', b'\n', b'42\n'))
            def read_until(self, *args, **kwargs):
                try:
                    return next(self.chunks)
                except StopIteration:
                    stop.set()
                    return b''
        acquire(self.r, stop, Device())
        self.assertEqual(self.r.valid, 2)
        self.assertEqual(self.r.last_adc, 42)
        self.assertEqual(self.r.total, 4)

    def test_lock_and_sensor_mode_separation(self):
        self.start()
        other = Recorder(self.root, self.metadata)
        self.addCleanup(other.close)
        other.select_trajectory('push_local_calibration')
        with self.assertRaises(BlockingIOError):
            other.start('local_pls_qp', .5)
        self.r.close()
        other.metadata = dict(self.metadata, sensor='serial')
        with self.assertRaises(ValueError):
            other.start('local_pls_qp', .5)

    def test_dropdown_has_all_scores_and_no_evaluation_fallback(self):
        self.assertEqual(sum(len(r['poses']['calibration']) for r in self.choices), 60)
        self.assertEqual(self.definition['poses']['calibration'][0]['rho'], -.6987910612038944)
        class Variable:
            def __init__(self, value=''):
                self.value = value
            def get(self):
                return self.value
            def set(self, value):
                self.value = value
        class Box:
            def configure(self, **kwargs):
                pass
        window = Window.__new__(Window)
        window.recorder = self.r
        window.choices = {r['name']: r for r in self.choices}
        window.selection = Variable('push_local_calibration')
        window.phase = Variable('calibration')
        window.rho, window.target, window.pose_selection = Variable(), Variable(), Variable()
        window.pose_box = Box()
        window.update_poses()
        self.assertEqual(len(window.pose_choices), 10)
        self.assertEqual(float(window.rho.get()), -.6987910612038944)
        window.phase.set('evaluation')
        window.update_poses()
        self.assertEqual(window.rho.get(), '')
        with self.assertRaises(ValueError):
            window.selected_pose()

    def test_adc_parser(self):
        self.assertEqual(parse_adc('10,42', -1), 42)
        for frame in ('', 'NaN', 'inf', 'startup', '1,2'):
            self.assertIsNone(parse_adc(frame))

    def test_deleted_trial_is_removed_from_all_reports_without_restart(self):
        for index in range(3):
            self.start(index)
            self.measure()
            self.r.finish('yes')
        shutil.rmtree(self.folder / 'calibration/trials/cal-0002')
        self.start(3)
        self.measure()
        self.r.finish('yes')
        self.assertEqual(len(self.rows()), 3)
        self.assertNotIn('cal-0002', [r['id'] for r in self.rows()])
        inverse = json.loads((self.folder / 'calibration/inverse.json').read_text())
        self.assertNotIn('cal-0002', inverse['models']['local_pls_qp']['calibration_ids'])
        with (self.folder / 'calibration/measurements.csv').open(newline='') as handle:
            self.assertEqual(len(list(csv.DictReader(handle))), 3)

    def test_deleted_csv_rows_delete_the_matching_result_files(self):
        for index in range(2):
            self.start(index)
            self.measure()
            self.r.finish('yes')
        path = self.folder / 'evaluation/trials.csv'
        rows = self.rows()[1:]
        with path.open('w', newline='') as handle:
            writer = csv.DictWriter(handle, FIELDS)
            writer.writeheader()
            writer.writerows(rows)
        self.r.close()
        self.assertEqual(len(self.rows()), 1)
        self.assertFalse((self.folder / 'calibration/trials/cal-0001/result.json').exists())

    def test_deleted_csv_clears_results_instead_of_recovering_them(self):
        self.start()
        self.measure()
        self.r.finish('yes')
        (self.folder / 'evaluation/trials.csv').unlink()
        self.r.close()
        self.assertEqual(self.rows(), [])
        self.assertEqual(list(self.folder.glob('*/trials/*/result.json')), [])

    def test_deleted_dataset_during_trial_stays_deleted(self):
        self.start()
        self.measure()
        shutil.rmtree(self.folder)
        with self.assertRaises(ValueError):
            self.r.finish('yes')
        self.r.close()
        self.assertFalse(self.folder.exists())

    def test_deleted_dataset_then_explicit_new_trial_starts_clean(self):
        self.start()
        self.measure()
        self.r.finish('yes')
        shutil.rmtree(self.folder)
        self.start(2)
        self.measure()
        self.r.finish('yes')
        self.assertEqual(len(self.rows()), 1)
        self.assertEqual(self.rows()[0]['id'], 'cal-0001')
        self.assertEqual(self.rows()[0]['level'], '2')

    def test_restart_drops_legacy_placeholders_and_stale_rows(self):
        self.start()
        self.measure()
        self.r.finish('yes')
        self.r.close()
        path = self.folder / 'evaluation/trials.csv'
        stale = dict(self.rows()[0], id='cal-0011')
        pending = dict(stale, id='cal-0012', status='pending', achieved_y='')
        with path.open('a', newline='') as handle:
            writer = csv.DictWriter(handle, FIELDS)
            writer.writerows([stale, pending])
        self.r = Recorder(self.root, self.metadata, notify=lambda _: None)
        self.addCleanup(self.r.close)
        self.r.select_trajectory('push_local_calibration')
        self.start(1)
        self.measure()
        self.r.finish('yes')
        self.assertEqual([r['id'] for r in self.rows()], ['cal-0001', 'cal-0002'])

    def test_imported_evaluation_scores_match_all_three_json_files(self):
        presets = [r for r in self.choices if r.get('default_phase') == 'evaluation']
        self.assertEqual(len(presets), 3)
        for preset in presets:
            document = json.loads((Path(__file__).parent / preset['pose_file']).read_text())
            source = document['methods'][preset['method']]['evaluation_poses']
            poses = preset['poses']['evaluation']
            self.assertEqual(len(poses), 9)
            self.assertEqual([p['rho'] for p in poses],
                             [source[p['pose_index']-1]['rho'] for p in poses])
            if preset['name'] == 'scissors_local_evaluation':
                self.assertEqual([p['rho'] for p in poses], sorted(p['rho'] for p in source))
                self.assertEqual([p['pose_index'] for p in poses], list(range(9, 0, -1)))
            else:
                self.assertEqual([p['rho'] for p in poses], [p['rho'] for p in source])
            self.assertTrue(all('target_adc' not in p for p in poses))
            self.assertNotIn('target_range', preset)

    def test_evaluation_records_rho_without_target_or_fit(self):
        preset = next(r for r in self.choices if r['name'] == 'push_local_evaluation')
        self.r.metadata.update(tool=preset['tool'], phase='evaluation')
        self.r.select_trajectory(preset['name'])
        pose = preset['poses']['evaluation'][0]
        with patch('ff_output.fit', side_effect=AssertionError('Evaluation must not fit calibration')):
            self.r.start(preset['method'], pose['rho'], pose=pose)
            self.measure()
            self.r.finish('yes')
        folder = self.root / preset['name']
        with (folder / 'evaluation/trials.csv').open(newline='') as handle:
            rows = list(csv.DictReader(handle))
        self.assertEqual(len(rows), 1)
        self.assertEqual(rows[0]['phase'], 'evaluation')
        self.assertEqual(float(rows[0]['rho']), pose['rho'])
        self.assertEqual(rows[0]['target_y'], '')
        self.assertEqual(float(rows[0]['achieved_y']), 102)
        summary = json.loads((folder / 'evaluation/summary.json').read_text())
        self.assertIsNone(summary['methods']['local_pls_qp']['nmae_percent'])


if __name__ == '__main__':
    unittest.main()
