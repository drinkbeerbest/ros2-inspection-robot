"""Regression checks for reproducible calibration and deployment comparisons."""
import csv
import json
from pathlib import Path
import sys
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'training'))
sys.path.insert(0, str(ROOT/'scripts'))
from compare_gazebo import compare, read
from summarize_scheduling import SCENES, summarize
from verify_gazebo_decisions import Policy, verify


class CalibrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        try:
            import gymnasium  # noqa: F401
        except ImportError:
            raise unittest.SkipTest('optional training dependencies missing')
        from calibrate import fit
        folder = ROOT/'results/gazebo/calibration'
        cls.config = folder/'calibration.json'
        with (folder/'clear.csv').open() as stream:
            cls.rows = list(csv.DictReader(stream))
        cls.residuals = np.loadtxt(folder/'residuals.csv')
        cls.fit = staticmethod(fit)

    def test_rebuild_and_reject_contamination(self):
        data = self.fit(self.rows, self.residuals)
        self.assertEqual(data, json.loads(self.config.read_text()))
        with self.assertRaises(ValueError):
            self.fit(self.rows + [dict(event='scenario_blocked')], self.residuals)

    def test_event_does_not_double_charge_leg(self):
        from inspection_env import InspectionEnv
        a, b = [InspectionEnv(self.config) for _ in range(2)]
        for env in (a, b):
            env.reset(seed=412)
        a.travel(5., 30.)
        b.travel(2., 12.)
        b.travel(3., 18., continuing=True)
        self.assertAlmostEqual(a.elapsed, b.elapsed)
        self.assertAlmostEqual(a.distance, b.distance)


class TrialTests(unittest.TestCase):
    def test_qr_trigger_and_fallback_audit(self):
        from tempfile import TemporaryDirectory
        with TemporaryDirectory() as tmp:
            d = Path(tmp)
            (d/'run.csv').write_text('event,sim_time,task_id,note\n')
            info = dict(strategy='dqn', log='run.csv', completed=4, duration=100.,
                        distance=10., switches=0, recovered=0, dqn_fallback='invalid')
            (d/'run_summary.json').write_text(json.dumps(info))
            metrics, _ = summarize(d, 'maintenance')
            self.assertEqual(metrics['status'], 'fallback+scenario_missed+incomplete')
            self.assertEqual(metrics['verified'], 0)

    def test_does_not_average_an_incomplete_run(self):
        a = dict(status='ok', duration=150., distance=19., switches=1)
        b = dict(a, status='incomplete', duration=40.)
        pairs = list(compare({('clear', '1'): a}, {('clear', '1'): b}))
        self.assertEqual(len(pairs), 8)
        self.assertTrue(all(p['delta_duration'] == '' for p in pairs))

    def test_missing_summary_preserves_failure(self):
        from tempfile import TemporaryDirectory
        with TemporaryDirectory() as tmp:
            folder = Path(tmp)
            (folder/'run_dqn_trial.csv').write_text('event,sim_time,task_id,note\n')
            data, _ = summarize(folder, 'clear')
            self.assertEqual(data['status'], 'no_summary+incomplete')
            self.assertEqual(data['duration'], '')

    def test_replay_rejects_mask_conflicting_with_route_diagnostics(self):
        net = Policy(ROOT/'src/inspection_scheduler/models/calibrated_ddqn.npz')
        data = dict(state=[0.]*36, mask=[True, False, False, False, False, True],
                    bypass='available', shared_routes=[])
        with self.assertRaisesRegex(ValueError, 'detour mask'):
            verify([dict(event='decision', detail=json.dumps(data))], net)
        data.update(bypass='stale_plan', shared_routes=['D'])
        with self.assertRaisesRegex(ValueError, 'shared route'):
            verify([dict(event='decision', detail=json.dumps(data))], net)

    def test_published_gazebo_results(self):
        folder = ROOT/'results/gazebo'
        baseline = read(folder/'rule/runs.csv')
        candidate = read(folder/'candidate/runs.csv')
        self.assertEqual(set(baseline), set(candidate))
        self.assertEqual({scene for scene, _ in candidate}, set(SCENES))
        with (folder/'pairs.csv').open() as stream:
            published = list(csv.DictReader(stream))
        computed = [{k: str(v) for k, v in row.items()}
                    for row in compare(baseline, candidate)]
        self.assertEqual(computed, published)
        for group, weights in [('candidate', 'calibrated'), ('control', 'dueling')]:
            with self.subTest(group=group):
                policy = Policy(ROOT/f'src/inspection_scheduler/models/{weights}_ddqn.npz')
                with (folder/group/'events.csv').open() as stream:
                    events = list(csv.DictReader(stream))
                decisions = {e['trial'] for e in events if e['event'] == 'decision'}
                trials = read(folder/group/'runs.csv').values()
                self.assertEqual(decisions, {r['trial'] for r in trials})
                verify(events, policy)

    def test_revised_gazebo_pairs_and_masks(self):
        folder = ROOT/'results/gazebo'
        revised = read(folder/'revised/runs.csv')
        self.assertEqual(set(revised), {(scene, '1') for scene in SCENES})
        for group, name in [('candidate', 'previous'), ('rule', 'rule')]:
            baseline = read(folder/group/'runs.csv')
            computed = [{k: str(v) for k, v in row.items()}
                        for row in compare(baseline, revised)]
            with (folder/f'revised/against_{name}.csv').open() as stream:
                self.assertEqual(computed, list(csv.DictReader(stream)))
        with (folder/'revised/events.csv').open() as stream:
            events = list(csv.DictReader(stream))
        decisions = [r for r in events if r['event'] == 'decision']
        self.assertEqual({r['scene'] for r in decisions}, set(SCENES))
        for r in decisions:
            if r['task'] != '-':
                self.assertIn('bypass', json.loads(r['detail']))
        policy = Policy(ROOT/'src/inspection_scheduler/models/calibrated_ddqn.npz')
        verify(decisions, policy)

    def test_weights_on_shared_input(self):
        from inspection_scheduler.dqn_policy import Station, encode
        net = Policy(ROOT/'src/inspection_scheduler/models/calibrated_ddqn.npz')
        x, mask = encode([Station(True, 3., 15., 1.)]*4)
        action, q = net.choose(x, mask)
        self.assertTrue(mask[action])
        self.assertTrue(np.isfinite(q).all())
