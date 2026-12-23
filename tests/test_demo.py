"""Tests for the three-stage presentation. No ROS or GUI needed."""
import csv
from pathlib import Path
import sys
import unittest

import yaml

ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT/'src/inspection_bringup/config'
sys.path.insert(0, str(ROOT/'src/inspection_scheduler'))
sys.path.insert(0, str(ROOT/'scripts'))

from inspection_scheduler.scenario_sequence import ScenarioSequence
from summarize_scheduling import DEMO_STAGES, SCENES, demo_issues
from verify_gazebo_decisions import Policy, verify


class DemoTests(unittest.TestCase):
    def setUp(self):
        self.steps = yaml.safe_load((CONFIG/'lab_demo.yaml').read_text())
        self.models = yaml.safe_load((CONFIG/'lab_blockers_lite.yaml').read_text())

    def test_published_demo_runs(self):
        policy = Policy(ROOT/'src/inspection_scheduler/models/calibrated_ddqn.npz')
        for trial in ('lite1', 'lite2', 'standard'):
            folder = ROOT/'results/demo'/trial
            with self.subTest(trial=trial):
                with (folder/'events.csv').open() as stream:
                    events = list(csv.DictReader(stream))
                verify(events, policy)
                timeline = [[r[k] for k in ('sim_time', 'task', 'event', 'action', 'active', 'detail')]
                            for r in events]
                self.assertEqual(demo_issues(timeline, True), [])
                checks = [r for r in events if r['event'] == 'inspection_verified']
                self.assertEqual({r['task'] for r in checks}, set('ABCD'))
                for check in checks:
                    expected, observed = check['detail'].split(' / ')
                    self.assertEqual(expected, observed)
                self.assertFalse(any(r['event'] == 'dqn_fallback' for r in events))

    def test_order_and_resume(self):
        self.assertNotIn('demo', SCENES)
        self.assertEqual(tuple(s['name'] for s in self.steps), DEMO_STAGES)
        for suffix in ('', '_lite'):
            models = yaml.safe_load((CONFIG/f'lab_blockers{suffix}.yaml').read_text())
            sequence = ScenarioSequence(self.steps, models)
            crossing = (-2.55, 4.2)
            sequence.on_event('send_goal', 'B')
            self.assertFalse(sequence.ready(crossing))
            sequence.on_event('send_goal', 'A')
            self.assertFalse(sequence.ready(None))
            self.assertFalse(sequence.ready((0., 4.3)))
            self.assertTrue(sequence.ready(crossing))
            sequence.cleared('demo_crate')
            self.assertTrue(sequence.ready(crossing))
            sequence.cleared('power_crossing')
            self.assertTrue(sequence.ready((0., 4.3)))
            sequence.on_event('suspend', 'A')
            self.assertFalse(sequence.ready((0., 4.3)))
            sequence.on_event('send_goal', 'A')
            sequence.cleared('demo_crate')
            self.assertTrue(sequence.ready((3.6, 4.3)))
            sequence.cleared('network_cart')
            sequence.on_event('send_goal', 'A')
            self.assertFalse(sequence.ready(crossing))

    def test_reject_invalid_setup(self):
        for change in [dict(name='missing'), dict(near=0.), dict(duration=float('nan'))]:
            with self.assertRaises(ValueError):
                ScenarioSequence([dict(self.steps[0], **change)], self.models)

    def test_verify_actions_in_correct_stages(self):
        timeline = []
        for name, action in zip(DEMO_STAGES, ('WAIT', 'DETOUR', 'D')):
            timeline.append([0, '-', 'scenario_blocked', '', name, ''])
            timeline.append([0, 'A', 'decision', action, name, ''])
            if name == 'network_cart':
                timeline.append([0, 'A', 'suspend', '', name, ''])
                timeline.append([0, 'D', 'inspection_verified', '', name, ''])
            timeline.append([0, '-', 'scenario_cleared', '', '', ''])
        timeline.append([0, 'A', 'inspection_verified', '', '', ''])
        timeline.append([0, 'A', 'recovered', '', '', ''])
        self.assertEqual(demo_issues(timeline, True), [])
        self.assertEqual(demo_issues(timeline[:-1], True), ['demo_actions'])
        self.assertEqual(demo_issues(timeline[3:], True), ['demo_sequence'])
        timeline[1][3] = 'DETOUR'
        self.assertEqual(demo_issues(timeline, True), ['demo_actions'])
