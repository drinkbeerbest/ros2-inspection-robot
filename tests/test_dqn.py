"""Exercise the inference path without ROS or Torch."""
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/inspection_scheduler'))
from inspection_scheduler.dqn_policy import (
    DIM, Encounter, Policy, Station, WAIT, DETOUR, encode)
from inspection_scheduler.obstacle_tracker import Tracker, assess_bypass, bypass_extra, route_blocked

WEIGHTS = ROOT / 'src/inspection_scheduler/models/dueling_ddqn.npz'


class PolicyTests(unittest.TestCase):
    def test_mask(self):
        tasks = [Station(ok, 2., 15., 1.) for ok in (True, True, False, False)]
        x, mask = encode(tasks)
        self.assertEqual(x.shape, (DIM,))
        self.assertEqual(mask.tolist(), [False, False, True, True, False, False])

        def encounter(seconds, extra):
            return Encounter(0, 1., .5, .4, .3, 1., seconds, extra, 0., 0)

        _, mask = encode(tasks, encounter(2., None))
        self.assertEqual(mask.tolist(), [True, False, False, True, False, False])
        _, mask = encode(tasks, encounter(20., 0.))
        self.assertEqual(mask.tolist(), [False, True, False, True, False, False])
        tasks[1] = Station(False, 1., 7., 1.)
        x, mask = encode(tasks, encounter(21., None))
        self.assertEqual(mask.tolist(), [True, False, False, False, False, False])
        net = Policy(WEIGHTS)
        self.assertEqual(net.choose(x, mask)[0], WAIT)
        with self.assertRaises(ValueError):
            net.choose(x, np.zeros(6, dtype=bool))
        x, mask = encode(tasks, encounter(21., 1.))
        self.assertEqual(net.choose(x, mask)[0], DETOUR)

    def test_shared_route_does_not_erase_pending_work(self):
        tasks = [Station(i == 3, 2., 15., 1.) for i in range(4)]
        event = Encounter(0, 1., 1.2, 0., 0., 1., 22., None, 0., 0)
        x, mask = encode(tasks, event)
        self.assertEqual(mask.tolist(), [False]*5+[True])
        constrained, legal = encode(tasks, event, ['D'])
        np.testing.assert_array_equal(x, constrained)
        self.assertEqual(legal.tolist(), [True]+[False]*5)
        event = Encounter(0, 1., 1.2, 0., 0., 1., 22., 1., 0., 0)
        _, legal = encode(tasks, event, ['D'])
        self.assertEqual(legal.tolist(), [False, True]+[False]*4)

    def test_corrupt_weights(self):
        with TemporaryDirectory() as d, np.load(WEIGHTS, allow_pickle=False) as data:
            bad = dict(data)
            bad['value.weight'][0, 0] = np.nan
            path = Path(d) / 'bad.npz'
            np.savez(path, **bad)
            with self.assertRaises(ValueError):
                Policy(path)


class TrackingTests(unittest.TestCase):
    def setUp(self):
        self.grid = SimpleNamespace(origin_x=-5., origin_y=-5., resolution=.05,
                                    height=200, width=200, clearance=np.ones((200, 200)))
        self.tracker = Tracker(self.grid)
        self.path = np.column_stack((np.linspace(0., 2., 41), np.zeros(41)))

    def test_moving_obstacle(self):
        for k in range(10):
            self.tracker.scan([1.]*11, -.25+.025*k, .01, (0., 0., 0.), k*.1)
        t, distance, lateral = self.tracker.obstruction(self.path, (0., 0.), .91)
        self.assertGreater(t.hits, 5)
        self.assertAlmostEqual(distance, 1., delta=.08)
        self.assertAlmostEqual(lateral, .25, delta=.1)
        self.assertIsNone(self.tracker.obstruction(self.path+[0., 1.], (0., 1.), .91))
        goal = (2., 0.)
        args = ((0., 0.), goal, self.tracker.tracks, self.path)
        self.assertIsNone(bypass_extra(np.array([(0., 0.), goal]), *args))
        bypass = np.array([(0., 0.), (1., 1.), goal])
        self.assertAlmostEqual(bypass_extra(bypass, *args), 2**1.5-2)
        self.assertIsNone(bypass_extra(bypass[:-1], *args))
        self.tracker.scan([np.nan, np.inf], 0., .01, (0., 0., 0.), 1.6)
        self.assertFalse(self.tracker.tracks)

    def test_cart_surface_does_not_close_adjacent_route(self):
        for k in range(6):
            self.tracker.scan([1.]*11, -.05, .01, (0., 0., 0.), k*.1)
        track = self.tracker.tracks[0]
        track.width = 1.32
        track.state[:2] = (1., .6)
        track.surface = np.column_stack((np.linspace(.34, 1.66, 30), np.full(30, .6)))
        self.assertIsNone(self.tracker.obstruction(self.path, (0., 0.), .51))
        crossing = np.column_stack((np.ones(41), np.linspace(0., 2., 41)))
        self.assertIsNotNone(self.tracker.obstruction(crossing, (1., 0.), .51))

    def test_bypass_uses_measured_edge_and_respects_clearance(self):
        points = np.column_stack((np.linspace(.34, 1.66, 21), np.full(21, .6)))
        t = SimpleNamespace(xy=np.array([1., .6]), width=1.32, surface=points)
        path = np.array([[0., 0.], [2., 0.]])
        self.assertEqual(assess_bypass(path, path[0], path[-1], [t], path),
                         (0., 'available'))
        self.assertTrue(route_blocked(path+[0., .31], t))
        self.assertTrue(route_blocked(np.array([[1., 0.], [1., 2.]]), t))
        t.surface = None
        self.assertTrue(route_blocked(path, t))

    def test_bypass_diagnostics(self):
        start, end = self.path[0], self.path[-1]
        for plan, reason in [(None, 'missing_path'), (self.path[10:], 'off_path'),
                             (self.path[:-10], 'wrong_goal'), (self.path*np.nan, 'invalid_path')]:
            self.assertEqual(assess_bypass(plan, start, end, [], self.path), (None, reason))

    def test_walls(self):
        self.grid.clearance[:] = .05
        for k in range(8):
            self.tracker.scan([1.]*11, -.05, .01, (0., 0., 0.), k*.1)
        self.assertFalse(self.tracker.tracks)


class SimulatorTests(unittest.TestCase):
    def test_rollout(self):
        try:
            import gymnasium  # noqa: F401
        except ImportError:
            self.skipTest('optional training dependencies missing')
        sys.path.insert(0, str(ROOT / 'training'))
        from inspection_env import InspectionEnv, SCENES
        env = InspectionEnv()
        policy = Policy(WEIGHTS)
        for scene in SCENES:
            options = {'scenario': scene}
            first, _ = env.reset(seed=2026, options=options)
            x, info = env.reset(seed=2026, options=options)
            np.testing.assert_array_equal(first, x)
            with self.assertRaises(ValueError):
                env.step(WAIT)
            while not env.done:
                self.assertTrue(env.observation_space.contains(x))
                action, _ = policy.choose(x, info['mask'])
                x, r, term, trunc, info = env.step(action)
                self.assertTrue(np.isfinite(r))
                self.assertGreater(info['seconds'], 0.)
            self.assertTrue(term and not trunc, scene)
            self.assertFalse(info['mask'].any())
            self.assertCountEqual(env.order, 'ABCD')
