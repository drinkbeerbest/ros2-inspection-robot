"""Deterministic action-handshake tests using a fake ROS transport."""
from collections import deque
from importlib import import_module
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/inspection_scheduler'))
from inspection_scheduler.dqn_policy import WAIT, DETOUR
from inspection_scheduler.tasks import InspectionTask

MODULES = ('action_msgs.msg', 'nav2_msgs.action', 'nav_msgs.msg', 'rclpy.action',
           'rclpy.time', 'std_msgs.msg', 'tf2_ros', 'visualization_msgs.msg')


class RuntimeTest(unittest.TestCase):
    def setUp(self):
        with patch.dict(sys.modules, {key: MagicMock() for key in MODULES}):
            runtime = import_module('inspection_scheduler.dqn_runtime')
        self.status = runtime.GoalStatus
        self.runtime = d = runtime.DqnRuntime.__new__(runtime.DqnRuntime)
        d.tasks = [InspectionTask(dict(id=i, x=3., y=0.)) for i in 'ABCD']
        self.task = d.tasks[0]
        self.task.state = 'active'
        d.node = self.node = MagicMock(task_start=0., travel_distance=0., max_attempts=5,
                                       latest_state=None, goal_timeout=150., goal_pending=False,
                                       blocked_events=0, switch_count=0)
        d.node.now_seconds.return_value = 1.
        d.history = deque()
        d.reset()
        d.pose, d.scan_time = (0., 0.), 1.
        d.reference = np.array([(0., 0.), (3., 0.)])
        d.tracker = MagicMock()
        d.tracker.obstruction.return_value = (SimpleNamespace(key=1, width=.45, speed=0., hits=5), 1., 0.)
        d.decide = MagicMock(return_value=WAIT)
        d.planner = MagicMock()
        d.planner.server_is_ready.return_value = False

    def test_scan_waits_for_its_own_transform(self):
        d = self.runtime
        d.scans = deque(maxlen=6)
        d.tf = MagicMock()
        d.track_scan = MagicMock()
        scan = MagicMock()
        tf = SimpleNamespace(transform=object())
        d.tf.lookup_transform.side_effect = [LookupError(), tf, tf]
        times = [SimpleNamespace(nanoseconds=i) for i in (1100000000, 1100000000, 1200000000)]
        with patch.dict(d.scan.__globals__, {'TransformException': LookupError,
                                             'Time': MagicMock()}):
            d.scan.__globals__['Time'].from_msg.side_effect = times
            d.scan(scan, 1.1)
            d.track_scan.assert_not_called()
            d.scan(MagicMock(), 1.2)
        self.assertEqual(d.track_scan.call_count, 2)
        self.assertIs(d.track_scan.call_args_list[0].args[0], scan)
        self.assertAlmostEqual(d.track_scan.call_args_list[0].args[2], 1.1)
        self.assertIs(d.tf.lookup_transform.call_args_list[1].args[2], times[1])

    def test_transient_scan_gap_is_tolerated(self):
        d = self.runtime
        d.scan_time = 1.
        d.node.task_start = 0.
        d.node.goal_pending = False
        d.tick(self.task, 4.)
        self.assertEqual(d.scan_stale_since, 4.)
        d.tick(self.task, 10.)
        self.assertEqual(d.scan_stale_since, 4.)
        d.scan_time = 11.
        d.tick(self.task, 11.)
        self.assertIsNone(d.scan_stale_since)

    def test_wait_and_resume(self):
        d = self.runtime
        d.tick(self.task, 1.)
        d.tick(self.task, 1.5)
        d.node.goal_handle.cancel_goal_async.assert_called_once()
        self.assertFalse(d.paused)
        self.assertTrue(d.result(self.task, self.status.STATUS_CANCELED))
        self.assertTrue(d.paused)
        d.tracker.obstruction.return_value = None
        d.node.latest_state = SimpleNamespace(sustained_block=True)
        d.node.latest_state_time = 2.
        d.tick(self.task, 2.)
        d.node.send_goal.assert_not_called()
        d.scan_time = 3.
        d.tick(self.task, 3.)
        d.node.send_goal.assert_called_once_with(self.task, resume=True)
        d.node.suspend_task.assert_not_called()

    def test_stall_without_track_keeps_nav2_goal(self):
        d = self.runtime
        d.tracker.obstruction.return_value = None
        d.node.latest_state = SimpleNamespace(sustained_block=True)
        for now in (1., 3., 16., 24.):
            d.scan_time = d.node.latest_state_time = now
            d.tick(self.task, now)
        d.node.log_event.assert_called_once_with(
            self.task, 'nav_recovery', 'no track, keep active goal')
        d.decide.assert_not_called()
        d.node.goal_handle.cancel_goal_async.assert_not_called()
        d.node.send_goal.assert_not_called()
        d.tick(self.task, 151.)
        d.node.fail_or_retry.assert_called_once_with(self.task, 'goal timeout')

    def test_shared_route_mask_is_recomputed_on_each_observation(self):
        d = self.runtime
        blocker = SimpleNamespace(xy=np.array([1., 0.]), surface=None, width=.4,
                                  speed=0., hits=5)
        d.tracker.obstruction.return_value = blocker, 1., 0.
        shared = d.reference
        free = np.array([(0., 0.), (0., 2.)])
        d.node.geometry.plan.side_effect = [shared, free, None, free, shared, None]
        d.tick(self.task, 1.)
        self.assertEqual(d.shared_routes, ['B'])
        self.assertEqual(d.decide.call_args.args[0], d.tasks[1:3])
        d.result(self.task, self.status.STATUS_CANCELED)
        d.scan_time = 3.
        d.tick(self.task, 3.)
        self.assertEqual(d.shared_routes, ['C'])
        self.assertEqual(d.decide.call_args.args[0], d.tasks[1:3])

    def test_missing_cancel_reply(self):
        d = self.runtime
        d.tick(self.task, 1.)
        with self.assertRaisesRegex(RuntimeError, 'confirm cancellation'):
            d.tick(self.task, 5.1)
        d.node.send_goal.assert_not_called()
        d.node.suspend_task.assert_not_called()

    def test_switch_is_confirmed(self):
        d = self.runtime
        d.decide.return_value = 4
        d.tick(self.task, 1.)
        d.node.suspend_task.assert_not_called()
        self.assertTrue(d.result(self.task, self.status.STATUS_CANCELED))
        d.node.suspend_task.assert_called_once()
        self.assertIs(d.select(d.tasks[1:]), d.tasks[2])
        d.decide.assert_called_once()

    def test_success_wins_cancel_race(self):
        d = self.runtime
        d.tick(self.task, 1.)
        self.assertFalse(d.result(self.task, self.status.STATUS_SUCCEEDED))
        self.assertFalse(d.paused)
        self.assertIsNone(d.cancel_intent)
        d.node.suspend_task.assert_not_called()

    def test_crossing_motion_memory_is_bounded_and_track_specific(self):
        d = self.runtime
        d.plan = np.array([(0., 0.), (1., 1.), (3., 0.)])
        d.tracker.tracks = []
        d.plan_time = 1.
        moving = SimpleNamespace(key=7, surface=None, width=.45, speed=.16, hits=6)
        d.tracker.obstruction.return_value = moving, 1., .15
        d.tick(self.task, 1.)
        self.assertEqual(d.bypass_status, 'crossing_motion')
        self.assertIsNone(d.decide.call_args.args[1].detour)
        d.result(self.task, self.status.STATUS_CANCELED)
        for now, key, expected in [(3., 7, 'crossing_motion'), (5., 8, 'available'),
                                   (7., 7, 'crossing_motion'), (10., 7, 'available')]:
            d.scan_time = d.plan_time = now
            track = SimpleNamespace(key=key, width=.45, speed=0., hits=7)
            d.tracker.obstruction.return_value = track, 1., 0.
            d.tick(self.task, now)
            self.assertEqual(d.bypass_status, expected)

    def test_one_velocity_spike_does_not_interrupt_clear_detour(self):
        d = self.runtime
        d.action = DETOUR
        d.plan = np.array([(0., 0.), (1., 1.), (3., 0.)])
        d.tracker.tracks = []
        d.history.append((0., 0.))
        track = SimpleNamespace(key=4, surface=None, width=.65, speed=.15, hits=7)
        for now, lateral in [(1., .14), (1.5, .01), (2., .15)]:
            d.node.travel_distance = .18*now
            d.scan_time = d.plan_time = now
            d.tracker.obstruction.return_value = track, 1., lateral
            d.tick(self.task, now)
            d.decide.assert_not_called()
        d.node.travel_distance = .45
        d.scan_time = d.plan_time = 2.5
        d.tick(self.task, 2.5)
        d.decide.assert_called_once()
        self.assertEqual(d.bypass_status, 'crossing_motion')

    def test_visible_box_edge_survives_viewpoint_change(self):
        d = self.runtime
        d.action = DETOUR
        d.plan = np.array([(0., 0.), (1., 1.), (3., 0.)])
        d.tracker.tracks = []
        d.history.append((0., 0.))
        edge = np.column_stack((np.ones(20), np.linspace(-.8, 0., 20)))
        for now, points in [(1., edge[:12]), (1.5, edge), (2., edge[5:]+.01)]:
            d.node.travel_distance = .18*now
            d.scan_time = d.plan_time = now
            track = SimpleNamespace(key=5, surface=points, width=.8, speed=.15, hits=7)
            d.tracker.obstruction.return_value = track, 1., .12
            d.tick(self.task, now)
        d.decide.assert_not_called()
        track.surface = points+[.2, 0.]
        d.scan_time = d.plan_time = 2.5
        d.tick(self.task, 2.5)
        self.assertEqual(d.bypass_status, 'crossing_motion')

    def test_detour_keeps_nav2_goal(self):
        d = self.runtime
        d.decide.return_value = DETOUR
        d.plan = np.array([(0., 0.), (1., 1.), (3., 0.)])
        d.plan_time = .8
        d.tracker.tracks = [SimpleNamespace(xy=np.array([1., 0.]), width=.45)]
        d.tick(self.task, 1.)
        self.assertGreater(d.decide.call_args.args[1].detour, 0.)
        d.node.goal_handle.cancel_goal_async.assert_not_called()
        d.node.send_goal.assert_not_called()
