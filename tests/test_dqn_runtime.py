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
        d.history = []
        d.reset()
        d.pose, d.scan_time = (0., 0.), 1.
        d.reference = np.array([(0., 0.), (3., 0.)])
        d.tracker = MagicMock()
        d.tracker.obstruction.return_value = (SimpleNamespace(width=.45, speed=.2, hits=5), 1., .2)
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
