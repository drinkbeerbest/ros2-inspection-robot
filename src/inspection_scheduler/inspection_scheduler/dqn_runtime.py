"""ROS adapter for the event-driven scheduler. Nav2 remains the sole motion controller."""
from collections import deque
import json
import math
from pathlib import Path
import time

import numpy as np
from action_msgs.msg import GoalStatus
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import Path
from rclpy.action import ActionClient
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .dqn_policy import ACTIONS, DETOUR, STATIONS, WAIT, WAIT_SECONDS, Encounter, Policy, Station, encode
from .obstacle_tracker import Tracker, assess_bypass, route_blocked, surface_overlap


# The active controller can travel 0.20 m/s, and committing to a detour
# postpones the next decision for three seconds.
NOMINAL_SPEED = .20
DETOUR_COMMIT = 3.


class DqnRuntime:
    def __init__(self, node, weights):
        self.node = node
        self.policy = Policy(weights)
        self.trace = None
        if node.declare_parameter('record_scans', False).value:
            self.trace = Path(node.log_path).with_suffix('.scan')
        self.tasks = [next(t for t in node.tasks if t.task_id == key) for key in STATIONS]
        if len(node.tasks) != 4 or node.geometry is None or node.model is None:
            raise ValueError('DQN requires the four lab stations, map and CART model')
        self.tracker = Tracker(node.geometry)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, node)
        self.pub = node.create_publisher(String, '/inspection/decision', 10)
        self.planner = ActionClient(node, ComputePathToPose, 'compute_path_to_pose')
        self.plan_sub = node.create_subscription(Path, '/plan', self.on_plan, 5)
        self.next_target = None
        self.pose = None
        self.scan_time = -math.inf
        self.scan_stale_since = None
        self.scans = deque(maxlen=6)
        self.history = deque(maxlen=16)
        self.counts = dict.fromkeys(ACTIONS, 0)
        self.reset()

    def reset(self):
        self.request = None
        self.paused = False
        self.cancel_intent = None
        self.next_target = None
        self.action = None
        self.reference = self.plan = None
        self.plan_time = self.last_query = -math.inf
        self.waited = 0.
        self.lock_until = self.next_decision = 0.
        self.history.clear()
        self.blocked = False
        self.scan_stale_since = None
        self.recovery_logged = False
        self.motion_candidate = None
        self.crossing_key = None
        self.crossing_until = -math.inf
        self.bypass_status = 'inactive'
        self.shared_routes = []

    def start(self, task, resume):
        if not resume:
            self.reset()
        self.paused = False
        self.cancel_intent = None
        self.request = None
        pos = self.node.current_pose
        if pos is not None and self.reference is None:
            self.reference = self.node.geometry.plan(pos[:2], task.position)

    def scan(self, scan, now):
        # Transform each scan at acquisition time. Pairing an old scan with
        # the latest yaw turns static walls into moving objects during turns.
        self.scans.append(scan)
        while self.scans:
            msg = self.scans[0]
            stamp = Time.from_msg(msg.header.stamp)
            seconds = stamp.nanoseconds * 1e-9
            if now-seconds > 1.0 or seconds < self.scan_time:
                self.scans.popleft()
                continue
            try:
                transform = self.tf.lookup_transform('map', msg.header.frame_id, stamp)
            except TransformException:
                # Let the single-threaded executor consume the next odometry update.
                return
            self.scans.popleft()
            self.track_scan(msg, transform.transform, seconds)

    def track_scan(self, scan, tf, now):
        q = tf.rotation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        self.pose = (tf.translation.x, tf.translation.y)
        self.scan_time = now
        if self.trace is not None:
            # Opt-in sensor capture. No images or camera stream are recorded.
            with self.trace.open('ab') as out:
                np.asarray([now, *self.pose, yaw, scan.angle_min, scan.angle_increment,
                            scan.range_min, scan.range_max, len(scan.ranges)], dtype='<f8').tofile(out)
                np.asarray(scan.ranges, dtype='<f4').tofile(out)
        self.tracker.scan(scan.ranges, scan.angle_min, scan.angle_increment,
                          (*self.pose, yaw), now, scan.range_min, min(3., scan.range_max))

    def on_plan(self, path):
        if self.node.active_task is None or path.header.frame_id != 'map':
            return
        self.plan = np.asarray([(p.pose.position.x, p.pose.position.y) for p in path.poses])
        self.plan_time = self.node.now_seconds()

    def query_plan(self, now):
        # Do not preempt the planner action that the Nav2 behavior tree uses.
        if not self.paused or now-self.last_query < 1. or not self.planner.server_is_ready():
            return
        if self.request is not None and not self.request.done():
            return
        task = self.node.active_task
        request = ComputePathToPose.Goal()
        request.goal.header.frame_id = 'map'
        request.goal.pose.position.x = float(task.x)
        request.goal.pose.position.y = float(task.y)
        request.goal.pose.orientation.w = math.cos(task.yaw/2.)
        request.goal.pose.orientation.z = math.sin(task.yaw/2.)
        self.last_query = now
        self.request = self.planner.send_goal_async(request)
        self.request.add_done_callback(self.plan_accepted)

    def plan_accepted(self, future):
        if future is not self.request or future.exception() is not None:
            return
        handle = future.result()
        if handle.accepted:
            self.request = handle.get_result_async()
            self.request.add_done_callback(self.plan_result)

    def plan_result(self, future):
        if future is self.request and future.exception() is None:
            result = future.result()
            if result.status == GoalStatus.STATUS_SUCCEEDED:
                self.on_plan(result.result.path)

    def decide(self, candidates, event=None):
        node = self.node
        stations = []
        for t in self.tasks:
            distance, _, cost, _, _ = node.evaluation_for(t)
            stations.append(Station(t in candidates, distance, cost, t.priority, t.attempts))
        # Pending work remains observable even when a shared obstruction
        # temporarily prevents switching to it. Apply that constraint only
        # to the action mask, before the wait-limit check.
        x, mask = encode(stations, event, self.shared_routes if event else ())
        start = time.perf_counter()
        action, q = self.policy.choose(x, mask)
        elapsed = (time.perf_counter()-start)*1000
        name = ACTIONS[action]
        data = dict(action=name, q=[round(float(i), 4) for i in q], mask=mask.tolist(),
                    inference_ms=round(elapsed, 4), state=x.tolist(),
                    current=node.active_task.task_id if node.active_task else None,
                    sim_time=round(node.now_seconds(), 2))
        if event is not None:
            data.update(bypass=self.bypass_status, shared_routes=self.shared_routes)
        self.counts[name] += 1
        payload = json.dumps(data, allow_nan=False)
        self.pub.publish(String(data=payload))
        node.log_event(node.active_task, 'decision', payload)
        self.display(data)
        return action

    def display(self, data):
        marker = Marker()
        marker.header.frame_id = 'map'
        marker.header.stamp = self.node.get_clock().now().to_msg()
        marker.ns = 'dqn'
        marker.type = Marker.TEXT_VIEW_FACING
        marker.pose.orientation.w = 1.
        marker.pose.position.x, marker.pose.position.y = -2., 7.95
        marker.pose.position.z = .6
        marker.scale.z = .21
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = (.15, .83, 1., 1.)
        values = [f'{a} {q:.2f}' if valid else f'{a} --'
                  for a, q, valid in zip(ACTIONS, data['q'], data['mask'])]
        action = data['action']
        if action in STATIONS:
            action = (f"SWITCH {data['current']} -> {action}" if data['current']
                      else f"GO TO {action}")
        marker.text = 'Dueling DDQN  |  ' + action + '\n' + '   '.join(values)
        marker.lifetime.sec = 6
        array = MarkerArray(markers=[marker])
        for t in self.tracker.tracks:
            if t.hits < 3:
                continue
            item = Marker()
            item.header = marker.header
            item.ns, item.id, item.type = 'tracks', t.key, Marker.SPHERE
            item.pose.orientation.w = 1.
            item.pose.position.x, item.pose.position.y = map(float, t.xy)
            item.pose.position.z = .25
            item.scale.x = item.scale.y = max(.15, t.width)
            item.scale.z = .45
            item.color.r, item.color.a = 1., .65
            item.lifetime.sec = 1
            array.markers.append(item)
        self.node.marker_pub.publish(array)

    def select(self, candidates):
        if self.next_target in candidates:
            selected, self.next_target = self.next_target, None
            return selected
        return self.tasks[self.decide(candidates)-2]

    def cancel(self, action, now):
        self.cancel_intent = action
        self.cancel_at = now
        self.node.goal_handle.cancel_goal_async()

    def result(self, task, status):
        if self.cancel_intent is None:
            return False
        intent, self.cancel_intent = self.cancel_intent, None
        if status != GoalStatus.STATUS_CANCELED:
            return False
        self.node.goal_handle = None
        now = self.node.now_seconds()
        if intent == WAIT:
            self.paused = True
            self.lock_until = now + WAIT_SECONDS
            self.waited += WAIT_SECONDS
        else:
            self.switch(task, intent)
        return True

    def switch(self, task, action):
        self.node.suspend_task(task, 'DQN selects ' + ACTIONS[action])
        self.reset()
        self.next_target = self.tasks[action-2]

    def tick(self, task, now):
        node = self.node
        if self.cancel_intent is not None:
            if now-self.cancel_at > 4.:
                self.cancel_intent = None
                raise RuntimeError('navigation did not confirm cancellation')
            return
        if now-node.task_start > node.goal_timeout:
            if node.goal_handle is not None:
                node.goal_handle.cancel_goal_async()
            node.fail_or_retry(task, 'goal timeout')
            self.reset()
            return
        if node.goal_pending or (not self.paused and node.goal_handle is None):
            return
        self.history.append((now, node.travel_distance))
        while len(self.history) > 1 and now-self.history[0][0] > 3.:
            self.history.popleft()
        if self.paused and now + .35 < self.lock_until:
            self.query_plan(now)
        if now < self.next_decision or now < self.lock_until:
            return
        if self.paused and self.request is not None and not self.request.done():
            if now-self.last_query < 2.:
                return
            raise RuntimeError('planner query timed out')
        self.next_decision = now + .5
        if now-self.scan_time > 1.5:
            if self.scan_stale_since is None:
                self.scan_stale_since = now
            if now-node.task_start > 3. and now-self.scan_stale_since > 15.:
                raise RuntimeError('no fresh map-frame scan')
            return
        self.scan_stale_since = None
        if self.reference is None:
            self.reference = node.geometry.plan(self.pose, task.position)
        block = self.tracker.obstruction(self.reference, self.pose, now)
        state = node.latest_state
        # Progress alone does not identify an obstacle. Cancelling on every
        # progress alarm restarts Nav2 before its own recovery can run.
        sustained = (state is not None and now-node.latest_state_time < 1.5
                     and state.sustained_block)
        if not sustained or block:
            self.recovery_logged = False
        if not block:
            self.motion_candidate = None
            if sustained and not self.paused and not self.recovery_logged:
                node.log_event(task, 'nav_recovery', 'no track, keep active goal')
                self.recovery_logged = True
            self.blocked = False
            self.waited = 0.
            if self.paused:
                self.action = None
                node.send_goal(task, resume=True)
            elif self.action == DETOUR:
                self.action = None
            return
        if math.dist(self.pose, task.position) < .4:
            if self.paused:
                node.send_goal(task, resume=True)
            return
        if not self.blocked:
            node.blocked_events += 1
            self.blocked = True
        track, distance, lateral = block
        width, speed, confidence = track.width, track.speed, min(1., track.hits/6)
        extra, self.bypass_status = None, 'stale_plan'
        if 0. <= now-self.plan_time < 1.8:
            extra, self.bypass_status = assess_bypass(
                self.plan, self.pose, task.position, self.tracker.tracks, self.reference)
        then, old = self.history[0]
        progress = (node.travel_distance-old)/max(.1, now-then)
        following = (self.action == DETOUR and not self.paused
                     and extra is not None and progress > .04)
        # A changing viewpoint can briefly shift the centroid of a static
        # box. Only on a clear, progressing detour require two observations.
        # A path failing clearance loses DETOUR immediately.
        moving = lateral >= .10 and track.hits >= 4
        confirmed = moving
        if moving and following:
            previous = self.motion_candidate
            confirmed = (previous is not None and previous[0] == track.key
                         and not surface_overlap(previous[1], track.surface))
        self.motion_candidate = (track.key, track.surface) if moving else None
        # A snapshot around a crossing obstacle is not a stable detour.
        # Remember lateral motion through brief stops, bounded by approach
        # time plus the action commitment. Clearance always resumes Nav2.
        if confirmed:
            self.crossing_key = track.key
            self.crossing_until = now + min(10., distance/NOMINAL_SPEED + DETOUR_COMMIT)
        if (extra is not None and now < self.crossing_until
                and self.crossing_key == track.key):
            extra, self.bypass_status = None, 'crossing_motion'
        if following and extra is not None:
            return
        # Re-evaluate from the current pose. Switching goals cannot help if
        # the same track also obstructs the route to the other station.
        candidates = []
        self.shared_routes = []
        for other in self.tasks:
            if (other is task or other.state not in ('pending', 'deferred')
                    or other.attempts > node.max_attempts or now < other.defer_until):
                continue
            route = node.geometry.plan(self.pose, other.position)
            if route is None:
                continue
            if len(route) > 1 and route_blocked(route, track, margin=.33):
                self.shared_routes.append(other.task_id)
            candidates.append(other)
        obs = Encounter(self.tasks.index(task), distance, width, speed, lateral,
                        confidence, self.waited, extra, progress, node.switch_count)
        action = self.decide(candidates, obs)
        self.action = action
        if action == DETOUR:
            # NavigateToPose already tracks this fresh Nav2 plan. Never command cmd_vel.
            self.lock_until = now + DETOUR_COMMIT
            if self.paused:
                node.send_goal(task, resume=True)
        elif self.paused:
            if action == WAIT:
                self.lock_until = now + WAIT_SECONDS
                self.waited += WAIT_SECONDS
            else:
                self.switch(task, action)
        else:
            self.cancel(action, now)
