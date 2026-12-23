import csv
import json
import math
import os
import time
from datetime import datetime, timezone
from functools import partial

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import ColorRGBA, String
from std_srvs.srv import Empty

from inspection_interfaces.msg import TaskEvaluation, TaskState
from visualization_msgs.msg import Marker, MarkerArray

from inspection_scheduler.indicator import Indicator
from inspection_scheduler.map_features import MapGeometry
from inspection_scheduler.model import CostModel
from inspection_scheduler.tasks import load_task_config


STATE_COLORS = {
    'pending': (0.65, 0.65, 0.65),
    'active': (0.10, 0.85, 0.20),
    'blocked': (1.00, 0.45, 0.00),
    'aligning': (0.32, 0.88, 0.82),
    'checking': (0.32, 0.88, 0.82),
    'deferred': (1.00, 0.85, 0.10),
    'done': (0.20, 0.50, 1.00),
    'failed': (0.90, 0.10, 0.10),
}

PRESETS = {
    'dqn': {'switching': 'dqn', 'selection': 'dqn'},
    'fixed': {'switching': 'none', 'selection': 'order'},
    'rule': {'switching': 'timeout', 'selection': 'nearest'},
    'learned': {'switching': 'adaptive', 'selection': 'learned'},
}


def yaw_to_quaternion(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def angle_diff(target, source):
    return (target - source + math.pi) % (2.0 * math.pi) - math.pi


class InspectionScheduler(Node):

    def __init__(self):
        super().__init__('inspection_scheduler')
        strategy = self.declare_parameter('strategy', 'learned').value
        preset = PRESETS.get(strategy, PRESETS['learned'])
        self.strategy = strategy
        switching_param = self.declare_parameter('switching', '').value
        selection_param = self.declare_parameter('selection', '').value
        self.switching = switching_param if switching_param else preset['switching']
        self.selection = selection_param if selection_param else preset['selection']

        task_config = self.declare_parameter(
            'task_config', '').value
        self.tasks, options = load_task_config(task_config)

        self.map_yaml = self.declare_parameter('map_yaml', '').value
        model_path = self.declare_parameter('model_path', '').value
        self.log_dir = self.declare_parameter('log_dir', '/tmp/inspection_logs').value
        self.auto_start = self.declare_parameter('auto_start', True).value

        self.goal_timeout = float(self.declare_parameter(
            'goal_timeout', 150.0).value)
        self.timeout_switch = float(self.declare_parameter(
            'timeout_switch', 15.0).value)
        self.adaptive_base = float(self.declare_parameter(
            'adaptive_base', 6.0).value)
        self.defer_cooldown = float(self.declare_parameter(
            'defer_cooldown', 12.0).value)
        self.max_attempts = int(self.declare_parameter(
            'max_attempts', 5).value)
        self.start_delay = float(self.declare_parameter(
            'start_delay', 3.0).value)
        self.scan_timeout = float(self.declare_parameter(
            'scan_timeout', 1.5).value)
        self.recovery_rounds = int(self.declare_parameter(
            'recovery_rounds', 3).value)
        self.recovery_cooldown = float(self.declare_parameter(
            'recovery_cooldown', 15.0).value)

        weights = options.get('weights', {})
        self.w_priority = float(self.declare_parameter(
            'w_priority', weights.get('priority', 1.0)).value)
        self.w_cost = float(self.declare_parameter(
            'w_cost', weights.get('cost', 0.012)).value)
        self.w_distance = float(self.declare_parameter(
            'w_distance', weights.get('distance', 0.10)).value)
        self.deferred_penalty = float(self.declare_parameter(
            'deferred_penalty', weights.get('deferred', 0.35)).value)

        self.geometry = None
        self.task_component = 0
        if self.map_yaml and os.path.exists(self.map_yaml):
            try:
                self.geometry = MapGeometry(self.map_yaml)
                components = {self.geometry.free_component(task.position)
                              for task in self.tasks}
                components.discard(0)
                if len(components) == 1:
                    self.task_component = components.pop()
            except Exception as error:
                self.get_logger().warn(f'map load failed: {error}')

        self.model = None
        if self.selection in ('learned', 'dqn'):
            if model_path and os.path.exists(model_path):
                try:
                    self.model = CostModel.load(model_path)
                except Exception as error:
                    self.get_logger().warn(f'model load failed: {error}')
            else:
                self.get_logger().warn(f'model not found: {model_path}')
            if self.geometry is None or self.model is None:
                self.get_logger().warn('falling back to nearest selection')
                self.selection = 'nearest'

        os.makedirs(self.log_dir, exist_ok=True)
        stamp = time.strftime('%Y%m%d_%H%M%S')
        self.log_path = os.path.join(
            self.log_dir, f'run_{self.strategy}_{stamp}.csv')
        self.log_file = open(self.log_path, 'w', newline='')
        self.log_writer = csv.writer(self.log_file)
        self.log_writer.writerow([
            'wall_time', 'sim_time', 'task_id', 'event', 'state', 'distance',
            'passability', 'predicted_cost', 'score', 'blocked_time',
            'elapsed', 'note'])
        self.log_file.flush()

        self.state_pub = self.create_publisher(
            PoseStamped, '/inspection/current_task', 10)
        self.initial_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10)
        self.task_id_pub = self.create_publisher(
            String, '/inspection/current_task_id', 10)
        self.marker_pub = self.create_publisher(
            MarkerArray, '/inspection/markers', 10)
        self.evaluation_pub = self.create_publisher(
            TaskEvaluation, '/inspection/evaluation', 10)
        self.event_pub = self.create_publisher(
            String, '/inspection/event', 10)
        self.summary_pub = self.create_publisher(
            String, '/inspection/summary', 10)

        self.create_subscription(
            TaskState, '/inspection/task_state', self.on_task_state, 10)
        self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 20)
        self.create_subscription(LaserScan, '/scan', self.on_scan,
                                 qos_profile_sensor_data)

        self.inspection_checks = []
        self.check_started_ns = None
        self.last_check_frame_ns = None
        self.observed_asset = ''
        self.inspection_timeout = float(self.declare_parameter('inspection_timeout', 6.0).value)
        self.inspection_confirmations = int(self.declare_parameter(
            'inspection_confirmations', 2).value)
        self.align_gain = float(self.declare_parameter('align_gain', 1.2).value)
        self.align_max_omega = float(self.declare_parameter(
            'align_max_omega', 0.35).value)
        self.align_tolerance = float(self.declare_parameter(
            'align_tolerance', 0.04).value)
        self.align_timeout = float(self.declare_parameter('align_timeout', 6.0).value)
        self.align_settle = float(self.declare_parameter('align_settle', 0.35).value)
        self.search_after = float(self.declare_parameter('search_after', 1.8).value)
        self.search_range = float(self.declare_parameter('search_range', 0.5).value)
        self.search_timeout = float(self.declare_parameter('search_timeout', 8.0).value)
        self.search_speed = float(self.declare_parameter('search_speed', 0.30).value)
        self.visual_center_tolerance = float(self.declare_parameter(
            'visual_center_tolerance', 0.12).value)
        self.visual_gain = float(self.declare_parameter('visual_gain', 0.8).value)
        self.visual_speed = float(self.declare_parameter('visual_speed', 0.22).value)
        self.visual_timeout = float(self.declare_parameter('visual_timeout', 5.0).value)
        self.requires_inspection = any(task.asset_id for task in self.tasks)
        if self.requires_inspection:
            from cv_bridge import CvBridge
            from pyzbar.pyzbar import ZBarSymbol, decode
            from sensor_msgs.msg import Image

            self.led_pub = self.create_publisher(ColorRGBA, '/inspection/led', 1)
            self.indicator = Indicator()
            self.led_timer = self.create_timer(0.2, self.publish_led)
            self.bridge = CvBridge()
            self.decode_qr = partial(decode, symbols=[ZBarSymbol.QRCODE])
            image_topic = str(self.declare_parameter(
                'inspection_image_topic', '/inspection/camera/image_raw').value)
            self.create_subscription(Image, image_topic, self.on_inspection_image,
                                     qos_profile_sensor_data)
            self.create_subscription(String, '/inspection/scenario_event', self.on_scenario_event, 10)

        self.align_pub = self.create_publisher(Twist, '/cmd_vel_nav', 10)
        self.action_client = ActionClient(
            self, NavigateToPose, 'navigate_to_pose')
        self.reinit_client = self.create_client(
            Empty, '/reinitialize_global_localization')
        self.clear_global_client = self.create_client(
            Empty, '/global_costmap/clear_entirely_global_costmap')
        self.clear_local_client = self.create_client(
            Empty, '/local_costmap/clear_entirely_local_costmap')

        self.amcl_pose = None
        self.amcl_yaw = 0.0
        self.odom_pose = None
        self.odom_yaw = 0.0
        self.amcl_time = 0.0
        self.odom_time = 0.0
        self.align_active = False
        self.align_task = None
        self.align_mode = None
        self.align_started = 0.0
        self.align_last_error = 0.0
        self.align_zero_until = 0.0
        self.search_done = False
        self.search_start_yaw = 0.0
        self.search_stage = 0
        self.visual_error_x = 0.0
        self.verify_count = 0
        self.latest_state = None
        self.latest_state_time = 0.0
        self.active_task = None
        self.task_start = 0.0
        self.goal_handle = None
        self.goal_request_id = 0
        self.goal_pending = False
        self.cancelling = False
        self.finished = False
        self.start_time = None
        self.run_start = None
        self.travel_distance = 0.0
        self.last_odom_xy = None
        self.switch_count = 0
        self.recovered_count = 0
        self.blocked_events = 0
        self.reject_count = 0
        self.retry_after = 0.0
        self.started = False
        self.last_scan_time = None
        self.sensor_hold = False
        self.localization_hold = False
        self.pose_ok_since = None
        self.last_reinit = 0.0

        self.dqn = None
        self.dqn_failure = None
        if strategy == 'dqn':
            try:
                from inspection_scheduler.dqn_runtime import DqnRuntime
                if self.switching != 'dqn' or self.selection != 'dqn':
                    raise ValueError('dqn requires both policy decisions')
                path = self.declare_parameter(
                    'dqn_weights', os.path.join(os.path.dirname(model_path), 'dueling_ddqn.npz'))
                self.dqn = DqnRuntime(self, path.value)
            except Exception as error:
                self.fallback(error)

        self.timer = self.create_timer(0.25, self.control_loop)
        self.align_timer = self.create_timer(0.05, self.align_step)
        self.marker_timer = self.create_timer(1.0, self.publish_markers)
        self.get_logger().info(
            f'strategy={self.strategy} switching={self.switching} '
            f'selection={self.selection} log={self.log_path}')

    def fallback(self, error):
        """Retire the neural policy for this run and make fallback visible in logs."""
        paused = self.dqn is not None and self.dqn.paused
        self.dqn = None
        self.dqn_failure = str(error)
        self.switching = 'adaptive'
        self.selection = 'learned' if self.model and self.geometry else 'nearest'
        self.get_logger().error(
            f'\033[1;31m[DQN FALLBACK] DQN 已降级为 {self.selection}，继续执行巡检: {error}\033[0m')
        self.log_event(self.active_task, 'dqn_fallback', str(error))
        if paused and self.active_task is not None:
            self.active_task.state = 'pending'
            self.active_task = None
            self.latest_state = None
            self.retry_after = self.now_seconds() + 1.

    def now_seconds(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_amcl(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.amcl_pose = (p.x, p.y, p.z)
        self.amcl_yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.amcl_time = self.now_seconds()

    def on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.odom_pose = (p.x, p.y, p.z)
        self.odom_yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.odom_time = self.now_seconds()
        if self.last_odom_xy is not None:
            self.travel_distance += math.hypot(
                p.x - self.last_odom_xy[0], p.y - self.last_odom_xy[1])
        self.last_odom_xy = (p.x, p.y)

    def on_scan(self, msg):
        self.last_scan_time = self.now_seconds()
        if self.dqn is not None and not self.finished:
            try:
                self.dqn.scan(msg, self.last_scan_time)
            except Exception as error:
                self.fallback(error)

    def scan_fresh(self, now):
        if self.last_scan_time is None:
            return True
        return now - self.last_scan_time < self.scan_timeout

    def enter_sensor_hold(self, now):
        self.stop_alignment()
        if self.dqn is not None:
            self.dqn.reset()
        self.sensor_hold = True
        task = self.active_task
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        if task is not None:
            task.state = 'pending'
            self.log_event(task, 'sensor_lost', 'laser data stale')
        else:
            self.log_event(None, 'sensor_lost', 'laser data stale')
        self.active_task = None
        self.goal_handle = None
        self.latest_state = None
        self.check_started_ns = None

    def amcl_blocked(self):
        if self.geometry is None or self.amcl_pose is None:
            return False
        if self.now_seconds() - self.amcl_time >= 3.0:
            return False
        row, col = self.geometry.to_pixel(self.amcl_pose[0], self.amcl_pose[1])
        if not self.geometry.inside(row, col):
            return True
        if self.geometry.occupied[row, col]:
            return True
        component = self.geometry.free_component(
            (self.amcl_pose[0], self.amcl_pose[1]))
        if self.task_component > 0 and component != self.task_component:
            return True
        if (self.odom_pose is not None
                and self.now_seconds() - self.odom_time < 1.0
                and math.hypot(self.amcl_pose[0] - self.odom_pose[0],
                               self.amcl_pose[1] - self.odom_pose[1]) > 0.8):
            return True
        return False

    def publish_odom_reset(self):
        if self.odom_pose is None:
            return False
        message = PoseWithCovarianceStamped()
        message.header.frame_id = 'map'
        message.header.stamp = self.get_clock().now().to_msg()
        message.pose.pose.position.x = self.odom_pose[0]
        message.pose.pose.position.y = self.odom_pose[1]
        message.pose.pose.position.z = 0.0
        qx, qy, qz, qw = yaw_to_quaternion(self.odom_yaw)
        message.pose.pose.orientation.x = qx
        message.pose.pose.orientation.y = qy
        message.pose.pose.orientation.z = qz
        message.pose.pose.orientation.w = qw
        covariance = [0.0] * 36
        covariance[0] = 0.02
        covariance[7] = 0.02
        covariance[35] = 0.01
        message.pose.covariance = covariance
        self.initial_pose_pub.publish(message)
        return True

    def enter_localization_hold(self, now):
        self.stop_alignment()
        if self.dqn is not None:
            self.dqn.reset()
        self.localization_hold = True
        self.pose_ok_since = None
        self.last_reinit = 0.0
        task = self.active_task
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        note = f'amcl=({self.amcl_pose[0]:.2f}, {self.amcl_pose[1]:.2f})'
        if task is not None:
            task.state = 'pending'
            self.log_event(task, 'localization_lost', note)
        else:
            self.log_event(None, 'localization_lost', note)
        self.active_task = None
        self.goal_handle = None
        self.latest_state = None
        self.check_started_ns = None

    def clear_costmaps(self):
        request = Empty.Request()
        for client in (self.clear_global_client, self.clear_local_client):
            if client.service_is_ready():
                client.call_async(request)

    def retire_task(self, task, reason):
        if task.recoveries < self.recovery_rounds:
            task.recoveries += 1
            task.state = 'deferred'
            task.attempts = 0
            task.defer_until = self.now_seconds() + self.recovery_cooldown
            self.log_event(task, 'recover_scheduled', reason)
        else:
            task.state = 'failed'
            self.log_event(task, 'fail', reason)

    @property
    def current_pose(self):
        if self.amcl_pose is not None and \
                self.now_seconds() - self.amcl_time < 3.0:
            return self.amcl_pose
        return self.odom_pose

    def current_yaw(self):
        now = self.now_seconds()
        if self.odom_pose is not None and now - self.odom_time < 1.0:
            return self.odom_yaw
        if self.amcl_pose is not None and now - self.amcl_time < 3.0:
            return self.amcl_yaw
        return None

    def publish_align_velocity(self, angular=0.0):
        command = Twist()
        command.angular.z = float(angular)
        self.align_pub.publish(command)

    def stop_alignment(self):
        if not self.align_active and self.align_task is None:
            return
        self.align_active = False
        self.align_task = None
        self.align_mode = None
        self.publish_align_velocity(0.0)
        self.align_zero_until = self.now_seconds() + self.align_settle

    def begin_inspection_check(self, task):
        self.align_active = False
        self.align_task = None
        self.align_zero_until = self.now_seconds() + self.align_settle
        self.check_started_ns = self.get_clock().now().nanoseconds
        self.last_check_frame_ns = None
        self.observed_asset = ''
        self.verify_count = 0
        task.state = 'checking'

    def start_alignment(self, task):
        task.state = 'aligning'
        self.search_done = False
        self.log_event(task, 'at_station', f'waiting for asset {task.asset_id}')
        yaw = self.current_yaw()
        if yaw is None:
            self.log_event(task, 'align_done', 'no pose, start check')
            self.begin_inspection_check(task)
            return
        error = angle_diff(task.yaw, yaw)
        self.align_last_error = error
        if abs(error) <= self.align_tolerance:
            self.log_event(task, 'align_done', f'err={error:.3f} elapsed=0.00')
            self.begin_inspection_check(task)
            return
        self.align_task = task
        self.align_mode = 'coarse'
        self.align_active = True
        self.align_started = self.now_seconds()
        self.log_event(task, 'align_start',
                       f'err={error:.3f} yaw={yaw:.2f} target={task.yaw:.2f}')
        self.publish_align_velocity(0.0)

    def finish_alignment(self, task, reason):
        elapsed = self.now_seconds() - self.align_started
        error = self.align_last_error
        self.stop_alignment()
        if task is not self.active_task:
            return
        self.begin_inspection_check(task)
        self.log_event(task, 'align_done',
                       f'{reason} err={error:.3f} elapsed={elapsed:.2f}')

    def start_search(self, task):
        yaw = self.current_yaw()
        self.check_started_ns = None
        self.search_done = True
        self.search_start_yaw = yaw if yaw is not None else task.yaw
        self.search_stage = 0
        self.align_task = task
        self.align_mode = 'search'
        self.align_active = True
        self.align_started = self.now_seconds()
        self.align_last_error = 0.0
        task.state = 'aligning'
        self.log_event(task, 'align_search',
                       f'start={self.search_start_yaw:.2f} range={self.search_range:.2f}')
        self.publish_align_velocity(0.0)

    def start_visual_align(self, task, error_x):
        self.check_started_ns = None
        self.last_check_frame_ns = None
        self.verify_count = 0
        self.visual_error_x = error_x
        self.align_task = task
        self.align_mode = 'visual'
        self.align_active = True
        self.align_started = self.now_seconds()
        task.state = 'aligning'
        self.log_event(task, 'align_visual', f'err_x={error_x:.3f}')
        self.publish_align_velocity(0.0)

    def finish_visual_align(self, task, reason):
        elapsed = self.now_seconds() - self.align_started
        error_x = self.visual_error_x
        self.stop_alignment()
        if task is not self.active_task:
            return
        self.begin_inspection_check(task)
        self.log_event(task, 'align_done',
                       f'{reason} err_x={error_x:.3f} elapsed={elapsed:.2f}')

    def finish_search_miss(self, task, reason):
        elapsed = self.now_seconds() - self.align_started
        self.stop_alignment()
        if task is not self.active_task:
            return
        status = 'wrong_tag' if self.observed_asset else 'no_tag'
        self.record_inspection(task, status)
        self.fail_or_retry(task, f'inspection {status} ({reason}, {elapsed:.1f}s)')

    def align_step(self):
        now = self.now_seconds()
        if not self.align_active:
            if now < self.align_zero_until:
                self.publish_align_velocity(0.0)
            return
        task = self.align_task
        if task is None or task is not self.active_task:
            self.stop_alignment()
            return
        if self.align_mode == 'visual':
            timeout = self.visual_timeout
        elif self.align_mode == 'search':
            timeout = self.search_timeout
        else:
            timeout = self.align_timeout
        if now - self.align_started > timeout:
            if self.align_mode == 'search':
                self.finish_search_miss(task, 'search timeout')
            elif self.align_mode == 'visual':
                self.finish_visual_align(task, 'visual_timeout')
            else:
                self.finish_alignment(task, 'timeout')
            return
        if self.align_mode == 'visual':
            if abs(self.visual_error_x) <= self.visual_center_tolerance:
                self.finish_visual_align(task, 'visual_centered')
                return
            omega = max(-self.visual_speed,
                        min(self.visual_speed,
                            -self.visual_gain * self.visual_error_x))
            self.publish_align_velocity(omega)
            return
        yaw = self.current_yaw()
        if yaw is None:
            if self.align_mode == 'search':
                self.finish_search_miss(task, 'no pose')
            else:
                self.finish_alignment(task, 'no_pose')
            return
        if self.align_mode == 'search':
            target = self.search_start_yaw + (
                self.search_range if self.search_stage == 0 else -self.search_range)
            error = angle_diff(target, yaw)
            if abs(error) <= self.align_tolerance:
                if self.search_stage == 0:
                    self.search_stage = 1
                    target = self.search_start_yaw - self.search_range
                    error = angle_diff(target, yaw)
                else:
                    self.finish_search_miss(task, 'sweep complete')
                    return
            self.align_last_error = angle_diff(task.yaw, yaw)
            omega = max(-self.search_speed, min(self.search_speed, self.align_gain * error))
            self.publish_align_velocity(omega)
            return
        error = angle_diff(task.yaw, yaw)
        self.align_last_error = error
        if abs(error) <= self.align_tolerance:
            self.finish_alignment(task, 'ok')
            return
        omega = max(-self.align_max_omega,
                    min(self.align_max_omega, self.align_gain * error))
        self.publish_align_velocity(omega)

    def on_task_state(self, msg):
        if self.active_task is not None and msg.task_id != self.active_task.task_id:
            return
        self.latest_state = msg
        self.latest_state_time = self.now_seconds()

    def qr_center_error(self, decoded, width):
        rect = getattr(decoded, 'rect', None)
        if rect is None or width <= 0:
            return 0.0
        center = rect.left + rect.width / 2.0
        return float((center - width / 2.0) / (width / 2.0))

    def on_inspection_image(self, message):
        locating = self.align_active and self.align_mode in ('search', 'visual')
        if self.check_started_ns is None and not locating:
            return
        stamp = message.header.stamp
        frame_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if self.check_started_ns is not None and frame_ns <= self.check_started_ns:
            return
        interval = 150_000_000 if locating else 300_000_000
        if (self.last_check_frame_ns is not None
                and frame_ns - self.last_check_frame_ns < interval):
            return
        if (self.check_started_ns is not None
                and self.now_seconds() >= self.check_started_ns / 1e9 + self.inspection_timeout):
            return
        self.last_check_frame_ns = frame_ns

        from cv_bridge import CvBridgeError

        try:
            image = self.bridge.imgmsg_to_cv2(message, desired_encoding='mono8')
        except CvBridgeError as error:
            self.get_logger().debug(f'camera frame conversion failed: {error}')
            return
        task = self.active_task
        if task is None:
            return
        decoded = self.decode_qr(image)
        codes = [result.data.decode('utf-8', errors='replace')
                 for result in decoded]
        target = next((result for result in decoded
                       if result.data.decode('utf-8', errors='replace')
                       == task.asset_id), None)
        if locating:
            if self.align_mode == 'search':
                if target is not None:
                    error_x = self.qr_center_error(target, image.shape[1])
                    self.start_visual_align(task, error_x)
            elif self.align_mode == 'visual' and target is not None:
                self.visual_error_x = self.qr_center_error(target, image.shape[1])
            return
        if target is not None:
            error_x = self.qr_center_error(target, image.shape[1])
            if abs(error_x) > self.visual_center_tolerance:
                self.start_visual_align(task, error_x)
                return
            self.verify_count += 1
            if self.verify_count >= self.inspection_confirmations:
                self.observed_asset = task.asset_id
                self.record_inspection(task, 'verified')
                self.complete_task(task)
        elif codes:
            self.observed_asset = codes[0]
            self.verify_count = 0
        else:
            self.verify_count = 0

    def on_scenario_event(self, message):
        if self.finished:
            return
        try:
            payload = json.loads(message.data)
        except json.JSONDecodeError:
            return
        if isinstance(payload, dict) and payload.get('event') in ('blocked', 'cleared'):
            self.log_event(None, f"scenario_{payload['event']}", message.data)
            if payload['event'] == 'cleared' and not self.finished:
                self.clear_costmaps()
                revived = []
                for task in self.tasks:
                    if task.state == 'failed':
                        task.state = 'deferred'
                        task.attempts = 0
                        task.recoveries = 0
                        task.defer_until = self.now_seconds() + 5.0
                        revived.append(task.task_id)
                if revived:
                    self.log_event(None, 'revive', 'cleared: ' + ','.join(revived))

    def record_inspection(self, task, status):
        record = {
            'task_id': task.task_id,
            'station': task.name,
            'expected_asset_id': task.asset_id,
            'observed_asset_id': self.observed_asset or None,
            'attempt': task.attempts + 1,
            'status': status,
            'recorded_at': datetime.now(timezone.utc).isoformat(timespec='seconds'),
            'sim_time': round(self.now_seconds(), 2),
        }
        self.inspection_checks.append(record)
        self.log_event(task, f'inspection_{status}', json.dumps(record))
        self.check_started_ns = None

    def log_event(self, task, event, note='', score=None, passability=None,
                  predicted_cost=None):
        state = self.latest_state
        distance = float(state.distance_to_goal) if state else 0.0
        blocked = float(state.blocked_time) if state else 0.0
        elapsed = self.now_seconds() - self.task_start if self.active_task else 0.0
        self.log_writer.writerow([
            f'{time.time():.2f}', f'{self.now_seconds():.2f}',
            task.task_id if task else '-', event,
            task.state if task else '-', f'{distance:.3f}',
            '' if passability is None else f'{passability:.4f}',
            '' if predicted_cost is None else f'{predicted_cost:.2f}',
            '' if score is None else f'{score:.4f}',
            f'{blocked:.2f}', f'{elapsed:.2f}', note])
        self.log_file.flush()
        payload = {
            'event': event, 'task': task.task_id if task else '',
            'state': task.state if task else '', 'note': note,
            'blocked_time': round(blocked, 2), 'elapsed': round(elapsed, 2),
        }
        message = String()
        message.data = json.dumps(payload)
        self.event_pub.publish(message)
        if self.requires_inspection:
            self.indicator.event(event, self.now_seconds())
        self.get_logger().info(
            f'[{event}] {task.task_id if task else "-"} {note}')

    def publish_led(self):
        now = self.now_seconds()
        state = self.latest_state if now - self.latest_state_time < 1.5 else None
        rgb = self.indicator.color(
            now, state, self.active_task, self.check_started_ns is not None,
            self.finished, all(t.state == 'done' for t in self.tasks),
            self.sensor_hold or self.localization_hold)
        if (self.dqn is not None and self.active_task is not None
                and self.check_started_ns is None and not self.finished):
            if self.dqn.action == 0:
                rgb = (1., .75, 0.)
            elif self.dqn.action == 1:
                rgb = (1., .23, 0.)
        color = ColorRGBA(r=rgb[0], g=rgb[1], b=rgb[2], a=1.0)
        self.led_pub.publish(color)
        ring = Marker()
        ring.header.frame_id = 'base_link'
        ring.frame_locked = True
        ring.ns = 'chassis_led'
        ring.type = Marker.CYLINDER
        ring.pose.orientation.w = 1.0
        ring.pose.position.z = 0.124
        ring.scale.x = ring.scale.y = 0.442
        ring.scale.z = 0.012
        ring.color = color
        self.marker_pub.publish(MarkerArray(markers=[ring]))

    def publish_markers(self):
        markers = MarkerArray()
        for index, task in enumerate(self.tasks):
            color = STATE_COLORS.get(task.state, (1.0, 1.0, 1.0))
            sphere = Marker()
            sphere.header.frame_id = 'map'
            sphere.header.stamp = self.get_clock().now().to_msg()
            sphere.ns = 'tasks'
            sphere.id = index
            sphere.type = Marker.CYLINDER
            sphere.action = Marker.ADD
            sphere.pose.position.x = task.x
            sphere.pose.position.y = task.y
            sphere.pose.position.z = 0.15
            sphere.pose.orientation.w = 1.0
            sphere.scale.x = 0.45
            sphere.scale.y = 0.45
            sphere.scale.z = 0.3
            sphere.color.r = color[0]
            sphere.color.g = color[1]
            sphere.color.b = color[2]
            sphere.color.a = 0.9
            markers.markers.append(sphere)

            label = Marker()
            label.header = sphere.header
            label.ns = 'labels'
            label.id = 100 + index
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose.position.x = task.x
            label.pose.position.y = task.y
            label.pose.position.z = 0.9
            label.pose.orientation.w = 1.0
            label.scale.z = 0.45
            label.color.r = 1.0
            label.color.g = 1.0
            label.color.b = 1.0
            label.color.a = 1.0
            detail = task.state
            if task.last_score is not None:
                detail += f' s={task.last_score:.2f}'
            asset = f' {task.asset_id}' if task.asset_id else ''
            label.text = f'{task.task_id}{asset} {detail}'
            markers.markers.append(label)
        self.marker_pub.publish(markers)

    def control_loop(self):
        if self.finished:
            return
        now = self.now_seconds()
        if not self.started:
            if not getattr(self.get_clock(), 'ros_time_is_active', False):
                return
            if self.run_start is None:
                self.run_start = now
                return
            if now - self.run_start < self.start_delay:
                return
            if not self.action_client.server_is_ready():
                return
            self.started = True
            self.start_run()
            return

        if self.sensor_hold:
            if self.scan_fresh(now):
                self.sensor_hold = False
                self.log_event(None, 'sensor_recovered', 'laser data back')
                self.retry_after = now + 1.0
            return
        if not self.scan_fresh(now):
            self.enter_sensor_hold(now)
            return

        if self.localization_hold:
            if self.amcl_blocked():
                self.pose_ok_since = None
                if now - self.last_reinit > 2.0:
                    self.last_reinit = now
                    if not self.publish_odom_reset():
                        if self.reinit_client.service_is_ready():
                            self.reinit_client.call_async(Empty.Request())
            else:
                if self.pose_ok_since is None:
                    self.pose_ok_since = now
                elif now - self.pose_ok_since > 1.0:
                    self.localization_hold = False
                    self.log_event(None, 'localization_recovered',
                                   'amcl back in free space')
                    self.retry_after = now + 1.0
            return
        if self.amcl_blocked():
            pending_left = any(task.state in ('pending', 'deferred')
                               for task in self.tasks)
            if self.active_task is not None or pending_left:
                self.enter_localization_hold(now)
                return

        if self.active_task is None:
            if now < self.retry_after:
                return
            if not self.choose_and_send():
                self.finish_run()
            return

        task = self.active_task
        if self.check_started_ns is not None:
            elapsed = now - self.check_started_ns / 1e9
            if elapsed >= self.inspection_timeout:
                status = 'wrong_tag' if self.observed_asset else 'no_tag'
                if status == 'no_tag' and not self.search_done:
                    self.start_search(task)
                    return
                self.record_inspection(task, status)
                self.fail_or_retry(task, f'inspection {status}')
            elif (not self.search_done and elapsed >= self.search_after
                  and self.verify_count == 0):
                self.start_search(task)
            return
        if self.align_active:
            return
        if self.dqn is not None:
            try:
                self.dqn.tick(task, now)
            except Exception as error:
                self.fallback(error)
            return
        elapsed = now - self.task_start
        state = self.latest_state
        fresh = state is not None and (now - self.latest_state_time) < 1.5
        blocked = float(state.blocked_time) if fresh else 0.0
        sustained = bool(state.sustained_block) if fresh else False
        task.blocked_total = max(task.blocked_total, blocked)

        if self.switching == 'none':
            if elapsed > self.goal_timeout:
                self.fail_or_retry(task, 'goal timeout without switching')
            return

        threshold = self.timeout_switch
        if self.switching == 'adaptive':
            priority_factor = 1.0 + 0.35 * task.priority
            attempt_factor = 1.0 if task.attempts == 0 else 0.65
            threshold = self.adaptive_base * priority_factor * attempt_factor

        if sustained and blocked >= threshold:
            self.blocked_events += 1
            self.suspend_task(task, f'blocked {blocked:.1f}s >= {threshold:.1f}s')
            return

        if elapsed > self.goal_timeout:
            self.fail_or_retry(task, 'goal timeout')

    def start_run(self):
        if self.switching == 'none' and self.selection == 'order':
            self.get_logger().info('fixed order baseline started')
        self.start_time = self.now_seconds()
        self.log_event(None, 'run_start', f'{self.strategy}')
        self.choose_and_send()

    def evaluation_for(self, task):
        position = self.current_pose[:2] if self.current_pose is not None else (0.0, 0.0)
        distance = math.hypot(task.x - position[0], task.y - position[1])
        prediction = features = None
        if self.geometry is not None:
            try:
                features = self.geometry.features(position, task.position)
                if self.model is not None and features is not None:
                    prediction = self.model.predict(features)
            except Exception as error:
                self.get_logger().warn(f'feature extraction failed: {error}')
        if prediction is None:
            predicted_cost = distance * 2.0
            passability = 0.5
        else:
            predicted_cost = prediction['predicted_cost']
            passability = prediction['passability']
        score = 0.0
        if self.selection == 'learned':
            score = (self.w_priority * task.priority
                     - self.w_cost * predicted_cost
                     - self.w_distance * distance)
            if task.attempts > 0:
                score -= self.deferred_penalty
        elif self.selection == 'nearest':
            score = -distance
        return distance, passability, predicted_cost, score, features

    def choose_and_send(self):
        now = self.now_seconds()
        remaining = [task for task in self.tasks
                     if task.state in ('pending', 'deferred')
                     and task.attempts <= self.max_attempts]
        if not remaining:
            return False
        candidates = [task for task in remaining if now >= task.defer_until]
        if not candidates:
            return True
        if self.dqn is not None:
            try:
                chosen = self.dqn.select(candidates)
            except Exception as error:
                self.fallback(error)
                return self.choose_and_send()
            self.log_event(chosen, 'select', 'masked Dueling Double DQN')
        elif self.selection == 'order':
            pending = [task for task in candidates if task.state == 'pending']
            ordered = pending if pending else candidates
            chosen = ordered[0]
        else:
            scored = []
            for task in candidates:
                distance, passability, predicted_cost, score, _ = self.evaluation_for(task)
                task.last_score = score
                task.last_passability = passability
                scored.append((score, task, distance, passability, predicted_cost))
                evaluation = TaskEvaluation()
                evaluation.header.stamp = self.get_clock().now().to_msg()
                evaluation.header.frame_id = 'map'
                evaluation.task_id = task.task_id
                evaluation.distance = float(distance)
                evaluation.priority = float(task.priority)
                evaluation.passability = float(passability)
                evaluation.predicted_cost = float(predicted_cost)
                evaluation.score = float(score)
                self.evaluation_pub.publish(evaluation)
            scored.sort(key=lambda item: item[0], reverse=True)
            chosen = scored[0][1]
            detail = ', '.join(
                f'{item[1].task_id}:{item[0]:.2f}' for item in scored)
            self.log_event(chosen, 'select', detail, score=scored[0][0],
                           passability=scored[0][3],
                           predicted_cost=scored[0][4])
        if chosen.attempts > 0 or chosen.was_suspended:
            self.clear_costmaps()
        self.send_goal(chosen)
        return True

    def send_goal(self, task, resume=False):
        if self.dqn is not None:
            try:
                self.dqn.start(task, resume)
            except Exception as error:
                self.fallback(error)
        task.state = 'active'
        self.active_task = task
        if not resume:
            self.task_start = self.now_seconds()
        self.cancelling = False
        self.goal_pending = True
        self.goal_request_id += 1
        request_id = self.goal_request_id
        self.latest_state = None

        message = PoseStamped()
        message.header.frame_id = 'map'
        message.header.stamp = self.get_clock().now().to_msg()
        message.pose.position.x = task.x
        message.pose.position.y = task.y
        message.pose.position.z = 0.0
        qx, qy, qz, qw = yaw_to_quaternion(task.yaw)
        message.pose.orientation.x = qx
        message.pose.orientation.y = qy
        message.pose.orientation.z = qz
        message.pose.orientation.w = qw
        identifier = String()
        identifier.data = task.task_id
        self.task_id_pub.publish(identifier)
        self.state_pub.publish(message)

        goal = NavigateToPose.Goal()
        goal.pose = message
        future = self.action_client.send_goal_async(goal)
        future.add_done_callback(lambda response: self.on_goal_response(response, task, request_id))
        self.log_event(task, 'send_goal',
                       f'priority={task.priority:.2f} attempt={task.attempts}')

    def on_goal_response(self, future, task, request_id):
        try:
            handle = future.result()
        except Exception as error:
            self.get_logger().warn(f'goal response failed: {error}')
            handle = None
        if task is not self.active_task or request_id != self.goal_request_id:
            if handle is not None and handle.accepted:
                handle.cancel_goal_async()
            return
        if handle is None or not handle.accepted:
            self.reject_count += 1
            self.active_task = None
            self.goal_handle = None
            self.latest_state = None
            if self.reject_count <= 8:
                task.state = 'pending'
                self.retry_after = self.now_seconds() + 3.0
                self.log_event(task, 'rejected', 'goal rejected, retry later')
            else:
                self.fail_or_retry(task, 'goal rejected repeatedly')
            return
        self.reject_count = 0
        self.goal_handle = handle
        self.goal_pending = False
        handle.get_result_async().add_done_callback(
            lambda result: self.on_result(result, task, request_id))

    def suspend_task(self, task, reason):
        self.stop_alignment()
        self.switch_count += 1
        self.cancelling = True
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        task.state = 'deferred'
        task.was_suspended = True
        task.attempts += 1
        task.defer_until = self.now_seconds() + self.defer_cooldown
        self.log_event(task, 'suspend', reason)
        if task.attempts > self.max_attempts:
            self.retire_task(task, 'suspended too many times')
        self.active_task = None
        self.goal_handle = None
        self.latest_state = None
        self.retry_after = self.now_seconds() + 1.5

    def fail_or_retry(self, task, reason):
        self.stop_alignment()
        if 'nav status' in reason:
            self.clear_costmaps()
        task.attempts += 1
        if task.attempts <= self.max_attempts:
            task.state = 'deferred' if self.switching != 'none' else 'pending'
            task.defer_until = self.now_seconds() + self.defer_cooldown
            self.log_event(task, 'retry', reason)
        else:
            self.retire_task(task, reason)
        self.retry_after = self.now_seconds() + 2.0
        self.active_task = None
        self.goal_handle = None
        self.latest_state = None

    def complete_task(self, task):
        self.stop_alignment()
        task.state = 'done'
        if (task.was_suspended if task.asset_id else task.attempts > 0):
            self.recovered_count += 1
            self.log_event(task, 'recovered', 'deferred task completed')
        else:
            self.log_event(task, 'arrive', 'task completed')
        self.active_task = None
        self.goal_handle = None
        self.latest_state = None

    def on_result(self, future, task, request_id):
        if task is not self.active_task or request_id != self.goal_request_id:
            return
        try:
            result = future.result()
            status = result.status
        except Exception:
            status = GoalStatus.STATUS_ABORTED
        if self.dqn is not None and self.dqn.result(task, status):
            return
        if status == GoalStatus.STATUS_SUCCEEDED:
            if task.asset_id:
                self.goal_handle = None
                self.check_started_ns = None
                self.last_check_frame_ns = None
                self.observed_asset = ''
                self.verify_count = 0
                self.start_alignment(task)
            else:
                self.complete_task(task)
        else:
            self.fail_or_retry(task, f'nav status {status}')

    def finish_run(self):
        if self.finished:
            return
        self.stop_alignment()
        self.finished = True
        duration = self.now_seconds() - (self.start_time or self.run_start)
        done = [task.task_id for task in self.tasks if task.state == 'done']
        failed = [task.task_id for task in self.tasks if task.state == 'failed']
        summary = {
            'strategy': self.strategy,
            'switching': self.switching,
            'selection': self.selection,
            'completed': len(done),
            'total': len(self.tasks),
            'failed': failed,
            'duration': round(duration, 2),
            'distance': round(self.travel_distance, 2),
            'switches': self.switch_count,
            'recovered': self.recovered_count,
            'blocked_events': self.blocked_events,
            'log': self.log_path,
        }
        if self.strategy == 'dqn':
            summary['dqn_fallback'] = self.dqn_failure
            summary['dqn_degraded'] = bool(self.dqn_failure)
            summary['dqn_status'] = 'DQN_FALLBACK' if self.dqn_failure else 'DQN_ACTIVE'
            summary['decisions'] = self.dqn.counts if self.dqn is not None else {}
        if self.requires_inspection:
            summary['inspection_checks'] = self.inspection_checks
        message = String()
        message.data = json.dumps(summary)
        self.summary_pub.publish(message)
        with open(self.log_path.replace('.csv', '_summary.json'), 'w') as handle:
            json.dump(summary, handle, indent=2)
        self.log_event(None, 'run_end', json.dumps(summary))
        self.log_file.close()
        if self.dqn_failure:
            self.get_logger().error(
                f'\033[1;31m[DQN FALLBACK] 本次运行已降级为 {self.selection}，摘要状态=DQN_FALLBACK: '
                f'{self.dqn_failure}\033[0m')
        self.get_logger().info(f'run finished: {summary}')


def main():
    rclpy.init()
    node = InspectionScheduler()
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
