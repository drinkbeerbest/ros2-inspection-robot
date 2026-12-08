import csv
import math
import os
import random
import sys

import rclpy
from action_msgs.msg import GoalStatus
from gazebo_msgs.srv import DeleteEntity, SetEntityState, SpawnEntity
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node

from inspection_scheduler.map_features import FEATURE_NAMES, MapGeometry
from inspection_scheduler.tasks import load_task_config


class DatasetCollector(Node):

    def __init__(self):
        super().__init__('dataset_collector')
        self.map_yaml = self.declare_parameter('map_yaml', '').value
        self.output_csv = self.declare_parameter(
            'output_csv', '/tmp/nav_dataset.csv').value
        self.trials = int(self.declare_parameter('trials', 18).value)
        self.timeout = float(self.declare_parameter('timeout', 90.0).value)
        self.obstacle_prob = float(self.declare_parameter(
            'obstacle_prob', 0.45).value)
        self.seed = int(self.declare_parameter('seed', 11).value)
        self.task_config = self.declare_parameter('task_config', '').value

        self.min_goal_clearance = float(self.declare_parameter(
            'min_goal_clearance', 0.65).value)
        self.min_goal_distance = float(self.declare_parameter(
            'min_goal_distance', 1.8).value)
        self.max_goal_distance = float(self.declare_parameter(
            'max_goal_distance', 10.0).value)

        self.random = random.Random(self.seed)
        self.geometry = MapGeometry(self.map_yaml)
        free_rows, free_cols = (self.geometry.passable & (self.geometry.clearance >= self.min_goal_clearance)).nonzero()
        self.sample_cells = list(zip(free_rows.tolist(), free_cols.tolist()))
        self.anchors = []
        if self.task_config and os.path.exists(self.task_config):
            tasks, _ = load_task_config(self.task_config)
            self.anchors = [task.position for task in tasks]

        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.spawn_client = self.create_client(SpawnEntity, '/spawn_entity')
        self.delete_client = self.create_client(DeleteEntity, '/delete_entity')
        self.state_client = self.create_client(
            SetEntityState, '/gazebo/set_entity_state')
        self.initial_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10)
        self.reset_x = float(self.declare_parameter('reset_x', 0.0).value)
        self.reset_y = float(self.declare_parameter('reset_y', 4.2).value)
        self.reset_yaw = float(self.declare_parameter('reset_yaw', 0.0).value)
        self.reset_time = 0.0
        self.reset_enabled = bool(self.declare_parameter(
            'reset_enabled', False).value)
        self.goal_handle = None

        self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self.on_pose, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 20)
        self.amcl_pose = None
        self.odom_pose = None
        self.amcl_time = 0.0
        self.state = 'reset' if self.reset_enabled else 'waiting'
        self.trial = 0
        self.goal = None
        self.features = None
        self.start_pose = None
        self.goal_time = 0.0
        self.blocker = None
        self.rows = []
        self.rejected = 0

        os.makedirs(os.path.dirname(self.output_csv), exist_ok=True)
        self.fieldnames = FEATURE_NAMES + [
            'travel_time', 'status', 'start_x', 'start_y', 'goal_x', 'goal_y']
        self.csv_file = open(self.output_csv, 'w', newline='')
        self.csv_writer = csv.DictWriter(
            self.csv_file, fieldnames=self.fieldnames)
        self.csv_writer.writeheader()
        self.csv_file.flush()
        self.timer = self.create_timer(0.2, self.step)
        self.get_logger().info(
            f'collecting {self.trials} trials into {self.output_csv}')

    def on_pose(self, msg):
        p = msg.pose.pose.position
        self.amcl_pose = (p.x, p.y)
        self.amcl_time = self.now()

    def on_odom(self, msg):
        p = msg.pose.pose.position
        self.odom_pose = (p.x, p.y)

    @property
    def pose(self):
        if self.amcl_pose is not None and self.now() - self.amcl_time < 3.0:
            return self.amcl_pose
        return self.odom_pose

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def random_goal(self):
        if self.anchors and self.random.random() < 0.30:
            candidates = list(self.anchors)
            self.random.shuffle(candidates)
            for x, y in candidates:
                if self.pose is None or math.hypot(x - self.pose[0], y - self.pose[1]) >= self.min_goal_distance:
                    return (x, y)
        if not self.sample_cells:
            return None
        for _ in range(200):
            row, col = self.random.choice(self.sample_cells)
            x, y = self.geometry.to_world(row, col)
            if self.pose is not None:
                dist = math.hypot(x - self.pose[0], y - self.pose[1])
                if dist < self.min_goal_distance or dist > self.max_goal_distance:
                    continue
            return (x, y)
        return None

    def spawn_blocker(self):
        if self.pose is None or self.goal is None:
            return False
        for _ in range(40):
            ratio = self.random.uniform(0.35, 0.75)
            x = self.pose[0] + ratio * (self.goal[0] - self.pose[0])
            y = self.pose[1] + ratio * (self.goal[1] - self.pose[1])
            x += self.random.uniform(-0.5, 0.5)
            y += self.random.uniform(-0.5, 0.5)
            row, col = self.geometry.to_pixel(x, y)
            if not self.geometry.inside(row, col):
                continue
            if self.geometry.clearance[row, col] < 0.55:
                continue
            name = f'dataset_blocker_{self.trial}'
            size = 0.5
            sdf = (
                '<?xml version="1.0"?><sdf version="1.6"><model name="'
                f'{name}"><static>true</static><pose>{x:.2f} {y:.2f} 0.4 0 0 0'
                '</pose><link name="link"><collision name="c"><geometry><box>'
                f'<size>{size} {size} 0.8</size></box></geometry></collision>'
                '<visual name="v"><geometry><box><size>'
                f'{size} {size} 0.8</size></box></geometry><material><script>'
                '<name>Gazebo/Orange</name></script></material></visual>'
                '</link></model></sdf>'
            )
            request = SpawnEntity.Request()
            request.name = name
            request.xml = sdf
            request.initial_pose.orientation.w = 1.0
            if not self.spawn_client.wait_for_service(timeout_sec=1.0):
                return False
            future = self.spawn_client.call_async(request)
            future.add_done_callback(lambda _: None)
            self.blocker = name
            return True
        return False

    def remove_blocker(self):
        if not self.blocker:
            return
        request = DeleteEntity.Request()
        request.name = self.blocker
        if self.delete_client.wait_for_service(timeout_sec=1.0):
            self.delete_client.call_async(request)
        self.blocker = None

    def send_goal(self):
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = self.goal[0]
        goal.pose.pose.position.y = self.goal[1]
        goal.pose.pose.orientation.w = 1.0
        self.goal_time = self.now()
        future = self.client.send_goal_async(goal)
        future.add_done_callback(self.on_goal_response)

    def reset_robot(self):
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None
        if self.state_client.wait_for_service(timeout_sec=1.0):
            request = SetEntityState.Request()
            request.state.name = 'wpb_home'
            request.state.pose.position.x = self.reset_x
            request.state.pose.position.y = self.reset_y
            request.state.pose.position.z = 0.0
            request.state.pose.orientation.z = math.sin(self.reset_yaw / 2.0)
            request.state.pose.orientation.w = math.cos(self.reset_yaw / 2.0)
            request.state.reference_frame = 'world'
            self.state_client.call_async(request)
        message = PoseWithCovarianceStamped()
        message.header.frame_id = 'map'
        message.header.stamp = self.get_clock().now().to_msg()
        message.pose.pose.position.x = self.reset_x
        message.pose.pose.position.y = self.reset_y
        message.pose.pose.orientation.z = math.sin(self.reset_yaw / 2.0)
        message.pose.pose.orientation.w = math.cos(self.reset_yaw / 2.0)
        message.pose.covariance[0] = 0.25
        message.pose.covariance[7] = 0.25
        message.pose.covariance[35] = 0.06
        self.initial_pub.publish(message)
        self.reset_time = self.now()

    def on_goal_response(self, future):
        handle = future.result()
        if handle is None or not handle.accepted:
            self.state = 'failed'
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(self.on_result)

    def on_result(self, future):
        if self.state != 'running':
            return
        status = future.result().status
        travel = self.now() - self.goal_time
        self.state = 'done' if status == GoalStatus.STATUS_SUCCEEDED else 'failed'
        self.record(travel, 'succeeded' if self.state == 'done' else f'status_{status}')

    def record(self, travel, status):
        if self.features is None or self.start_pose is None:
            return
        row = {name: self.features[name] for name in FEATURE_NAMES}
        row['travel_time'] = round(travel, 3)
        row['status'] = status
        row['start_x'] = round(self.start_pose[0], 3)
        row['start_y'] = round(self.start_pose[1], 3)
        row['goal_x'] = round(self.goal[0], 3)
        row['goal_y'] = round(self.goal[1], 3)
        self.rows.append(row)
        self.csv_writer.writerow(row)
        self.csv_file.flush()
        self.get_logger().info(
            f'trial {self.trial}: {status} time={travel:.1f}s '
            f'path={self.features["path_len"]:.2f}m')

    def step(self):
        if self.state == 'reset':
            self.reset_robot()
            self.state = 'settle'
            return

        if self.state == 'settle':
            if self.now() - self.reset_time < 2.5:
                return
            self.state = 'waiting'
            return

        if self.state == 'waiting':
            if self.pose is None:
                return
            if not self.client.server_is_ready():
                self.client.wait_for_server(timeout_sec=0.2)
                return
            if self.trial >= self.trials:
                self.finish()
                return
            self.trial += 1
            self.goal = self.random_goal()
            if self.goal is None:
                self.rejected += 1
                self.state = 'reset'
                return
            try:
                self.features = self.geometry.features(self.pose, self.goal)
            except Exception:
                self.rejected += 1
                self.state = 'reset'
                return
            if self.features.get('reachable', 1.0) < 0.5:
                self.rejected += 1
                self.state = 'reset'
                return
            if self.random.random() < self.obstacle_prob:
                self.spawn_blocker()
            self.start_pose = self.pose
            self.send_goal()
            self.state = 'running'
            return

        if self.state == 'running':
            if self.now() - self.goal_time > self.timeout:
                if self.goal_handle is not None:
                    self.goal_handle.cancel_goal_async()
                    self.goal_handle = None
                self.record(self.timeout, 'timeout')
                self.state = 'failed'
            return

        if self.state == 'done':
            self.remove_blocker()
            self.state = 'reset' if self.reset_enabled else 'waiting'
            return

        if self.state == 'failed':
            self.remove_blocker()
            self.state = 'reset'
            return

    def finish(self):
        self.csv_file.close()
        self.get_logger().info(
            f'finished {len(self.rows)} samples, rejected {self.rejected}, '
            f'saved to {self.output_csv}')
        self.timer.cancel()
        self.finished = True


def main():
    rclpy.init()
    node = DatasetCollector()
    node.finished = False
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while rclpy.ok() and not node.finished:
            executor.spin_once(timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
