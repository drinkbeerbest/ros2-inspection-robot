"""Exercise the scheduler with ROS Humble and a stand-in NavigateToPose server."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import time

import rclpy
from geometry_msgs.msg import TransformStamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from sensor_msgs.msg import LaserScan
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.task import Future
from std_msgs.msg import String
import yaml

from inspection_scheduler.dqn_policy import WAIT
from inspection_scheduler.scheduler_node import InspectionScheduler

ROOT = Path(__file__).resolve().parents[1]
BRINGUP = ROOT / 'src/inspection_bringup'


def run(folder):
    tasks = yaml.safe_load((BRINGUP / 'config/lab_tasks.yaml').read_text())
    for task in tasks['tasks']:
        task.pop('asset_id')  # This test has no camera.
    config = folder / 'tasks.yaml'
    config.write_text(yaml.safe_dump(tasks))
    model = ROOT / 'src/inspection_scheduler/models/cost_model.json'
    grid = BRINGUP / 'maps/lab_inspection.yaml'
    rclpy.init(args=['--ros-args', '-p', 'strategy:=dqn', '-p', f'task_config:={config}',
                     '-p', f'map_yaml:={grid}', '-p', f'model_path:={model}',
                     '-p', f'log_dir:={folder}'])
    server = Node('scheduling_test', use_global_arguments=False)
    scheduler = InspectionScheduler()
    scheduler.timer.cancel()
    executor = SingleThreadedExecutor()
    executor.add_node(server)
    executor.add_node(scheduler)
    goals, decisions = [], []

    async def execute(handle):
        ready = Future()
        goals.append((handle, ready))
        await ready
        if handle.is_cancel_requested:
            handle.canceled()
        else:
            handle.succeed()
        return NavigateToPose.Result()

    async def plan(handle):
        result = ComputePathToPose.Result()
        result.path.header.frame_id = 'map'
        result.path.poses = [handle.request.goal]
        handle.succeed()
        return result

    planner = ActionServer(server, ComputePathToPose, 'compute_path_to_pose', plan)
    action = ActionServer(server, NavigateToPose, 'navigate_to_pose', execute,
                          cancel_callback=lambda _: CancelResponse.ACCEPT,
                          callback_group=ReentrantCallbackGroup())
    server.create_subscription(String, '/inspection/decision',
                               lambda msg: decisions.append(json.loads(msg.data)), 10)

    def until(condition):
        deadline = time.monotonic()+8.
        while not condition():
            if time.monotonic() > deadline:
                raise TimeoutError('ROS scheduling handshake')
            executor.spin_once(timeout_sec=.1)

    try:
        assert scheduler.dqn is not None, scheduler.dqn_failure
        until(lambda: scheduler.action_client.server_is_ready() and
              scheduler.dqn.pub.get_subscription_count() > 0)
        runtime = scheduler.dqn
        until(runtime.planner.server_is_ready)
        transform = TransformStamped()
        transform.header.frame_id, transform.child_frame_id = 'map', 'test_laser'
        transform.transform.translation.y = 4.2
        transform.transform.rotation.w = 1.
        runtime.tf.set_transform_static(transform, 'test')
        scan = LaserScan()
        scan.header.frame_id = 'test_laser'
        scan.range_min, scan.range_max = .1, 8.
        scan.angle_min, scan.angle_increment = -.05, .01
        scan.ranges = [1.]*11
        for _ in range(4):
            scan.header.stamp = scheduler.get_clock().now().to_msg()
            scheduler.on_scan(scan)
        assert runtime.tracker.tracks and runtime.tracker.tracks[0].hits == 4
        assert runtime.pose == (0., 4.2)
        scheduler.odom_pose = (0., 4.2, 0.)
        assert scheduler.choose_and_send()
        until(lambda: goals and decisions and scheduler.goal_handle is not None)
        task = scheduler.active_task
        assert task.task_id == decisions[0]['action']
        assert len(decisions[0]['q']) == 6
        # Force a pause to isolate cancellation and resumption from the Q values.
        runtime.cancel(WAIT, scheduler.now_seconds())
        until(lambda: goals[0][0].is_cancel_requested)
        goals[0][1].set_result(True)
        until(lambda: runtime.paused)
        assert scheduler.goal_handle is None
        assert scheduler.active_task is task and task.attempts == 0
        runtime.tick(task, scheduler.now_seconds())
        until(lambda: runtime.plan is not None)
        assert tuple(runtime.plan[-1]) == task.position
        until(lambda: scheduler.now_seconds() >= runtime.lock_until)
        scan.ranges = [float('inf')]*11
        scan.header.stamp = scheduler.get_clock().now().to_msg()
        scheduler.on_scan(scan)
        assert not runtime.tracker.tracks
        runtime.tick(task, runtime.scan_time)
        until(lambda: len(goals) == 2 and scheduler.goal_handle is not None)
        assert goals[1][0].request.pose.pose == goals[0][0].request.pose.pose
        goals[1][1].set_result(True)
        until(lambda: scheduler.active_task is None)
        assert task.state == 'done' and scheduler.switch_count == 0
        assert scheduler.dqn_failure is None
        print('PASS: scan, TF, decision, cancel, planner query, wait, resume and completion')
    finally:
        planner.destroy()
        action.destroy()
        executor.shutdown()
        scheduler.log_file.close()
        scheduler.destroy_node()
        server.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    with TemporaryDirectory() as directory:
        run(Path(directory))
