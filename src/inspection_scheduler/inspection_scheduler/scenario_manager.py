import json
import math
from pathlib import Path

import rclpy
import yaml
from gazebo_msgs.srv import DeleteEntity, SetEntityState, SpawnEntity
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node

from .scenario_sequence import ScenarioSequence
from std_msgs.msg import String


BLOCKERS = {
    'door_a': ((3.675, 5.40, 0.55), (1.7, 0.5, 1.1)),
    'door_b': ((-2.60, 3.00, 0.55), (1.7, 0.5, 1.1)),
    'door_c': ((0.0, 6.0, 0.55), (1.7, 0.5, 1.1)),
    'door_d': ((0.0, -6.0, 0.55), (1.7, 0.5, 1.1)),
    'corridor_top': ((5.6, 3.0, 0.35), (0.7, 0.7, 0.7)),
    'corridor_bottom': ((-5.6, -3.0, 0.35), (0.7, 0.7, 0.7)),
}


class ScenarioManager(Node):

    def __init__(self):
        super().__init__('scenario_manager')
        self.spawn_client = self.create_client(SpawnEntity, '/spawn_entity')
        self.delete_client = self.create_client(DeleteEntity, '/delete_entity')
        self.move_client = self.create_client(SetEntityState, '/gazebo/set_entity_state')
        self.events = self.create_publisher(String, '/inspection/scenario_event', 10)
        self.create_subscription(String, '/inspection/scenario', self.on_command, 10)
        self.create_subscription(String, '/inspection/event', self.on_event, 10)

        self.auto_block_task = str(self.declare_parameter(
            'auto_block_task', '').value)
        self.auto_block_name = str(self.declare_parameter(
            'auto_block_name', 'door_b').value)
        self.auto_block_at = float(self.declare_parameter(
            'auto_block_at', 0.0).value)
        self.auto_clear_at = float(self.declare_parameter(
            'auto_clear_at', 0.0).value)
        self.auto_block_delay = float(self.declare_parameter(
            'auto_block_delay', 0.0).value)
        self.auto_clear_after = float(self.declare_parameter(
            'auto_clear_after', 0.0).value)
        self.auto_block_near = float(self.declare_parameter('auto_block_near', 0.0).value)
        self.auto_block2_task = str(self.declare_parameter(
            'auto_block2_task', '').value)
        self.auto_block2_name = str(self.declare_parameter(
            'auto_block2_name', '').value)
        self.auto_block2_near = float(self.declare_parameter(
            'auto_block2_near', 0.0).value)
        self.auto_block2_clear_after = float(self.declare_parameter(
            'auto_block2_clear_after', 0.0).value)
        self.secondary_triggered = False
        self.secondary_armed_at = None
        blocker_config = self.declare_parameter('blocker_config', '').value
        self.models = {}
        if blocker_config:
            config = Path(blocker_config)
            self.models = yaml.safe_load(config.read_text())
            for key, model in self.models.items():
                if 'size' in model:
                    model['sdf'] = self.box_sdf(key, (0., 0., 0.), model['size'])
                else:
                    model['sdf'] = (config.parent / model['model']).read_text()
        sequence_file = self.declare_parameter('sequence_file', '').value
        self.sequence = ScenarioSequence(
            yaml.safe_load(Path(sequence_file).read_text()) if sequence_file else [], self.models)
        self.robot_position = None
        self.armed_at = None
        if self.sequence.current or self.auto_block_near > 0 or self.auto_block2_near > 0:
            self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_pose, 10)
        self.auto_triggered = False
        self.active_blockers = {}
        self.in_flight = set()
        self.move_calls = {}
        self.pending = []
        self.get_logger().info(
            f'auto_block_task={self.auto_block_task} '
            f'block={self.auto_block_name} clear_after={self.auto_clear_after}')

        self.create_timer(0.1 if self.models else 0.5, self.process_queue)

    def on_pose(self, message):
        p = message.pose.pose.position
        self.robot_position = (p.x, p.y)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def emit(self, event, name):
        message = String()
        message.data = json.dumps({'event': event, 'name': name, 'sim_time': round(self.now(), 2)})
        self.events.publish(message)

    def on_event(self, msg):
        if not (self.sequence.current or self.auto_block_task or self.auto_block2_task):
            return
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if not isinstance(payload, dict):
            return
        self.sequence.on_event(payload.get('event'), payload.get('task'))
        if payload.get('event') != 'send_goal':
            return
        task = payload.get('task')
        if (self.auto_block_task and not self.auto_triggered
                and task == self.auto_block_task):
            self.auto_triggered = True
            self.get_logger().info(
                f'auto scenario: blocking {self.auto_block_name} for task '
                f'{self.auto_block_task}')
            self.armed_at = self.now() + self.auto_block_delay
        if (self.auto_block2_task and not self.secondary_triggered
                and task == self.auto_block2_task):
            self.secondary_triggered = True
            self.secondary_armed_at = self.now() + self.auto_block_delay
            self.get_logger().info(
                f'auto scenario: blocking {self.auto_block2_name} for task '
                f'{self.auto_block2_task}')

    def on_command(self, msg):
        command = msg.data.strip()
        if command.startswith('block:'):
            self.pending.append(('block', command.split(':', 1)[1], 0.0))
        elif command.startswith('clear:'):
            self.pending.append(('clear', command.split(':', 1)[1], 0.0))
        elif command == 'clear_all':
            self.pending.append(('clear_all', '', 0.0))

    def process_queue(self):
        now = self.now()
        if (not self.active_blockers and not self.in_flight
                and self.sequence.ready(self.robot_position) and self.spawn_client.service_is_ready()):
            self.block(self.sequence.current['name'])
        if (self.auto_block_at > 0.0 and not self.auto_triggered
                and self.auto_block_name and now >= self.auto_block_at):
            self.auto_triggered = True
            self.get_logger().info(
                f'absolute scenario: blocking {self.auto_block_name} at {now:.1f}s')
            self.armed_at = now
        if self.armed_at is not None and now >= self.armed_at:
            if self.auto_block_near > 0:
                model = self.models.get(self.auto_block_name)
                legacy = BLOCKERS.get(self.auto_block_name)
                if model is None and legacy is None:
                    self.get_logger().warn(f'unknown blocker {self.auto_block_name}')
                    self.armed_at = None
                    return
                position = model['position'] if model is not None else legacy[0]
                if model is not None and 'destination' in model:
                    position = [(a + b) / 2.0
                                for a, b in zip(position, model['destination'])]
                nearby = (self.robot_position is not None
                          and math.dist(self.robot_position, position[:2]) <= self.auto_block_near)
            else:
                nearby = True
            if nearby and self.spawn_client.service_is_ready():
                self.block(self.auto_block_name)
                self.armed_at = None
        if self.secondary_armed_at is not None and now >= self.secondary_armed_at:
            if self.auto_block2_near > 0:
                model = self.models.get(self.auto_block2_name)
                legacy = BLOCKERS.get(self.auto_block2_name)
                if model is None and legacy is None:
                    self.get_logger().warn(f'unknown blocker {self.auto_block2_name}')
                    self.secondary_armed_at = None
                else:
                    position = model['position'] if model is not None else legacy[0]
                    if model is not None and 'destination' in model:
                        position = [(a + b) / 2.0
                                    for a, b in zip(position, model['destination'])]
                    nearby = (self.robot_position is not None
                              and math.dist(self.robot_position, position[:2]) <= self.auto_block2_near)
            else:
                nearby = True
            if nearby and self.spawn_client.service_is_ready():
                self.block(self.auto_block2_name)
                self.secondary_armed_at = None
        for name, started in self.active_blockers.items():
            model = self.models.get(name, {})
            if 'destination' in model and name not in self.in_flight:
                self.move(name, model, now - started)
        if not self.pending:
            return
        remaining = []
        for action, name, ready_time in self.pending:
            if ready_time > now:
                remaining.append((action, name, ready_time))
                continue
            if action == 'block':
                self.block(name)
            elif action == 'clear':
                self.clear(name)
            elif action == 'clear_all':
                for key in list(self.active_blockers):
                    self.clear(key)
        self.pending = remaining

    def block(self, name):
        if name not in self.models and name not in BLOCKERS:
            self.get_logger().warn(f'unknown blocker {name}')
            return
        if name in self.active_blockers or name in self.in_flight:
            return
        entity = f'blocker_{name}'
        request = SpawnEntity.Request()
        request.name = entity
        request.initial_pose.orientation.w = 1.0
        if name in self.models:
            model = self.models[name]
            request.xml = model['sdf']
            x, y, z = model['position']
            request.initial_pose.position.x = x
            request.initial_pose.position.y = y
            request.initial_pose.position.z = z
        else:
            request.xml = self.box_sdf(entity, *BLOCKERS[name])
        if not self.spawn_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('spawn service unavailable')
            return
        self.in_flight.add(name)
        future = self.spawn_client.call_async(request)
        future.add_done_callback(lambda result: self.on_spawn_done(name, result))

    @staticmethod
    def box_sdf(entity, position, size):
        return (
            '<?xml version="1.0"?><sdf version="1.6"><model name="'
            f'{entity}"><static>true</static><pose>{position[0]} {position[1]} '
            f'{position[2]} 0 0 0</pose><link name="link"><collision name="c">'
            f'<geometry><box><size>{size[0]} {size[1]} {size[2]}</size></box>'
            '</geometry></collision><visual name="v"><geometry><box><size>'
            f'{size[0]} {size[1]} {size[2]}</size></box></geometry><material>'
            '<script><name>Gazebo/Orange</name></script></material></visual>'
            '</link></model></sdf>'
        )

    def on_spawn_done(self, name, future):
        self.in_flight.discard(name)
        try:
            response = future.result()
            if not response.success:
                self.get_logger().warn(f'spawn {name}: {response.status_message}')
                return
            self.get_logger().info(f'spawn {name}: {response.status_message}')
            now = self.now()
            self.active_blockers[name] = now
            self.emit('blocked', name)
            step = self.sequence.current
            if step and name == step['name']:
                self.pending.append(('clear', name, now + step['duration']))
            elif name == self.auto_block2_name and self.auto_block2_clear_after > 0.0:
                self.pending.append(
                    ('clear', name, now + self.auto_block2_clear_after))
            elif self.auto_clear_at > 0.0:
                self.pending.append(('clear', name, self.auto_clear_at))
            elif self.auto_clear_after > 0.0:
                self.pending.append(
                    ('clear', name, now + self.auto_clear_after))
        except Exception as error:
            self.get_logger().warn(f'spawn failed: {error}')

    def move(self, name, model, elapsed):
        previous = self.move_calls.get(name)
        if (previous is not None and not previous.done()) or not self.move_client.service_is_ready():
            return
        if 'stop_seconds' in model:
            pause_at = model['crossing_seconds'] / 2.
            elapsed -= min(model['stop_seconds'], max(0., elapsed - pause_at))
        fraction = min(elapsed / model['crossing_seconds'], 1.0)
        x, y, z = (start + (end - start) * fraction
                   for start, end in zip(model['position'], model['destination']))
        request = SetEntityState.Request()
        request.state.name = f'blocker_{name}'
        request.state.reference_frame = 'world'
        request.state.pose.orientation.w = 1.0
        request.state.pose.position.x = x
        request.state.pose.position.y = y
        request.state.pose.position.z = z
        self.move_calls[name] = self.move_client.call_async(request)

    def clear(self, name):
        if name in self.in_flight or name not in self.active_blockers:
            return
        entity = f'blocker_{name}'
        request = DeleteEntity.Request()
        request.name = entity
        if not self.delete_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('delete service unavailable')
            return
        self.in_flight.add(name)
        future = self.delete_client.call_async(request)
        future.add_done_callback(
            lambda result, key=name: self.on_delete_done(key, result))
        self.get_logger().info(f'clearing {name}')

    def on_delete_done(self, name, future):
        self.in_flight.discard(name)
        try:
            response = future.result()
            if not response.success:
                self.get_logger().warn(f'delete {name}: {response.status_message}')
                return
            self.get_logger().info(f'delete {name}: {response.status_message}')
        except Exception as error:
            self.get_logger().warn(f'delete failed: {error}')
            return
        self.active_blockers.pop(name, None)
        self.move_calls.pop(name, None)
        self.emit('cleared', name)
        self.sequence.cleared(name)


def main():
    rclpy.init()
    node = ScenarioManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
