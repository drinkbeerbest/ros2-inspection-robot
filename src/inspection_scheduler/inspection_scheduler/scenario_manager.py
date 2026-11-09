import json

import rclpy
from gazebo_msgs.srv import DeleteEntity, SpawnEntity
from geometry_msgs.msg import Pose
from rclpy.node import Node
from std_msgs.msg import String


BLOCKERS = {
    'door_a': ((8.0, 3.0, 0.55), (0.5, 1.7, 1.1)),
    'door_b': ((-8.0, -3.0, 0.55), (0.5, 1.7, 1.1)),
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
        self.auto_triggered = False
        self.active_blockers = {}
        self.clear_timer = None
        self.pending = []
        self.get_logger().info(
            f'auto_block_task={self.auto_block_task} '
            f'block={self.auto_block_name} clear_after={self.auto_clear_after}')

        self.create_timer(0.5, self.process_queue)

    def on_event(self, msg):
        if not self.auto_block_task or self.auto_triggered:
            return
        try:
            payload = json.loads(msg.data)
        except Exception:
            return
        if payload.get('event') != 'send_goal':
            return
        if payload.get('task') != self.auto_block_task:
            return
        self.auto_triggered = True
        self.get_logger().info(
            f'auto scenario: blocking {self.auto_block_name} for task '
            f'{self.auto_block_task}')
        self.pending.append(('block', self.auto_block_name, self.auto_block_delay))

    def on_command(self, msg):
        command = msg.data.strip()
        if command.startswith('block:'):
            self.pending.append(('block', command.split(':', 1)[1], 0.0))
        elif command.startswith('clear:'):
            self.pending.append(('clear', command.split(':', 1)[1], 0.0))
        elif command == 'clear_all':
            self.pending.append(('clear_all', '', 0.0))

    def process_queue(self):
        now = self.get_clock().now().nanoseconds / 1e9
        if (self.auto_block_at > 0.0 and not self.auto_triggered
                and self.auto_block_name and now >= self.auto_block_at):
            self.auto_triggered = True
            self.get_logger().info(
                f'absolute scenario: blocking {self.auto_block_name} at {now:.1f}s')
            self.block(self.auto_block_name)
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
        if name not in BLOCKERS:
            self.get_logger().warn(f'unknown blocker {name}')
            return
        if name in self.active_blockers:
            return
        position, size = BLOCKERS[name]
        entity = f'blocker_{name}'
        sdf = (
            '<?xml version="1.0"?><sdf version="1.6"><model name="'
            f'{entity}"><static>true</static><pose>{position[0]} {position[1]} '
            f'{position[2]} 0 0 0</pose><link name="link"><collision name="c">'
            f'<geometry><box><size>{size[0]} {size[1]} {size[2]}</size></box>'
            '</geometry></collision><visual name="v"><geometry><box><size>'
            f'{size[0]} {size[1]} {size[2]}</size></box></geometry><material>'
            '<script><name>Gazebo/Orange</name></script></material></visual>'
            '</link></model></sdf>'
        )
        request = SpawnEntity.Request()
        request.name = entity
        request.xml = sdf
        request.initial_pose = Pose()
        request.initial_pose.position.x = 0.0
        request.initial_pose.position.y = 0.0
        request.initial_pose.position.z = 0.0
        request.initial_pose.orientation.w = 1.0
        request.reference_frame = ''
        if not self.spawn_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('spawn service unavailable')
            return
        future = self.spawn_client.call_async(request)
        future.add_done_callback(
            lambda result, key=name: self.on_spawn_done(key, result))
        self.get_logger().info(f'blocking {name}')

    def on_spawn_done(self, name, future):
        try:
            response = future.result()
            self.get_logger().info(f'spawn {name}: {response.status_message}')
            self.active_blockers[name] = True
            if self.auto_clear_at > 0.0:
                self.pending.append(('clear', name, self.auto_clear_at))
            elif self.auto_clear_after > 0.0:
                now = self.get_clock().now().nanoseconds / 1e9
                self.pending.append(
                    ('clear', name, now + self.auto_clear_after))
        except Exception as error:
            self.get_logger().warn(f'spawn failed: {error}')

    def clear(self, name):
        entity = f'blocker_{name}'
        request = DeleteEntity.Request()
        request.name = entity
        if not self.delete_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('delete service unavailable')
            return
        future = self.delete_client.call_async(request)
        future.add_done_callback(
            lambda result, key=name: self.on_delete_done(key, result))
        self.get_logger().info(f'clearing {name}')

    def on_delete_done(self, name, future):
        try:
            response = future.result()
            self.get_logger().info(f'delete {name}: {response.status_message}')
        except Exception as error:
            self.get_logger().warn(f'delete failed: {error}')
        self.active_blockers.pop(name, None)


def main():
    rclpy.init()
    node = ScenarioManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
