import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from nav2_common.launch import RewrittenYaml


SCENARIOS = {
    'clear': {},
    'maintenance': {
        'task': 'A', 'blocker': 'network_cart', 'near': '1.65', 'clear_after': '58.0',
    },
    'crossing': {
        'task': 'A', 'blocker': 'corridor_crossing', 'near': '1.2', 'clear_after': '4.0',
    },
    'partial_block': {
        'task': 'A', 'blocker': 'crate', 'near': '1.85', 'clear_after': '48.0',
    },
    'slow_crossing': {
        'task': 'A', 'blocker': 'slow', 'near': '1.55', 'clear_after': '12.0',
    },
    'long_detour': {
        'task': 'A', 'blocker': 'barrier', 'near': '1.85', 'clear_after': '55.0',
    },
    'changing': {
        'task': 'A', 'blocker': 'stop_go', 'near': '1.40', 'clear_after': '11.0',
    },
    'mixed': {
        'task': 'A', 'blocker': 'network_cart', 'near': '1.65', 'clear_after': '58.0',
        'second_task': 'B', 'second_blocker': 'power_crossing', 'second_near': '1.35',
        'second_clear_after': '4.0',
    },
    'demo': {'sequence': 'lab_demo.yaml'},
    'demo_pair': {
        'task': 'A', 'blocker': 'network_cart', 'near': '1.65', 'clear_after': '58.0',
        'second_task': 'A', 'second_blocker': 'corridor_crossing', 'second_near': '1.2',
        'second_clear_after': '4.0',
    },
}


def start_inspection(context, bringup):
    scenario = SCENARIOS[LaunchConfiguration('scenario').perform(context)]
    suffix = '_lite' if LaunchConfiguration('quality').perform(context) == 'lite' else ''
    parameters = RewrittenYaml(
        source_file=os.path.join(bringup, 'config', 'nav2_params.yaml'),
        param_rewrites={
            'controller_server.ros__parameters.general_goal_checker.xy_goal_tolerance': '0.20',
            'controller_server.ros__parameters.general_goal_checker.yaw_goal_tolerance': '0.12',
            'controller_server.ros__parameters.FollowPath.xy_goal_tolerance': '0.20',
        },
        convert_types=True)

    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'inspection.launch.py')),
        launch_arguments={
            'world': os.path.join(bringup, 'worlds', f'lab_inspection{suffix}.world'),
            'map': os.path.join(bringup, 'maps', 'lab_inspection.yaml'),
            'task_config': os.path.join(bringup, 'config', 'lab_tasks.yaml'),
            'blocker_config': os.path.join(bringup, 'config', f'lab_blockers{suffix}.yaml'),
            'sequence_file': (os.path.join(bringup, 'config', scenario['sequence'])
                              if 'sequence' in scenario else ''),
            'params_file': parameters,
            'lab_robot': 'true',
            'strategy': LaunchConfiguration('strategy'),
            'record_scans': LaunchConfiguration('record_scans'),
            'dqn_weights': LaunchConfiguration('dqn_weights'),
            'switching': LaunchConfiguration('switching'),
            'selection': LaunchConfiguration('selection'),
            'gui': LaunchConfiguration('gui'),
            'rviz': LaunchConfiguration('rviz'),
            'log_dir': LaunchConfiguration('log_dir'),
            'goal_timeout': '150.0',
            'auto_block_task': scenario.get('task', ''),
            'auto_block_name': scenario.get('blocker', ''),
            'auto_block_near': scenario.get('near', '0.0'),
            'auto_clear_after': scenario.get('clear_after', '0.0'),
            'auto_block2_task': scenario.get('second_task', ''),
            'auto_block2_name': scenario.get('second_blocker', ''),
            'auto_block2_near': scenario.get('second_near', '0.0'),
            'auto_block2_clear_after': scenario.get('second_clear_after', '0.0'),
        }.items())]


def generate_launch_description():
    bringup = get_package_share_directory('inspection_bringup')

    def demo_default(demo, other):
        return PythonExpression([repr(demo), " if '", LaunchConfiguration('scenario'),
                                 "' == 'demo' else ", repr(other)])

    return LaunchDescription([
        DeclareLaunchArgument('quality', default_value='standard', choices=['lite', 'standard']),
        DeclareLaunchArgument('scenario', default_value='maintenance', choices=list(SCENARIOS)),
        DeclareLaunchArgument('dqn_weights', default_value=[
            os.path.join(get_package_share_directory('inspection_scheduler'), 'models', ''),
            demo_default('calibrated_ddqn.npz', 'dueling_ddqn.npz')]),
        DeclareLaunchArgument('record_scans', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('strategy', default_value=demo_default('dqn', 'learned'),
                              choices=['fixed', 'rule', 'learned', 'dqn']),
        DeclareLaunchArgument('switching', default_value=''),
        DeclareLaunchArgument('selection', default_value=''),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('log_dir', default_value='/tmp/lab_inspection'),
        OpaqueFunction(function=start_inspection, args=[bringup]),
    ])
