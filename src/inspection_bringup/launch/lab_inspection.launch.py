import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from nav2_common.launch import RewrittenYaml


SCENARIOS = {
    'clear': ('', '', '0.0', '0.0'),
    'maintenance': ('A', 'network_cart', '1.65', '58.0'),
    'crossing': ('A', 'corridor_crossing', '1.14', '4.0'),
}


def start_inspection(context, bringup):
    task, blocker, distance, duration = SCENARIOS[LaunchConfiguration('scenario').perform(context)]
    suffix = '_lite' if LaunchConfiguration('quality').perform(context) == 'lite' else ''
    parameters = RewrittenYaml(
        source_file=os.path.join(bringup, 'config', 'nav2_params.yaml'),
        param_rewrites={
            'controller_server.ros__parameters.general_goal_checker.xy_goal_tolerance': '0.25',
            'controller_server.ros__parameters.general_goal_checker.yaw_goal_tolerance': '0.22',
            'controller_server.ros__parameters.FollowPath.xy_goal_tolerance': '0.25',
        },
        convert_types=True)

    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'inspection.launch.py')),
        launch_arguments={
            'world': os.path.join(bringup, 'worlds', f'lab_inspection{suffix}.world'),
            'map': os.path.join(bringup, 'maps', 'lab_inspection.yaml'),
            'task_config': os.path.join(bringup, 'config', 'lab_tasks.yaml'),
            'blocker_config': os.path.join(bringup, 'config', f'lab_blockers{suffix}.yaml'),
            'params_file': parameters,
            'lab_robot': 'true',
            'strategy': LaunchConfiguration('strategy'),
            'switching': LaunchConfiguration('switching'),
            'selection': LaunchConfiguration('selection'),
            'gui': LaunchConfiguration('gui'),
            'rviz': LaunchConfiguration('rviz'),
            'log_dir': LaunchConfiguration('log_dir'),
            'goal_timeout': '150.0',
            'auto_block_task': task,
            'auto_block_name': blocker,
            'auto_block_near': distance,
            'auto_clear_after': duration,
        }.items())]


def generate_launch_description():
    bringup = get_package_share_directory('inspection_bringup')
    return LaunchDescription([
        DeclareLaunchArgument('quality', default_value='standard', choices=['lite', 'standard']),
        DeclareLaunchArgument('scenario', default_value='maintenance', choices=list(SCENARIOS)),
        DeclareLaunchArgument('strategy', default_value='learned', choices=['fixed', 'rule', 'learned']),
        DeclareLaunchArgument('switching', default_value=''),
        DeclareLaunchArgument('selection', default_value=''),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('log_dir', default_value='/tmp/lab_inspection'),
        OpaqueFunction(function=start_inspection, args=[bringup]),
    ])
