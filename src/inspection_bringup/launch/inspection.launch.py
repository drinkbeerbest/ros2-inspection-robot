import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_dir = get_package_share_directory('inspection_bringup')
    scheduler_dir = get_package_share_directory('inspection_scheduler')

    strategy = LaunchConfiguration('strategy')
    switching = LaunchConfiguration('switching')
    selection = LaunchConfiguration('selection')
    map_file = LaunchConfiguration('map')
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    log_dir = LaunchConfiguration('log_dir')
    goal_timeout = LaunchConfiguration('goal_timeout')
    auto_block_task = LaunchConfiguration('auto_block_task')
    auto_block_name = LaunchConfiguration('auto_block_name')
    auto_block_at = LaunchConfiguration('auto_block_at')
    auto_clear_at = LaunchConfiguration('auto_clear_at')
    auto_clear_after = LaunchConfiguration('auto_clear_after')
    auto_block2_task = LaunchConfiguration('auto_block2_task')
    auto_block2_name = LaunchConfiguration('auto_block2_name')
    auto_block2_near = LaunchConfiguration('auto_block2_near')
    auto_block2_clear_after = LaunchConfiguration('auto_block2_clear_after')

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_dir, 'launch', 'navigation.launch.py')),
        launch_arguments={
            'map': map_file,
            'params_file': LaunchConfiguration('params_file'),
            'world': LaunchConfiguration('world'),
            'lab_robot': LaunchConfiguration('lab_robot'),
            'gui': gui,
            'rviz': rviz}.items())

    state_node = Node(
        package='inspection_state',
        executable='task_state_node',
        name='task_state_node',
        output='screen',
        parameters=[{
            'front_half_angle_deg': 35.0,
            'block_clearance': 0.85,
            'block_range': 2.50,
            'block_grace': 3.0,
            'stall_confirm': 6.0,
            'clear_clearance': 1.25,
            'sustained_block_time': 4.0,
            'arrive_radius': 0.40,
            'publish_rate': 10.0,
            'use_sim_time': True}])

    scheduler_node = Node(
        package='inspection_scheduler',
        executable='scheduler_node',
        name='inspection_scheduler',
        output='screen',
        parameters=[{
            'strategy': strategy,
            'record_scans': LaunchConfiguration('record_scans'),
            'dqn_weights': LaunchConfiguration('dqn_weights'),
            'switching': switching,
            'selection': selection,
            'task_config': LaunchConfiguration('task_config'),
            'map_yaml': map_file,
            'model_path': os.path.join(scheduler_dir, 'models', 'cost_model.json'),
            'log_dir': log_dir,
            'goal_timeout': goal_timeout,
            'timeout_switch': 8.0,
            'adaptive_base': 4.0,
            'defer_cooldown': LaunchConfiguration('defer_cooldown'),
            'recovery_rounds': 3,
            'recovery_cooldown': 15.0,
            'max_attempts': 5,
            'start_delay': 15.0,
            'use_sim_time': True}])

    scenario_node = Node(
        package='inspection_scheduler',
        executable='scenario_manager',
        name='scenario_manager',
        output='screen',
        parameters=[{
            'auto_block_task': auto_block_task,
            'auto_block_name': auto_block_name,
            'auto_block_at': auto_block_at,
            'auto_clear_at': auto_clear_at,
            'auto_clear_after': auto_clear_after,
            'blocker_config': LaunchConfiguration('blocker_config'),
            'sequence_file': LaunchConfiguration('sequence_file'),
            'auto_block_near': LaunchConfiguration('auto_block_near'),
            'auto_block2_task': auto_block2_task,
            'auto_block2_name': auto_block2_name,
            'auto_block2_near': auto_block2_near,
            'auto_block2_clear_after': auto_block2_clear_after,
            'use_sim_time': True}])

    return LaunchDescription([
        DeclareLaunchArgument('dqn_weights', default_value=os.path.join(
            scheduler_dir, 'models', 'dueling_ddqn.npz')),
        DeclareLaunchArgument('record_scans', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('strategy', default_value='learned'),
        DeclareLaunchArgument('switching', default_value=''),
        DeclareLaunchArgument('selection', default_value=''),
        DeclareLaunchArgument(
            'map',
            default_value=os.path.join(bringup_dir, 'maps', 'inspection_map.yaml')),
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(bringup_dir, 'config', 'nav2_params.yaml')),
        DeclareLaunchArgument(
            'world', default_value=os.path.join(bringup_dir, 'worlds', 'inspection.world')),
        DeclareLaunchArgument(
            'task_config',
            default_value=os.path.join(bringup_dir, 'config', 'inspection_tasks.yaml')),
        DeclareLaunchArgument('lab_robot', default_value='false'),
        DeclareLaunchArgument('defer_cooldown', default_value='12.0'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('log_dir', default_value='/tmp/inspection_logs'),
        DeclareLaunchArgument('goal_timeout', default_value='120.0'),
        DeclareLaunchArgument('auto_block_task', default_value=''),
        DeclareLaunchArgument('auto_block_name', default_value='door_b'),
        DeclareLaunchArgument('auto_block_at', default_value='0.0'),
        DeclareLaunchArgument('auto_clear_at', default_value='0.0'),
        DeclareLaunchArgument('auto_clear_after', default_value='0.0'),
        DeclareLaunchArgument('blocker_config', default_value=''),
        DeclareLaunchArgument('sequence_file', default_value=''),
        DeclareLaunchArgument('auto_block_near', default_value='0.0'),
        DeclareLaunchArgument('auto_block2_task', default_value=''),
        DeclareLaunchArgument('auto_block2_name', default_value=''),
        DeclareLaunchArgument('auto_block2_near', default_value='0.0'),
        DeclareLaunchArgument('auto_block2_clear_after', default_value='0.0'),
        navigation,
        state_node,
        scheduler_node,
        scenario_node,
    ])
