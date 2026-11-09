import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_dir = get_package_share_directory('inspection_bringup')
    gazebo_ros_dir = get_package_share_directory('gazebo_ros')

    world = LaunchConfiguration('world')
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('show_rviz')
    pose_x = LaunchConfiguration('pose_x')
    pose_y = LaunchConfiguration('pose_y')
    pose_theta = LaunchConfiguration('pose_theta')

    model_path = os.path.join(bringup_dir, 'models', 'wpb_inspection.model')
    with open(model_path, 'r') as handle:
        document = xacro.parse(handle.read())
        xacro.process_doc(document)
        robot_description = document.toxml()

    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_dir, 'launch', 'gzserver.launch.py')),
        launch_arguments={'world': world, 'verbose': 'true'}.items())

    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_dir, 'launch', 'gzclient.launch.py')),
        condition=IfCondition(gui))

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}])

    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name='spawn_entity',
        output='screen',
        arguments=['-topic', 'robot_description', '-entity', 'wpb_home',
                   '-x', pose_x, '-y', pose_y, '-Y', pose_theta,
                   '-timeout', '120'])

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(bringup_dir, 'rviz', 'inspection.rviz')],
        condition=IfCondition(rviz))

    return LaunchDescription([
        DeclareLaunchArgument(
            'world',
            default_value=os.path.join(bringup_dir, 'worlds', 'inspection.world')),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('show_rviz', default_value='false'),
        DeclareLaunchArgument('pose_x', default_value='0.0'),
        DeclareLaunchArgument('pose_y', default_value='4.2'),
        DeclareLaunchArgument('pose_theta', default_value='0.0'),
        gzserver,
        gzclient,
        robot_state_publisher,
        spawn_robot,
        rviz_node,
    ])
