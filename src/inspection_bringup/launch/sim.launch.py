import os
from xml.etree import ElementTree

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def robot_publisher(context, model_dir):
    path = os.path.join(model_dir, 'wpb_inspection.model')
    description = xacro.process_file(path).toxml()
    if IfCondition(LaunchConfiguration('lab_robot')).evaluate(context):
        robot = ElementTree.fromstring(description)
        # The lab chassis keeps the planar base, IMU and scanner only. Do not
        # retain the tall WPB head, backrest and their invisible collisions.
        keep = {'base_footprint', 'base_link', 'body_link', 'laser_link'}
        for link in robot.findall('link'):
            if link.get('name') not in keep:
                robot.remove(link)
        for joint in robot.findall('joint'):
            if joint.find('child').get('link') not in keep:
                robot.remove(joint)
        body = robot.find("link[@name='body_link']")
        body.remove(body.find('visual'))
        # RViz already draws /scan. Skip the second laser overlay in Gazebo.
        robot.find(".//sensor[@name='laser_link']/visualize").text = 'false'
        additions = ElementTree.parse(os.path.join(model_dir, 'lab_robot.urdf')).getroot()
        robot.extend(additions)
        description = ElementTree.tostring(robot, encoding='unicode')
    return [Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': description, 'use_sim_time': True}])]


def generate_launch_description():
    bringup_dir = get_package_share_directory('inspection_bringup')
    gazebo_ros_dir = get_package_share_directory('gazebo_ros')

    world = LaunchConfiguration('world')
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('show_rviz')
    pose_x = LaunchConfiguration('pose_x')
    pose_y = LaunchConfiguration('pose_y')
    pose_theta = LaunchConfiguration('pose_theta')

    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_dir, 'launch', 'gzserver.launch.py')),
        launch_arguments={'world': world, 'verbose': 'true'}.items())

    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_dir, 'launch', 'gzclient.launch.py')),
        condition=IfCondition(gui))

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
        DeclareLaunchArgument('pose_theta', default_value='3.141592653589793'),
        DeclareLaunchArgument('lab_robot', default_value='false'),
        AppendEnvironmentVariable('GAZEBO_MODEL_PATH', os.path.join(bringup_dir, 'models')),
        AppendEnvironmentVariable('GAZEBO_MODEL_PATH', os.path.dirname(bringup_dir)),
        AppendEnvironmentVariable('GAZEBO_PLUGIN_PATH', os.path.abspath(
            os.path.join(bringup_dir, '..', '..', 'lib'))),
        gzserver,
        gzclient,
        OpaqueFunction(function=robot_publisher, args=[os.path.join(bringup_dir, 'models')]),
        spawn_robot,
        rviz_node,
    ])
