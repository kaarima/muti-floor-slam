"""Starts mfslam_node, optionally with RViz.

ros2 launch mfslam_ros mfslam.launch.py [params_file:=...] [use_sim_time:=true] [rviz:=false]
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('mfslam_ros')
    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    rviz = LaunchConfiguration('rviz')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=PathJoinSubstitution([pkg, 'config', 'mfslam.yaml']),
            description='mfslam_node parameters'),
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='Use /clock (Gazebo, bag files)'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz'),
        Node(
            package='mfslam_ros',
            executable='mfslam_node',
            name='mfslam',
            output='screen',
            parameters=[params_file, {'use_sim_time': use_sim_time}]),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', PathJoinSubstitution([pkg, 'rviz', 'mfslam.rviz'])],
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(rviz)),
    ])
