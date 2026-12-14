"""Demo without Gazebo: the core simulator (two-floor building, elevator)
replayed as ROS topics, with mfslam_node on top.

ros2 launch mfslam_ros demo.launch.py [speed:=2.0] [rviz:=false]
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('mfslam_ros')
    speed = LaunchConfiguration('speed')
    rviz = LaunchConfiguration('rviz')
    save_directory = LaunchConfiguration('save_directory')

    return LaunchDescription([
        DeclareLaunchArgument('speed', default_value='1.0', description='Real-time factor'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz'),
        DeclareLaunchArgument('save_directory', default_value='~/mfslam_maps'),
        Node(
            package='mfslam_ros',
            executable='mfslam_sim_node',
            name='mfslam_sim',
            output='screen',
            parameters=[{'speed': speed}]),
        Node(
            package='mfslam_ros',
            executable='mfslam_node',
            name='mfslam',
            output='screen',
            parameters=[PathJoinSubstitution([pkg, 'config', 'mfslam.yaml']),
                        {'use_sim_time': True, 'save_directory': save_directory}]),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', PathJoinSubstitution([pkg, 'rviz', 'mfslam.rviz'])],
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(rviz)),
    ])
