"""Gazebo (Harmonic) multi-floor office building with the mfslam robot.

ros2 launch mfslam_gazebo building.launch.py [slam:=true] [tour:=true] [tour_route:=full|short]
                                            [record:=DIR] [rviz:=true] [gui:=true]
                                            [baseline:=slam_toolbox slam:=false]

Starts Gazebo with worlds/office_building.sdf, spawns the robot on floor 0,
bridges /scan /imu /pressure /odom /tf /cmd_vel /lift/cmd_vel
/lift/joint_state /ground_truth /clock, publishes
the static base_link -> laser transform and optionally starts mfslam_node,
RViz and the scripted tour (which also drives the lift).
"""

from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('mfslam_gazebo')
    world = PathJoinSubstitution([pkg, 'worlds', 'office_building.sdf'])
    robot = PathJoinSubstitution([pkg, 'models', 'mfslam_robot', 'model.sdf'])
    slam = LaunchConfiguration('slam')
    tour = LaunchConfiguration('tour')
    rviz = LaunchConfiguration('rviz')
    gui = LaunchConfiguration('gui')
    route = LaunchConfiguration('tour_route')
    record = LaunchConfiguration('record')
    baseline = LaunchConfiguration('baseline')

    gz_args = PythonExpression(["'-r ' + ('' if '", gui, "' == 'true' else '-s --headless-rendering ') + '", world, "'"])

    return LaunchDescription([
        DeclareLaunchArgument('slam', default_value='true', description='Start mfslam_node'),
        DeclareLaunchArgument('tour', default_value='false', description='Drive the scripted tour'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz'),
        DeclareLaunchArgument('gui', default_value='true', description='Gazebo GUI (false: server only)'),
        DeclareLaunchArgument('tour_route', default_value='full', description='full or short'),
        DeclareLaunchArgument('record', default_value='', description='directory to record estimate + ground truth'),
        DeclareLaunchArgument('baseline', default_value='none',
                              description="'slam_toolbox' to run it instead of mfslam (use with slam:=false)"),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', PathJoinSubstitution([pkg, 'models'])),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])),
            launch_arguments={'gz_args': gz_args}.items()),

        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-name', 'mfslam_robot', '-file', robot, '-x', '3.0', '-y', '7.0', '-z', '0.05']),

        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             parameters=[{'config_file': PathJoinSubstitution([pkg, 'config', 'bridge.yaml']),
                          'use_sim_time': True}]),

        # Laser 0.10 m ahead of and 0.20 m above base_link (see model.sdf).
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--x', '0.10', '--z', '0.20', '--frame-id', 'base_link', '--child-frame-id', 'laser'],
             parameters=[{'use_sim_time': True}]),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare('mfslam_ros'), 'launch', 'mfslam.launch.py'])),
            launch_arguments={'use_sim_time': 'true', 'rviz': rviz}.items(),
            condition=IfCondition(slam)),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare('slam_toolbox'), 'launch', 'online_async_launch.py'])),
            launch_arguments={'use_sim_time': 'true',
                              'slam_params_file': PathJoinSubstitution([pkg, 'config', 'slam_toolbox.yaml'])}.items(),
            condition=IfCondition(PythonExpression(["'", baseline, "' == 'slam_toolbox'"]))),

        Node(package='mfslam_gazebo', executable='tour.py', output='screen',
             parameters=[{'use_sim_time': True, 'route': route}], condition=IfCondition(tour)),

        Node(package='mfslam_ros', executable='trajectory_recorder.py', output='screen',
             parameters=[{'use_sim_time': True, 'output_dir': record}],
             condition=IfCondition(PythonExpression(["'", record, "' != ''"]))),
    ])
