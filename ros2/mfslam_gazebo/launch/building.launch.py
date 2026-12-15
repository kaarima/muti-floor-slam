"""Gazebo (Harmonic) multi-floor office building with the mfslam robot.

ros2 launch mfslam_gazebo building.launch.py [slam:=true] [tour:=true] [tour_route:=full|short]
                                            [record:=DIR] [rviz:=true] [gui:=true]
                                            [baseline:=slam_toolbox|rtabmap slam:=false]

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
                              description="'slam_toolbox' or 'rtabmap' to run it instead of mfslam "
                                          "(use with slam:=false)"),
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

        # RTAB-Map in its 2D LiDAR mode: scans + TF odometry, ICP registration,
        # 3-DoF poses, occupancy grid from the laser. Matched to mfslam where
        # the parameters overlap (keyframe spacing, range, grid resolution).
        Node(package='rtabmap_slam', executable='rtabmap', output='screen', arguments=['-d'],
             parameters=[{'use_sim_time': True, 'frame_id': 'base_link', 'odom_frame_id': 'odom',
                          'map_frame_id': 'map', 'subscribe_depth': False, 'subscribe_rgb': False,
                          'subscribe_scan': True, 'approx_sync': True, 'sync_queue_size': 20,
                          'publish_tf': True, 'wait_for_transform': 0.3,
                          'Reg/Strategy': '1', 'Reg/Force3DoF': 'true', 'RGBD/NeighborLinkRefining': 'true',
                          'RGBD/ProximityBySpace': 'true', 'RGBD/AngularUpdate': '0.2',
                          'RGBD/LinearUpdate': '0.3', 'RGBD/OptimizeFromGraphEnd': 'false',
                          'Mem/NotLinkedNodesKept': 'false', 'Mem/STMSize': '30',
                          'Grid/Sensor': '0', 'Grid/RangeMax': '12', 'Grid/CellSize': '0.05',
                          'Icp/VoxelSize': '0.05', 'Icp/MaxCorrespondenceDistance': '0.1',
                          'Icp/PointToPlane': 'false', 'Rtabmap/DetectionRate': '2'}],
             remappings=[('scan', '/scan'), ('grid_map', '/map')],
             condition=IfCondition(PythonExpression(["'", baseline, "' == 'rtabmap'"]))),

        Node(package='mfslam_gazebo', executable='tour.py', output='screen',
             parameters=[{'use_sim_time': True, 'route': route}], condition=IfCondition(tour)),

        Node(package='mfslam_ros', executable='trajectory_recorder.py', output='screen',
             parameters=[{'use_sim_time': True, 'output_dir': record}],
             condition=IfCondition(PythonExpression(["'", record, "' != ''"]))),
    ])
