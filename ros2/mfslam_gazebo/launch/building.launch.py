"""Gazebo (Harmonic) multi-floor office building with the mfslam robot.

ros2 launch mfslam_gazebo building.launch.py [slam:=true] [tour:=true] [tour_route:=full|short]
                                            [record:=DIR] [rviz:=true] [gui:=true]
                                            [baseline:=slam_toolbox|rtabmap slam:=false]
                                            [baseline:=strataslam lidar3d:=true strataslam_profile:=FILE
                                             slam:=false] [seed:=N]

Starts Gazebo with worlds/office_building.sdf, spawns the robot on floor 0,
bridges /scan /imu /pressure /odom /tf /cmd_vel /lift/cmd_vel
/lift/joint_state /ground_truth /clock, publishes
the static base_link -> laser transform and optionally starts mfslam_node,
RViz and the scripted tour (which also drives the lift). With lidar3d:=true
the robot also carries a 16-ring 3D LiDAR (cloud on /points, frame lidar3d).
seed:=N (N > 0) seeds Gazebo's random numbers, so each repeat of the tour gets
its own sensor noise; 0 keeps Gazebo's default.
"""

from launch import LaunchDescription
import re

from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, OpaqueFunction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def spawn_robot(context):
    """Spawns the robot; without lidar3d:=true, minus the 3D LiDAR block."""
    path = PathJoinSubstitution([FindPackageShare('mfslam_gazebo'), 'models', 'mfslam_robot',
                                 'model.sdf']).perform(context)
    with open(path) as f:
        sdf = f.read()
    if LaunchConfiguration('lidar3d').perform(context) != 'true':
        sdf = re.sub(r'\s*<!-- lidar3d begin.*?<!-- lidar3d end -->', '', sdf, flags=re.S)
    return [Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-name', 'mfslam_robot', '-string', sdf, '-x', '3.0', '-y', '7.0', '-z', '0.05'])]


def generate_launch_description():
    pkg = FindPackageShare('mfslam_gazebo')
    world = PathJoinSubstitution([pkg, 'worlds', 'office_building.sdf'])
    slam = LaunchConfiguration('slam')
    tour = LaunchConfiguration('tour')
    rviz = LaunchConfiguration('rviz')
    gui = LaunchConfiguration('gui')
    route = LaunchConfiguration('tour_route')
    record = LaunchConfiguration('record')
    baseline = LaunchConfiguration('baseline')
    lidar3d = LaunchConfiguration('lidar3d')
    seed = LaunchConfiguration('seed')

    gz_args = PythonExpression(["'-r ' + ('' if '", gui, "' == 'true' else '-s --headless-rendering ') + "
                                "('' if int('", seed, "') == 0 else '--seed ' + str(int('", seed, "')) + ' ') + '",
                                world, "'"])

    return LaunchDescription([
        DeclareLaunchArgument('slam', default_value='true', description='Start mfslam_node'),
        DeclareLaunchArgument('tour', default_value='false', description='Drive the scripted tour'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz'),
        DeclareLaunchArgument('gui', default_value='true', description='Gazebo GUI (false: server only)'),
        DeclareLaunchArgument('tour_route', default_value='full', description='full or short'),
        DeclareLaunchArgument('record', default_value='', description='directory to record estimate + ground truth'),
        DeclareLaunchArgument('baseline', default_value='none',
                              description="'slam_toolbox', 'rtabmap' or 'strataslam' to run it instead "
                                          "of mfslam (use with slam:=false; strataslam needs lidar3d:=true)"),
        DeclareLaunchArgument('lidar3d', default_value='false', description='Mount the 16-ring 3D LiDAR'),
        DeclareLaunchArgument('seed', default_value='0',
                              description="Gazebo random seed (sensor noise); 0 keeps Gazebo's default"),
        DeclareLaunchArgument('strataslam_profile', default_value='',
                              description='StrataSLAM profile (ground_lidar with /points)'),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', PathJoinSubstitution([pkg, 'models'])),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])),
            launch_arguments={'gz_args': gz_args}.items()),

        OpaqueFunction(function=spawn_robot),

        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             parameters=[{'config_file': PathJoinSubstitution([pkg, 'config', 'bridge.yaml']),
                          'use_sim_time': True}]),

        # Laser 0.10 m ahead of and 0.20 m above base_link (see model.sdf).
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--x', '0.10', '--z', '0.20', '--frame-id', 'base_link', '--child-frame-id', 'laser'],
             parameters=[{'use_sim_time': True}]),

        # 3D LiDAR 0.05 m behind and 0.40 m above base_link (see model.sdf).
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--x', '-0.05', '--z', '0.40', '--frame-id', 'base_link', '--child-frame-id', 'lidar3d'],
             parameters=[{'use_sim_time': True}], condition=IfCondition(lidar3d)),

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

        # StrataSLAM (3D LiDAR only, ground_lidar profile). It is told not to
        # publish TF (the profile's output.publish_tf: false), so the wheel
        # odometry keeps odom -> base_link; the recorder reads its pose from
        # /strataslam/odometry and its floor from /strataslam/floor_state.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare('strataslam_ros'), 'launch', 'strataslam.launch.py'])),
            launch_arguments={'profile': LaunchConfiguration('strataslam_profile'), 'viewer': 'false',
                              'use_sim_time': 'true'}.items(),
            condition=IfCondition(PythonExpression(["'", baseline, "' == 'strataslam'"]))),

        Node(package='mfslam_gazebo', executable='tour.py', output='screen',
             parameters=[{'use_sim_time': True, 'route': route}], condition=IfCondition(tour)),

        Node(package='mfslam_ros', executable='trajectory_recorder.py', output='screen',
             parameters=[{'use_sim_time': True, 'output_dir': record,
                          'estimate_topic': PythonExpression(
                              ["'/strataslam/odometry' if '", baseline, "' == 'strataslam' else ''"]),
                          'floor_state_topic': PythonExpression(
                              ["'/strataslam/floor_state' if '", baseline, "' == 'strataslam' else ''"])}],
             condition=IfCondition(PythonExpression(["'", record, "' != ''"]))),
    ])
