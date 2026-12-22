"""Full USV simulation: Gazebo ocean + USV + localization + navigation + RViz (with GPS map).

  ros2 launch usv_bringup sim.launch.py
  ros2 launch usv_bringup sim.launch.py lidar_layers:=64 gui:=false
"""
import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable,
                            TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _prepend(var, *paths):
    current = os.environ.get(var, '')
    return os.pathsep.join([p for p in paths if p] + ([current] if current else []))


def generate_launch_description():
    gz_share = get_package_share_directory('usv_gazebo')
    desc_share = get_package_share_directory('usv_description')
    bringup_share = get_package_share_directory('usv_bringup')
    gz_lib = os.path.join(get_package_prefix('usv_gazebo'), 'lib')

    lidar_layers = LaunchConfiguration('lidar_layers')
    lidar_samples = LaunchConfiguration('lidar_samples')
    lidar_gpu = LaunchConfiguration('lidar_gpu')
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    world = LaunchConfiguration('world')
    use_sim_time = {'use_sim_time': True}

    robot_description = ParameterValue(Command([
        'xacro ', os.path.join(desc_share, 'urdf', 'usv.urdf.xacro'),
        ' lidar_layers:=', lidar_layers,
        ' lidar_samples:=', lidar_samples,
        ' lidar_gpu:=', lidar_gpu,
        ' demo_camera:=', LaunchConfiguration('demo_camera'),
    ]), value_type=str)

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')),
        launch_arguments={'world': world, 'gui': gui, 'verbose': 'false'}.items())

    return LaunchDescription([
        DeclareLaunchArgument('lidar_layers', default_value='32', description='32 or 64'),
        DeclareLaunchArgument('lidar_samples', default_value='900',
                              description='horizontal samples per revolution'),
        DeclareLaunchArgument('gpu', default_value='true',
                              description='render Gazebo/RViz on the discrete GPU and use GPU LiDAR'),
        DeclareLaunchArgument('gpu_adapter', default_value='NVIDIA',
                              description='WSL: substring of the GPU name Mesa D3D12 should use'),
        DeclareLaunchArgument('lidar_gpu', default_value=LaunchConfiguration('gpu'),
                              description='simulate the LiDAR on the GPU (gpu_ray)'),
        DeclareLaunchArgument('gui', default_value='true', description='start the Gazebo client'),
        DeclareLaunchArgument('demo_camera', default_value='false',
                              description='add a third-person camera on /usv/chase_camera '
                                          'for recording; off costs the simulation nothing'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('world', default_value=os.path.join(gz_share, 'worlds', 'ocean.world')),

        SetEnvironmentVariable('GAZEBO_MODEL_PATH', _prepend(
            'GAZEBO_MODEL_PATH', os.path.join(gz_share, 'models'), os.path.dirname(desc_share),
            '/usr/share/gazebo-11/models')),
        SetEnvironmentVariable('GAZEBO_PLUGIN_PATH', _prepend('GAZEBO_PLUGIN_PATH', gz_lib)),
        SetEnvironmentVariable('GAZEBO_RESOURCE_PATH', _prepend(
            'GAZEBO_RESOURCE_PATH', '/usr/share/gazebo-11', gz_share)),
        # WSL: Mesa's D3D12 driver otherwise picks the first adapter (often the integrated GPU).
        # On native Linux with NVIDIA drivers this variable is simply ignored.
        SetEnvironmentVariable('MESA_D3D12_DEFAULT_ADAPTER_NAME', LaunchConfiguration('gpu_adapter'),
                               condition=IfCondition(LaunchConfiguration('gpu'))),
        # Online model database lookups stall startup when a model is missing; everything is local.
        SetEnvironmentVariable('GAZEBO_MODEL_DATABASE_URI', ''),

        gazebo,

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}, use_sim_time],
             remappings=[('joint_states', '/usv/joint_states')], output='screen'),

        # Fixed map frame for RViz / the satellite map (map == odom: GNSS gives no drift).
        Node(package='tf2_ros', executable='static_transform_publisher', name='map_to_odom',
             arguments=['--frame-id', 'map', '--child-frame-id', 'odom'],
             parameters=[use_sim_time]),

        TimerAction(period=3.0, actions=[
            Node(package='gazebo_ros', executable='spawn_entity.py', output='screen',
                 arguments=['-entity', 'usv', '-topic', 'robot_description',
                            '-x', '0', '-y', '0', '-z', '0.15', '-Y', '0.0']),
        ]),

        Node(package='robot_localization', executable='navsat_transform_node',
             name='navsat_transform', output='screen',
             parameters=[os.path.join(bringup_share, 'config', 'localization.yaml')],
             remappings=[('imu', '/usv/imu/data'), ('gps/fix', '/usv/gps/fix'),
                         ('odometry/filtered', '/odometry/filtered'),
                         ('odometry/gps', '/odometry/gps'), ('gps/filtered', '/gps/filtered')]),
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             output='screen',
             parameters=[os.path.join(bringup_share, 'config', 'localization.yaml')],
             remappings=[('odometry/filtered', '/odometry/filtered')]),

        Node(package='usv_navigation', executable='navigator', name='usv_navigator',
             output='screen',
             parameters=[os.path.join(bringup_share, 'config', 'navigator.yaml')]),

        Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
             arguments=['-d', os.path.join(bringup_share, 'rviz', 'usv.rviz')],
             parameters=[use_sim_time], condition=IfCondition(rviz)),
    ])
