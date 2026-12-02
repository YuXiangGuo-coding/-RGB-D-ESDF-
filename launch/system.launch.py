"""Launch RGB-D mapping for simulation, live input or rosbag replay."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode


def configure(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    source = value('source')
    bag = value('bag')
    if source == 'bag' and not (Path(bag).expanduser() / 'metadata.yaml').is_file():
        raise ValueError('bag must point to a ROS 2 bag directory containing metadata.yaml')
    if source != 'bag' and bag:
        raise ValueError('bag is only used with source:=bag')
    use_sim_time = source == 'bag' or value('use_sim_time') == 'true'
    navigation = value('navigation') == 'true'
    if source == 'synthetic' and use_sim_time:
        raise ValueError('the synthetic simulator uses wall time')
    if source == 'bag' and navigation:
        raise ValueError('replay provides no command feedback; use source:=synthetic for navigation')
    if source == 'live' and navigation and not value('nav_params'):
        raise ValueError('provide platform-specific nav_params for live navigation')
    share = Path(get_package_share_directory('rgbd_esdf_nav'))
    voxel = float(value('voxel_size'))
    if not 0.01 <= voxel <= 0.30:
        raise ValueError('voxel_size must be between 0.01 and 0.30 m')
    playback_rate = float(value('bag_rate'))
    if not 0 < playback_rate <= 4:
        raise ValueError('bag_rate must be numeric and in (0, 4]')
    if source == 'synthetic':
        topics = ('/rgbd/depth/image', '/rgbd/camera_info',
                  '/rgbd/color/image', '/rgbd/camera_info')
    else:
        topics = tuple(value(name) for name in ('depth', 'depth_info', 'color', 'color_info'))
    actions = [
        ComposableNodeContainer(
            name='rgbd_mapping_container', namespace='', package='rclcpp_components',
            executable='component_container_mt', output='screen',
            composable_node_descriptions=[
                ComposableNode(
                    package='nvblox_ros', plugin='nvblox::NvbloxNode', name='nvblox_node',
                    parameters=[
                        str(share / 'config' / 'nvblox.yaml'),
                        {'use_sim_time': use_sim_time, 'voxel_size': voxel,
                         'global_frame': value('global_frame'),
                         'use_color': value('use_color') == 'true'},
                    ],
                    remappings=list(zip((
                        'camera_0/depth/image', 'camera_0/depth/camera_info',
                        'camera_0/color/image', 'camera_0/color/camera_info',
                    ), topics)),
                    extra_arguments=[{'use_intra_process_comms': False}],
                )
            ],
        )
    ]
    if source == 'synthetic':
        if value('global_frame') != 'map':
            raise ValueError('the synthetic scene uses global_frame:=map')
        actions.append(Node(package='rgbd_esdf_nav', executable='synthetic_rgbd',
                            parameters=[{'obstacle': value('obstacle') == 'true'}],
                            output='screen'))
    if source == 'bag':
        actions.append(TimerAction(period=5., actions=[ExecuteProcess(
            cmd=['ros2', 'bag', 'play', str(Path(bag).expanduser()), '--clock',
                 '--rate', str(playback_rate)], output='screen',
        )]))
    if navigation:
        nav2 = Path(get_package_share_directory('nav2_bringup'))
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(nav2 / 'launch' / 'navigation_launch.py')),
            launch_arguments={
                'params_file': value('nav_params') or str(share / 'config' / 'nav2_synthetic.yaml'),
                'use_sim_time': 'true' if use_sim_time else 'false',
                'use_composition': 'False', 'autostart': 'true',
            }.items(),
        ))
    return actions


def generate_launch_description():
    flags = dict(source=['synthetic', 'bag', 'live'])
    defaults = {
        'source': 'synthetic', 'bag': '', 'bag_rate': '1.0', 'navigation': 'false',
        'use_sim_time': 'false', 'use_color': 'true', 'obstacle': 'true',
        'voxel_size': '0.05', 'global_frame': 'map', 'nav_params': '',
        'depth': '/front_stereo_camera/depth/ground_truth',
        'depth_info': '/front_stereo_camera/left/camera_info',
        'color': '/front_stereo_camera/left/image_raw',
        'color_info': '/front_stereo_camera/left/camera_info',
    }
    for key in ('navigation', 'use_sim_time', 'use_color', 'obstacle'):
        flags[key] = ['true', 'false']
    return LaunchDescription([
        DeclareLaunchArgument(name, default_value=default, choices=flags.get(name))
        for name, default in defaults.items()
    ] + [OpaqueFunction(function=configure)])
