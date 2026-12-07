# Copyright 2026
# 生产模式：感知 + follow_manager + voice_alert（无 Web / 无录包）

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    bringup_share = get_package_share_directory('follow_bringup')
    params_file = LaunchConfiguration('params_file').perform(context)
    ws_root = LaunchConfiguration('ws_root').perform(context)

    perception = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, 'launch/follow_perception.launch.py')),
        launch_arguments={
            'mipi_image_width': LaunchConfiguration('mipi_image_width'),
            'mipi_image_height': LaunchConfiguration('mipi_image_height'),
            'mipi_image_framerate': LaunchConfiguration('mipi_image_framerate'),
            'mipi_channel': LaunchConfiguration('mipi_channel'),
            'mipi_channel2': LaunchConfiguration('mipi_channel2'),
            'mipi_rotation': LaunchConfiguration('mipi_rotation'),
            'dual_combine': LaunchConfiguration('dual_combine'),
        }.items()
    )

    # 在含 config/ 的目录语义下启动；节点参数里已用绝对模型路径
    follow_manager = Node(
        package='follow_manager',
        executable='follow_manager',
        output='screen',
        parameters=[params_file],
    )
    voice = Node(
        package='voice_alert',
        executable='voice_alert',
        output='screen',
        parameters=[params_file],
    )
    return [perception, follow_manager, voice]


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('follow_bringup'), 'config/follow_params.yaml')
    default_ws = os.environ.get('FOLLOW_WS_ROOT', '/home/sunrise/doc/1-camera')

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('ws_root', default_value=default_ws),
        DeclareLaunchArgument('mipi_image_width', default_value='1280'),
        DeclareLaunchArgument('mipi_image_height', default_value='1088'),
        DeclareLaunchArgument('mipi_image_framerate', default_value='15.0'),
        DeclareLaunchArgument('mipi_channel', default_value='0'),
        DeclareLaunchArgument('mipi_channel2', default_value='2'),
        DeclareLaunchArgument('mipi_rotation', default_value='270.0'),
        DeclareLaunchArgument('dual_combine', default_value='1'),
        OpaqueFunction(function=_launch_setup),
    ])
