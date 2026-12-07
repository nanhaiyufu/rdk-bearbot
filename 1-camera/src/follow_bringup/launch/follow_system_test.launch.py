# Copyright 2026
# 测试模式：生产链路 + TROS Web(8000/8080) + 可选 rosbag 提示

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = get_package_share_directory('follow_bringup')
    default_params = os.path.join(bringup_share, 'config/follow_params.yaml')
    default_ws = os.environ.get('FOLLOW_WS_ROOT', '/home/sunrise/doc/1-camera')
    bag_dir = os.path.join(default_ws, 'bags')

    system = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, 'launch/follow_system.launch.py')),
        launch_arguments={
            'params_file': LaunchConfiguration('params_file'),
            'ws_root': LaunchConfiguration('ws_root'),
            'mipi_image_width': LaunchConfiguration('mipi_image_width'),
            'mipi_image_height': LaunchConfiguration('mipi_image_height'),
            'mipi_image_framerate': LaunchConfiguration('mipi_image_framerate'),
            'mipi_channel': LaunchConfiguration('mipi_channel'),
            'mipi_channel2': LaunchConfiguration('mipi_channel2'),
            'mipi_rotation': LaunchConfiguration('mipi_rotation'),
            'dual_combine': LaunchConfiguration('dual_combine'),
        }.items()
    )

    # 左目/可视化 → JPEG → Web
    jpeg_codec = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('hobot_codec'),
                'launch/hobot_codec_encode.launch.py')),
        launch_arguments={
            'codec_in_mode': 'ros',
            'codec_in_format': 'nv12',
            'codec_out_mode': 'ros',
            'codec_sub_topic': LaunchConfiguration('web_image_topic'),
            'codec_pub_topic': '/image',
        }.items()
    )

    web = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('websocket'),
                'launch/websocket.launch.py')),
        launch_arguments={
            'websocket_image_topic': '/image',
            'websocket_smart_topic': LaunchConfiguration('smart_topic'),
            'websocket_only_show_image': LaunchConfiguration('only_show_image'),
        }.items()
    )

    # 含原图的录包（可选）
    bag_record = ExecuteProcess(
        condition=IfCondition(LaunchConfiguration('enable_bag')),
        cmd=[
            'ros2', 'bag', 'record', '-o',
            LaunchConfiguration('bag_output'),
            '/follow_manager/status',
            '/cmd_vel',
            '/hobot_mono2d_body_detection',
            '/hobot_hand_gesture_detection',
            '/StereoNetNode/stereonet_depth',
            '/StereoNetNode/origin_left_image',
            '/image_left_raw',
            '/image',
        ],
        output='screen',
        cwd=bag_dir,
    )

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
        DeclareLaunchArgument(
            'web_image_topic',
            default_value='/image_combine_raw',
            description='Web 预览源图（双目拼接，帧率高；勿用慢速 left_crop）'),
        DeclareLaunchArgument(
            'smart_topic',
            default_value='/hobot_mono2d_body_detection',
            description='Web 叠加的 AI 话题（人体检测比手势更稳）'),
        DeclareLaunchArgument(
            'only_show_image',
            default_value='False',
            description='True 则 Web 只显示图像不强制等 AI'),
        DeclareLaunchArgument('enable_bag', default_value='false'),
        DeclareLaunchArgument(
            'bag_output',
            default_value=os.path.join(bag_dir, 'follow_test')),
        system,
        jpeg_codec,
        web,
        bag_record,
    ])
