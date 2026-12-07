# Copyright 2026
# 感知链路：GS130W 双目 Stereonet + 左目 mono2d + 手势（不含 Web）

import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    workspace_root = os.environ.get('FOLLOW_WS_ROOT', os.getcwd())
    config_dir = os.path.join(workspace_root, 'config')

    calib_default = os.path.join(
        get_package_prefix('mipi_cam'), 'lib/mipi_cam/config/SC132gs_dual_calibration.yaml')

    mipi_w = DeclareLaunchArgument('mipi_image_width', default_value='1280')
    mipi_h = DeclareLaunchArgument('mipi_image_height', default_value='1088')
    mipi_fps = DeclareLaunchArgument('mipi_image_framerate', default_value='15.0')
    mipi_calib = DeclareLaunchArgument(
        'mipi_camera_calibration_file_path', default_value=calib_default)
    mipi_ts = DeclareLaunchArgument(
        'mipi_frame_ts_type',
        default_value='realtime',
        description='realtime 避免 Stereonet 图像/camera_info 时间戳不同步')
    # 若日志出现 top is not left image，对调 channel/channel2 或检查模组标定
    mipi_ch = DeclareLaunchArgument('mipi_channel', default_value='0')
    mipi_ch2 = DeclareLaunchArgument('mipi_channel2', default_value='2')
    mipi_rotation = DeclareLaunchArgument(
        'mipi_rotation',
        default_value='270.0',
        description='SC132GS 原生竖图，水平安装模组常用 270')
    dual_combine = DeclareLaunchArgument(
        'dual_combine',
        default_value='1',
        description='Stereonet 需要上下拼接(1)；裁左目由 left_crop 完成')
    left_image_topic = DeclareLaunchArgument(
        'left_image_topic',
        default_value='/follow/left_image',
        description='左目图像（由 left_crop 从上半幅 combine 裁出）')

    # 双目 + Stereonet（无 Web）
    stereonet = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('hobot_stereonet'),
                'launch/stereonet_model_component_no_web.launch.py')),
        launch_arguments={
            'mipi_image_width': LaunchConfiguration('mipi_image_width'),
            'mipi_image_height': LaunchConfiguration('mipi_image_height'),
            'mipi_image_framerate': LaunchConfiguration('mipi_image_framerate'),
            'mipi_camera_calibration_file_path': LaunchConfiguration(
                'mipi_camera_calibration_file_path'),
            'mipi_frame_ts_type': LaunchConfiguration('mipi_frame_ts_type'),
            # GS130W 实测：默认 2/0 会报 top is not left，当前默认 0/2；若仍报错再试 2/0
            'mipi_channel': LaunchConfiguration('mipi_channel'),
            'mipi_channel2': LaunchConfiguration('mipi_channel2'),
            'mipi_rotation': LaunchConfiguration('mipi_rotation'),
            'device_mode': 'dual',
            'dual_combine': LaunchConfiguration('dual_combine'),
            'use_mipi_cam': 'True',
        }.items()
    )

    crop_side = DeclareLaunchArgument(
        'crop_side',
        default_value='bottom',
        description='top|bottom；Stereonet 报 top is not left 时用 bottom')
    left_crop = Node(
        package='follow_bringup',
        executable='left_crop',
        output='screen',
        parameters=[{
            'input_topic': '/image_combine_raw',
            'output_topic': '/follow/left_image',
            'crop_side': LaunchConfiguration('crop_side'),
            'max_fps': 10.0,
        }],
    )

    mono2d = Node(
        package='mono2d_body_detection',
        executable='mono2d_body_detection',
        output='screen',
        parameters=[{
            'ai_msg_pub_topic_name': '/hobot_mono2d_body_detection',
            'is_shared_mem_sub': 0,
            'ros_img_topic_name': LaunchConfiguration('left_image_topic'),
            'model_file_name': os.path.join(
                config_dir, 'multitask_body_head_face_hand_kps_960x544.hbm'),
            'model_type': 0,  # fasterRcnn multitask
        }],
        arguments=['--ros-args', '--log-level', 'warn'],
    )

    hand_lmk = Node(
        package='hand_lmk_detection',
        executable='hand_lmk_detection',
        output='screen',
        parameters=[{
            'ai_msg_pub_topic_name': '/hobot_hand_lmk_detection',
            'ai_msg_sub_topic_name': '/hobot_mono2d_body_detection',
            'model_file_name': os.path.join(config_dir, 'handLMKs.hbm'),
        }],
        arguments=['--ros-args', '--log-level', 'warn'],
    )

    hand_gesture = Node(
        package='hand_gesture_detection',
        executable='hand_gesture_detection',
        output='screen',
        parameters=[{
            'ai_msg_pub_topic_name': '/hobot_hand_gesture_detection',
            'ai_msg_sub_topic_name': '/hobot_hand_lmk_detection',
            'is_dynamic_gesture': False,
            'time_interval_sec': 0.25,
        }],
        arguments=['--ros-args', '--log-level', 'warn'],
    )

    return LaunchDescription([
        # 保证相对 config/ 也能找到模型
        SetEnvironmentVariable('FOLLOW_WS_ROOT', workspace_root),
        mipi_w, mipi_h, mipi_fps, mipi_calib, mipi_ts, mipi_ch, mipi_ch2, mipi_rotation,
        dual_combine, left_image_topic, crop_side,
        stereonet,
        left_crop,
        mono2d,
        hand_lmk,
        hand_gesture,
    ])
