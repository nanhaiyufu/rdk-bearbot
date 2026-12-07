# 精简感知栈：StereoNet + 人体检测（订阅校正左图，零坐标映射）
# 不含 left_crop / hand_lmk / hand_gesture / follow_manager
#
# 相对官方版新增三个可覆盖参数：width / height / calib
#   - 用于把相机与 StereoNet 一起降到 640x544（计算量 1/4），换取 CPU
#   - 默认值与原版完全一致，不传参数时行为不变
import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory, get_package_prefix


def generate_launch_description():
    default_calib = os.path.join(get_package_prefix('mipi_cam'),
                                 'lib/mipi_cam/config/SC132gs_dual_calibration.yaml')
    model = '/home/sunrise/doc/1-camera/config/multitask_body_head_face_hand_kps_960x544.hbm'

    fps = DeclareLaunchArgument('fps', default_value='5.0')
    rot = DeclareLaunchArgument('rotation', default_value='0.0')
    det = DeclareLaunchArgument('det_on', default_value='0')
    width = DeclareLaunchArgument('width', default_value='1280')
    height = DeclareLaunchArgument('height', default_value='1088')
    calib = DeclareLaunchArgument('calib', default_value=default_calib)

    stereonet = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('hobot_stereonet'),
            'launch/stereonet_model_component_no_web.launch.py')),
        launch_arguments={
            'mipi_image_width': LaunchConfiguration('width'),
            'mipi_image_height': LaunchConfiguration('height'),
            'mipi_image_framerate': LaunchConfiguration('fps'),
            'mipi_camera_calibration_file_path': LaunchConfiguration('calib'),
            'mipi_frame_ts_type': 'realtime',
            'mipi_channel': '2',
            'mipi_channel2': '0',
            'mipi_rotation': LaunchConfiguration('rotation'),
            'device_mode': 'dual',
            'dual_combine': '1',
            'use_mipi_cam': 'True',
        }.items())

    det_node = Node(
        package='mono2d_body_detection',
        executable='mono2d_body_detection',
        output='screen',
        condition=__import__('launch.conditions', fromlist=['IfCondition']).IfCondition(
            LaunchConfiguration('det_on')),
        parameters=[{
            'ai_msg_pub_topic_name': '/hobot_mono2d_body_detection',
            'is_shared_mem_sub': 0,
            'ros_img_topic_name': '/StereoNetNode/rectify_left_image',
            'model_file_name': model,
            'model_type': 0,
        }],
        arguments=['--ros-args', '--log-level', 'warn'])

    return LaunchDescription([fps, rot, det, width, height, calib, stereonet, det_node])
