"""Real camera + detector launch.

  ros2 launch armor_detector_ros camera.launch.py device:=0

The camera node publishes sensor_msgs/Image on /image_raw; the detector node
subscribes with SensorDataQoS().keep_last(1).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('armor_detector'), 'config', 'camera.yaml')

    device_arg = DeclareLaunchArgument('device', default_value='0')
    width_arg = DeclareLaunchArgument('width', default_value='1280')
    height_arg = DeclareLaunchArgument('height', default_value='1024')
    fps_arg = DeclareLaunchArgument('fps', default_value='60.0')
    exposure_arg = DeclareLaunchArgument(
        'exposure', default_value='-1.0',
        description='manual exposure value passed to cv::CAP_PROP_EXPOSURE; '
                    '-1 keeps the driver default')

    camera = Node(
        package='armor_camera',
        executable='camera_node',
        name='camera_node',
        output='screen',
        parameters=[{
            'device': ParameterValue(LaunchConfiguration('device'), value_type=int),
            'width': ParameterValue(LaunchConfiguration('width'), value_type=int),
            'height': ParameterValue(LaunchConfiguration('height'), value_type=int),
            'fps': ParameterValue(LaunchConfiguration('fps'), value_type=float),
            'exposure': ParameterValue(LaunchConfiguration('exposure'),
                                       value_type=float),
            'gain': -1.0,
            'auto_exposure': True,
            'topic': '/image_raw',
            'frame_id': 'camera_optical_frame',
        }],
    )

    detector = Node(
        package='armor_detector_ros',
        executable='armor_detector_node',
        name='armor_detector',
        output='screen',
        parameters=[{
            'config_file': config,
            'image_topic': '/image_raw',
            'detection_topic': '/armor_detection',
            'result_image_topic': '/armor_detection/image',
            'panel_topic': '/armor_detection/panel',
            'publish_panel': False,
            'qos_depth': 1,
            'snapshot_dir': '/tmp/armor_snapshots',
            'log_every_n': 60,
        }],
    )

    return LaunchDescription([
        device_arg, width_arg, height_arg, fps_arg, exposure_arg, camera, detector])
