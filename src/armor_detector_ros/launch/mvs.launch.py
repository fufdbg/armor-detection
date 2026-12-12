"""Hikrobot USB3 Vision camera (MVS SDK) + armor detector.

  ros2 launch armor_detector_ros mvs.launch.py serial:=DA1234567 exposure_us:=1500

The MV-CA013-21UC does not appear as /dev/video*, so this launch uses
mvs_camera_node instead of camera_node. The detector node and the message
contract are exactly the same as in camera.launch.py.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory('armor_detector'), 'config', 'camera.yaml')

    config_arg = DeclareLaunchArgument(
        'config', default_value=default_config,
        description='detector parameter file (camera.yaml or camera_dim.yaml)')
    serial_arg = DeclareLaunchArgument(
        'serial', default_value='', description='camera serial, empty = first device')
    exposure_arg = DeclareLaunchArgument(
        'exposure_us', default_value='-1.0',
        description='manual exposure in microseconds, -1 keeps the current value')
    gain_arg = DeclareLaunchArgument(
        'gain_db', default_value='-1.0', description='manual gain in dB, -1 keeps')
    fps_arg = DeclareLaunchArgument(
        'fps', default_value='-1.0', description='acquisition frame rate, -1 keeps')
    width_arg = DeclareLaunchArgument('width', default_value='0')
    height_arg = DeclareLaunchArgument('height', default_value='0')

    camera = Node(
        package='armor_camera',
        executable='mvs_camera_node',
        name='mvs_camera_node',
        output='screen',
        parameters=[{
            'serial': LaunchConfiguration('serial'),
            'exposure_us': ParameterValue(LaunchConfiguration('exposure_us'),
                                          value_type=float),
            'gain_db': ParameterValue(LaunchConfiguration('gain_db'), value_type=float),
            'fps': ParameterValue(LaunchConfiguration('fps'), value_type=float),
            'width': ParameterValue(LaunchConfiguration('width'), value_type=int),
            'height': ParameterValue(LaunchConfiguration('height'), value_type=int),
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
            'config_file': LaunchConfiguration('config'),
            'image_topic': '/image_raw',
            'detection_topic': '/armor_detection',
            'result_image_topic': '/armor_detection/image',
            'panel_topic': '/armor_detection/panel',
            'publish_panel': True,
            'qos_depth': 1,
            'snapshot_dir': '/tmp/armor_snapshots',
            'log_every_n': 30,
        }],
    )

    return LaunchDescription([
        config_arg, serial_arg, exposure_arg, gain_arg, fps_arg, width_arg, height_arg,
        camera, detector])
