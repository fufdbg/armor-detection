"""Camera + detector demo launch.

Image source: armor_camera/image_player (or the real camera node).
Run from the workspace root so the relative demo image dir resolves, e.g.:

  ros2 launch armor_detector_ros demo.launch.py image_dir:=assets/demo_sequence

This launch is the headless equivalent of the physical demo: the same node,
the same core library and the same message contract.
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
        get_package_share_directory('armor_detector'), 'config', 'offline.yaml')
    demo_dir = os.environ.get('ARMOR_DEMO_DIR', 'assets/demo_sequence')

    image_dir_arg = DeclareLaunchArgument(
        'image_dir', default_value=demo_dir,
        description='directory with demo frames (played in name order)')
    fps_arg = DeclareLaunchArgument('fps', default_value='30.0')
    frames_arg = DeclareLaunchArgument(
        'frames_per_image', default_value='30',
        description='how many frames each demo image is held for')
    loop_arg = DeclareLaunchArgument('loop', default_value='true')

    player = Node(
        package='armor_camera',
        executable='image_player',
        name='image_player',
        output='screen',
        parameters=[{
            'image_dir': LaunchConfiguration('image_dir'),
            'fps': ParameterValue(LaunchConfiguration('fps'), value_type=float),
            'frames_per_image': ParameterValue(
                LaunchConfiguration('frames_per_image'), value_type=int),
            'loop': ParameterValue(LaunchConfiguration('loop'), value_type=bool),
            'topic': '/image_raw',
            'frame_id': 'demo_camera',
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
            'publish_panel': True,
            'qos_depth': 1,
            'snapshot_dir': '/tmp/armor_snapshots',
            'log_every_n': 30,
        }],
    )

    return LaunchDescription([
        image_dir_arg, fps_arg, frames_arg, loop_arg, player, detector])
