"""KITTI monocular visual odometry (LightGlue + optical flow). Scale comes from ground truth.

Example:
  ros2 launch twin_vo kitti_visual_odom_lightglue.launch.py sequence:=00
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

DEFAULT_DATA_ROOT = '/root/ros2_ws/src/twin_vo/documents/data/KITTI'


def launch_setup(context):
    data_root = LaunchConfiguration('data_root').perform(context)
    seq = LaunchConfiguration('sequence').perform(context)
    share = get_package_share_directory('twin_vo')

    return [
        Node(
            package='twin_vo',
            executable='kitti_reader',
            name='kitti_reader',
            output='screen',
            parameters=[{
                'sequence_dir': f'{data_root}/data_odometry_gray/dataset/sequences/{seq}',
                'poses_file': f'{data_root}/data_odometry_poses/dataset/poses/{seq}.txt',
                'publish_right': False,
            }],
        ),
        Node(
            package='twin_vo',
            executable='lightglue_node',
            name='visual_odometry',
            output='screen',
            parameters=[{
                'stereo': False,
                'processing_rate': 30.0,
                'image_topic': '/kitti/camera/image_raw/compressed',
                'pose_topic': '/kitti/pose',
                'calibration_path': os.path.join(share, 'config', 'kitti.yaml'),
                'tracking_method': 'LIGHTGLUE_OPTICAL_FLOW',
                'use_gpu': True,
            }],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('data_root', default_value=DEFAULT_DATA_ROOT),
        DeclareLaunchArgument('sequence', default_value='00'),
        OpaqueFunction(function=launch_setup),
    ])
