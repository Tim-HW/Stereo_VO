"""KITTI stereo visual odometry: metric scale from the stereo pair, no ground truth needed.

Arguments:
  data_root   folder holding data_odometry_gray/ and data_odometry_poses/
  sequence    KITTI sequence number (default 00)
  ground_truth  publish ground truth for display/evaluation (true/false)
  trajectory_output  where to write the estimated poses (frame index + KITTI 3x4)
  display     show the Features and Trajectory windows (true/false)
  rviz        open RViz: the camera, its path and the bundle adjustment window in 3D (true/false)

Publishes nav_msgs/Odometry on /stereo_vo/odometry and TF odom -> camera_optical, plus two static
transforms for viewing: map -> odom turns the optical frame (z forward, y down) to z up, and
camera_optical -> camera_link is the camera in the same z-up convention, for RViz to follow.

Example:
  ros2 launch twin_vo kitti_stereo_vo.launch.py sequence:=00
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

DEFAULT_DATA_ROOT = '/root/ros2_ws/src/twin_vo/doc/data/KITTI'


def launch_setup(context):
    data_root = LaunchConfiguration('data_root').perform(context)
    seq = LaunchConfiguration('sequence').perform(context)
    ground_truth = LaunchConfiguration('ground_truth').perform(context).lower() == 'true'
    output = LaunchConfiguration('trajectory_output').perform(context)
    if not output:
        output = os.path.expanduser(f'~/ros2_ws/results/stereo_{seq}.txt')
    share = get_package_share_directory('twin_vo')
    # Optical (x right, y down, z forward) -> ROS body (x forward, y left, z up): roll -90, yaw -90
    optical = ['--qx', '-0.5', '--qy', '0.5', '--qz', '-0.5', '--qw', '0.5']
    body = ['--qx', '0.5', '--qy', '-0.5', '--qz', '0.5', '--qw', '0.5']  # the inverse

    return [
        Node(package='tf2_ros', executable='static_transform_publisher', name='map_to_odom',
             arguments=optical + ['--frame-id', 'map', '--child-frame-id', 'odom']),
        Node(package='tf2_ros', executable='static_transform_publisher', name='camera_link',
             arguments=body + ['--frame-id', 'camera_optical', '--child-frame-id', 'camera_link']),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', os.path.join(share, 'rviz', 'twin_vo.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
        Node(
            package='twin_vo',
            executable='kitti_reader',
            name='kitti_reader',
            output='screen',
            parameters=[{
                'sequence_dir': f'{data_root}/data_odometry_gray/dataset/sequences/{seq}',
                'poses_file': f'{data_root}/data_odometry_poses/dataset/poses/{seq}.txt',
                'fps': float(LaunchConfiguration('fps').perform(context)),
                'publish_right': True,
                'publish_pose': ground_truth,
            }],
        ),
        Node(
            package='twin_vo',
            executable='stereo_vo_node',
            name='stereo_vo',
            output='screen',
            parameters=[{
                'left_topic': '/kitti/camera/image_raw/compressed',
                'right_topic': '/kitti/camera_right/image_raw/compressed',
                'compressed': True,
                'ground_truth_topic': '/kitti/pose' if ground_truth else '',
                'calibration_path': os.path.join(share, 'config', 'kitti.yaml'),
                # each sequence's own camera: KITTI used three calibrations
                'kitti_calib_path': f'{data_root}/data_odometry_gray/dataset/sequences/{seq}/calib.txt',
                'trajectory_output': output,
                'display': LaunchConfiguration('display').perform(context).lower() == 'true',
            }],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('data_root', default_value=DEFAULT_DATA_ROOT),
        DeclareLaunchArgument('sequence', default_value='00'),
        DeclareLaunchArgument('fps', default_value='10.0'),
        DeclareLaunchArgument('ground_truth', default_value='true'),
        DeclareLaunchArgument('trajectory_output', default_value=''),
        DeclareLaunchArgument('display', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        OpaqueFunction(function=launch_setup),
    ])
