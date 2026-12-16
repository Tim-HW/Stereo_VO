#pragma once
// Lab 9: from a dataset to your own robot
//
// 1. Calibration: a ROS camera driver publishes a sensor_msgs/msg/CameraInfo next to its images.
//    For a stereo pair, ROS's camera_calibration saves one per camera, left.yaml and right.yaml;
//    the harness loads KITTI's (calibration/kitti_left.yaml and kitti_right.yaml) into two
//    messages. Each holds three matrices as row-major arrays:
//      k  3x3  the raw, distorted image's intrinsics
//      r  3x3  the rotation that rectifies the camera
//      p  3x4  the rectified image's camera:
//                [ fx' 0  cx'  Tx ]
//                [ 0  fy' cy'  0  ]    Tx = 0 for the left camera,
//                [ 0   0   1   0  ]    Tx = -fx' * b for the right one
//    A camera that is not calibrated sends zeros: k[0] == 0.
//
// 2. Frames: VO poses use the optical convention (x right, y down, z forward). ROS robots use
//    REP 103 body axes (x forward, y left, z up). A static transform T_body_cam says where the
//    camera is mounted on the robot.

#include "twin_vo/stereo_config.hpp"

#include <sensor_msgs/msg/camera_info.hpp>

#include <gtsam/geometry/Pose3.h>

#include <string>

// twin_vo runs on rectified images: take fx, fy, cx, cy from the left camera's p and the baseline
// from the right camera's. Other fields keep StereoConfig's defaults. Throw std::runtime_error if
// a camera is not calibrated, or if the right camera's Tx is not negative (left and right swapped).
twin_vo::StereoConfig configFromCameraInfo(const sensor_msgs::msg::CameraInfo& left,
                                           const sensor_msgs::msg::CameraInfo& right);

// Rotation of the optical frame in the body frame, R_body_optical, for a camera looking
// straight ahead: its columns are the optical x, y, z axes written in body coordinates.
gtsam::Rot3 bodyFromOptical();

// The VO gives T_w_c: the camera pose in the first camera's frame. ROS odometry wants
// T_odom_body: the body pose in the first body frame ("odom"). The camera is fixed on the
// body at T_body_cam. Write the subscripts out to find the product.
gtsam::Pose3 toBodyFrame(const gtsam::Pose3& T_w_c, const gtsam::Pose3& T_body_cam);
