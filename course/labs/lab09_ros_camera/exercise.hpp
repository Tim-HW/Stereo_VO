#pragma once
// Lab 9: from a dataset to your own robot
//
// 1. Calibration: KITTI's calib.txt has one rectified 3x4 projection matrix per camera,
//      P = [ fx  0 cx  -fx*b ]
//          [  0 fy cy    0   ]      (b = 0 for the left camera P0, b = baseline for P1)
//          [  0  0  1    0   ]
//    as 12 numbers after a label, row by row:  "P1: fx 0 cx -fx*b 0 fy cy 0 0 0 1 0".
//
// 2. Frames: VO poses use the optical convention (x right, y down, z forward). ROS robots use
//    REP 103 body axes (x forward, y left, z up). A static transform T_body_cam says where the
//    camera is mounted on the robot.

#include "twin_vo/stereo_config.hpp"

#include <gtsam/geometry/Pose3.h>

#include <string>

// Read fx, fy, cx, cy from the "P0:" line and the baseline from the "P1:" line of a KITTI
// calib.txt. Other fields keep StereoConfig's defaults. Throw std::runtime_error if a line is missing.
twin_vo::StereoConfig configFromKittiCalib(const std::string& path);

// Rotation of the optical frame in the body frame, R_body_optical, for a camera looking
// straight ahead: its columns are the optical x, y, z axes written in body coordinates.
gtsam::Rot3 bodyFromOptical();

// The VO gives T_w_c: the camera pose in the first camera's frame. ROS odometry wants
// T_odom_body: the body pose in the first body frame ("odom"). The camera is fixed on the
// body at T_body_cam. Write the subscripts out to find the product.
gtsam::Pose3 toBodyFrame(const gtsam::Pose3& T_w_c, const gtsam::Pose3& T_body_cam);
