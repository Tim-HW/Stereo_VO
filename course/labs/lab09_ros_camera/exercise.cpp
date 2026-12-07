#include "exercise.hpp"

#include <fstream>
#include <sstream>
#include <stdexcept>

twin_vo::StereoConfig configFromKittiCalib(const std::string& path) {
    twin_vo::StereoConfig config;
    // TODO: find the "P0:" and "P1:" lines, read their 12 numbers
    (void)path;
    return config;
}

gtsam::Rot3 bodyFromOptical() {
    // TODO: gtsam::Rot3(r00, r01, r02, r10, r11, r12, r20, r21, r22) takes the matrix row by row
    return gtsam::Rot3();
}

gtsam::Pose3 toBodyFrame(const gtsam::Pose3& T_w_c, const gtsam::Pose3& T_body_cam) {
    // TODO: odom = the body frame at the first image, w = the camera frame at the first image
    (void)T_body_cam;
    return T_w_c;
}
