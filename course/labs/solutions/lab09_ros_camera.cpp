#include "exercise.hpp"

#include <stdexcept>

twin_vo::StereoConfig configFromCameraInfo(const sensor_msgs::msg::CameraInfo& left,
                                           const sensor_msgs::msg::CameraInfo& right) {
    if (left.k[0] == 0.0 || left.p[0] == 0.0 || right.k[0] == 0.0 || right.p[0] == 0.0)
        throw std::runtime_error("a camera is not calibrated");
    // the right camera sits at +b along x, so Tx = -fx * b < 0
    if (!(right.p[3] < 0)) throw std::runtime_error("the right camera has Tx >= 0: left and right swapped?");
    twin_vo::StereoConfig config;
    config.fx = left.p[0];
    config.cx = left.p[2];
    config.fy = left.p[5];
    config.cy = left.p[6];
    config.baseline = -right.p[3] / right.p[0];
    return config;
}

gtsam::Rot3 bodyFromOptical() {
    // optical x (right) = body -y, optical y (down) = body -z, optical z (forward) = body x
    return gtsam::Rot3(0, 0, 1,
                       -1, 0, 0,
                       0, -1, 0);
}

gtsam::Pose3 toBodyFrame(const gtsam::Pose3& T_w_c, const gtsam::Pose3& T_body_cam) {
    // T_odom_body(t) = T_body_cam (at start) * T_w_c(t) * T_cam_body
    return T_body_cam * T_w_c * T_body_cam.inverse();
}
