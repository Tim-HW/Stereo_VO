#include "exercise.hpp"

#include <fstream>
#include <sstream>
#include <stdexcept>

namespace {
bool readMatrix(const std::string& path, const std::string& label, double P[12]) {
    std::ifstream file(path);
    std::string line;
    while (std::getline(file, line)) {
        if (line.rfind(label, 0) != 0) continue;
        std::istringstream iss(line.substr(label.size()));
        for (int i = 0; i < 12; ++i)
            if (!(iss >> P[i])) return false;
        return true;
    }
    return false;
}
}  // namespace

twin_vo::StereoConfig configFromKittiCalib(const std::string& path) {
    double P0[12], P1[12];
    if (!readMatrix(path, "P0:", P0) || !readMatrix(path, "P1:", P1))
        throw std::runtime_error("no P0/P1 in " + path);
    twin_vo::StereoConfig config;
    config.fx = P0[0];
    config.cx = P0[2];
    config.fy = P0[5];
    config.cy = P0[6];
    config.baseline = -P1[3] / P1[0];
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
