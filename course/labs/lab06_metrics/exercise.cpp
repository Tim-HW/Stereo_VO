#include "exercise.hpp"

#include <cmath>

double ateRmse(const std::vector<gtsam::Pose3>& gt, const std::vector<gtsam::Pose3>& est) {
    // TODO
    (void)gt;
    (void)est;
    return -1.0;
}

double rpeRmse(const std::vector<gtsam::Pose3>& gt, const std::vector<gtsam::Pose3>& est, int delta) {
    // TODO
    (void)gt;
    (void)est;
    (void)delta;
    return -1.0;
}

double kittiDrift(const std::vector<gtsam::Pose3>& gt, const std::vector<gtsam::Pose3>& est, double length) {
    // TODO: first compute the distance driven up to each frame, along the ground truth
    (void)gt;
    (void)est;
    (void)length;
    return -1.0;
}
