#include "exercise.hpp"

#include <cmath>

double ateRmse(const std::vector<gtsam::Pose3>& gt, const std::vector<gtsam::Pose3>& est) {
    double sum = 0.0;
    for (size_t i = 0; i < gt.size(); ++i) sum += (gt[i].translation() - est[i].translation()).squaredNorm();
    return std::sqrt(sum / gt.size());
}

namespace {
// Error of the estimated motion from frame i to frame j
double motionError(const std::vector<gtsam::Pose3>& gt, const std::vector<gtsam::Pose3>& est, size_t i, size_t j) {
    const gtsam::Pose3 E = gt[i].between(gt[j]).between(est[i].between(est[j]));
    return E.translation().norm();
}
}  // namespace

double rpeRmse(const std::vector<gtsam::Pose3>& gt, const std::vector<gtsam::Pose3>& est, int delta) {
    double sum = 0.0;
    size_t m = 0;
    for (size_t i = 0; i + delta < gt.size(); ++i, ++m) sum += std::pow(motionError(gt, est, i, i + delta), 2);
    return m ? std::sqrt(sum / m) : 0.0;
}

double kittiDrift(const std::vector<gtsam::Pose3>& gt, const std::vector<gtsam::Pose3>& est, double length) {
    std::vector<double> dist(gt.size(), 0.0);
    for (size_t i = 1; i < gt.size(); ++i) dist[i] = dist[i - 1] + (gt[i].translation() - gt[i - 1].translation()).norm();

    double sum = 0.0;
    int count = 0;
    for (size_t first = 0; first < gt.size(); first += 10) {
        size_t last = first;
        while (last < gt.size() && dist[last] < dist[first] + length) ++last;
        if (last >= gt.size()) break;
        sum += motionError(gt, est, first, last) / length;
        ++count;
    }
    return count ? 100.0 * sum / count : -1.0;
}
