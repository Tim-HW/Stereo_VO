#include "exercise.hpp"

#include <opencv2/calib3d.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>

int ransacIterations(double confidence, double inlier_ratio, int sample_size) {
    const double all_inliers = std::pow(inlier_ratio, sample_size);  // P(one sample is clean)
    if (all_inliers >= 1.0) return 1;
    if (all_inliers <= 0.0) return std::numeric_limits<int>::max();
    return static_cast<int>(std::ceil(std::log(1.0 - confidence) / std::log(1.0 - all_inliers)));
}

std::vector<int> findInliers(const std::vector<cv::Point3f>& points, const std::vector<cv::Point2f>& pixels,
                             const cv::Mat& K, const cv::Mat& rvec, const cv::Mat& tvec, double threshold) {
    std::vector<cv::Point2f> projected;
    cv::projectPoints(points, rvec, tvec, K, cv::noArray(), projected);
    std::vector<int> inliers;
    for (size_t i = 0; i < points.size(); ++i)
        if (cv::norm(projected[i] - pixels[i]) <= threshold) inliers.push_back(static_cast<int>(i));
    return inliers;
}

bool ransacPnP(const std::vector<cv::Point3f>& points, const std::vector<cv::Point2f>& pixels, const cv::Mat& K,
               double threshold, int min_inliers, cv::Mat& rvec, cv::Mat& tvec, std::vector<int>& inliers,
               int max_iterations) {
    const int n = static_cast<int>(points.size());
    if (n < 4) return false;
    std::mt19937 rng(42);
    std::vector<int> index(n);
    for (int i = 0; i < n; ++i) index[i] = i;

    inliers.clear();
    cv::Mat best_r, best_t;
    int iterations = max_iterations;
    for (int it = 0; it < iterations; ++it) {
        // 4 distinct indices: a partial Fisher-Yates shuffle
        for (int k = 0; k < 4; ++k) std::swap(index[k], index[k + rng() % (n - k)]);
        std::vector<cv::Point3f> obj{points[index[0]], points[index[1]], points[index[2]], points[index[3]]};
        std::vector<cv::Point2f> img{pixels[index[0]], pixels[index[1]], pixels[index[2]], pixels[index[3]]};
        cv::Mat r, t;
        if (!cv::solvePnP(obj, img, K, cv::noArray(), r, t, false, cv::SOLVEPNP_AP3P)) continue;
        const auto in = findInliers(points, pixels, K, r, t, threshold);
        if (in.size() > inliers.size()) {
            inliers = in;
            best_r = r;
            best_t = t;
            iterations = std::min(max_iterations, ransacIterations(0.999, double(in.size()) / n, 4));
        }
    }
    if (static_cast<int>(inliers.size()) < min_inliers) return false;

    std::vector<cv::Point3f> obj;
    std::vector<cv::Point2f> img;
    for (int i : inliers) {
        obj.push_back(points[i]);
        img.push_back(pixels[i]);
    }
    rvec = best_r.clone();
    tvec = best_t.clone();
    cv::solvePnP(obj, img, K, cv::noArray(), rvec, tvec, true, cv::SOLVEPNP_ITERATIVE);
    inliers = findInliers(points, pixels, K, rvec, tvec, threshold);
    return static_cast<int>(inliers.size()) >= min_inliers;
}

gtsam::Pose3 cameraMotion(const cv::Mat& rvec, const cv::Mat& tvec) {
    cv::Mat R;
    cv::Rodrigues(rvec, R);
    gtsam::Matrix3 Rg;
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) Rg(r, c) = R.at<double>(r, c);
    const gtsam::Pose3 T_curr_prev(gtsam::Rot3(Rg),
                                   gtsam::Point3(tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2)));
    return T_curr_prev.inverse();
}
