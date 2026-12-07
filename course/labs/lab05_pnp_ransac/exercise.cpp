#include "exercise.hpp"

#include <opencv2/calib3d.hpp>

#include <cmath>
#include <random>

int ransacIterations(double confidence, double inlier_ratio, int sample_size) {
    // TODO: Fischler & Bolles' formula
    (void)confidence;
    (void)inlier_ratio;
    (void)sample_size;
    return 0;
}

std::vector<int> findInliers(const std::vector<cv::Point3f>& points, const std::vector<cv::Point2f>& pixels,
                             const cv::Mat& K, const cv::Mat& rvec, const cv::Mat& tvec, double threshold) {
    // TODO
    (void)points;
    (void)pixels;
    (void)K;
    (void)rvec;
    (void)tvec;
    (void)threshold;
    return {};
}

bool ransacPnP(const std::vector<cv::Point3f>& points, const std::vector<cv::Point2f>& pixels, const cv::Mat& K,
               double threshold, int min_inliers, cv::Mat& rvec, cv::Mat& tvec, std::vector<int>& inliers,
               int max_iterations) {
    // TODO: the RANSAC loop, then the refinement. Use a fixed seed (std::mt19937 rng(42)) so
    // results are repeatable.
    (void)points;
    (void)pixels;
    (void)K;
    (void)threshold;
    (void)min_inliers;
    (void)rvec;
    (void)tvec;
    (void)inliers;
    (void)max_iterations;
    return false;
}

gtsam::Pose3 cameraMotion(const cv::Mat& rvec, const cv::Mat& tvec) {
    // TODO
    (void)rvec;
    (void)tvec;
    return gtsam::Pose3();
}
