#pragma once

#include "twin_vo/stereo_config.hpp"

#include <opencv2/core.hpp>

#include <vector>

namespace twin_vo {

// Where each left-image feature was found in the right image, and the 3D point that gives.
struct StereoMatches {
    std::vector<float> right_u;            // column in the right image; NaN = no match
    std::vector<cv::Point3f> points_cam;   // in the left camera frame (m); z = 0 = no match

    bool hasDepth(size_t i) const { return points_cam[i].z > 0.0f; }
};

// Lesson 2: depth from a rectified stereo pair.
//
// In a rectified pair a point appears on the same row in both images, shifted left in the
// right image by the disparity d. Its depth is z = fx * baseline / d: the baseline is what
// gives metric scale. Each feature is searched for with KLT starting at the same pixel, then
// tracked back to the left image as a check.
class StereoMatcher {
public:
    explicit StereoMatcher(const StereoConfig& config);

    StereoMatches match(const cv::Mat& left, const cv::Mat& right,
                        const std::vector<cv::Point2f>& points) const;

private:
    StereoConfig config_;
    cv::TermCriteria klt_criteria_;
};

}  // namespace twin_vo
