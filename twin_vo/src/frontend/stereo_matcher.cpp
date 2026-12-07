#include "twin_vo/frontend/stereo_matcher.hpp"

#include <opencv2/video/tracking.hpp>

#include <cmath>
#include <limits>

namespace twin_vo {

namespace {
constexpr float kMaxRowDiff = 1.5f;         // px, images are rectified
constexpr float kMinDisparity = 1.0f;       // px
constexpr float kMaxDisparity = 250.0f;     // px
constexpr float kMaxRoundTripError = 1.0f;  // px
const cv::Size kKltWindow(21, 21);
constexpr int kKltLevels = 3;
}  // namespace

StereoMatcher::StereoMatcher(const StereoConfig& config)
    : config_(config), klt_criteria_(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 30, 0.01) {}

StereoMatches StereoMatcher::match(const cv::Mat& left, const cv::Mat& right,
                                   const std::vector<cv::Point2f>& points) const {
    const size_t n = points.size();
    StereoMatches m;
    m.right_u.assign(n, std::numeric_limits<float>::quiet_NaN());
    m.points_cam.assign(n, cv::Point3f(0.0f, 0.0f, 0.0f));
    if (n == 0) return m;

    // Left -> right, starting at the same pixel, then back for a consistency check
    std::vector<cv::Point2f> in_right = points, back = points;
    std::vector<uchar> ok, ok_back;
    std::vector<float> err;
    cv::calcOpticalFlowPyrLK(left, right, points, in_right, ok, err, kKltWindow, kKltLevels,
                             klt_criteria_, cv::OPTFLOW_USE_INITIAL_FLOW);
    cv::calcOpticalFlowPyrLK(right, left, in_right, back, ok_back, err, kKltWindow, kKltLevels,
                             klt_criteria_, cv::OPTFLOW_USE_INITIAL_FLOW);

    for (size_t i = 0; i < n; ++i) {
        if (!ok[i] || !ok_back[i]) continue;
        const float disparity = points[i].x - in_right[i].x;
        if (std::abs(in_right[i].y - points[i].y) > kMaxRowDiff) continue;
        if (disparity < kMinDisparity || disparity > kMaxDisparity) continue;
        if (cv::norm(back[i] - points[i]) > kMaxRoundTripError) continue;

        const double z = config_.fx * config_.baseline / disparity;
        if (z > config_.max_depth) continue;

        // Back-project the left pixel to depth z
        m.right_u[i] = in_right[i].x;
        m.points_cam[i] = cv::Point3f(static_cast<float>((points[i].x - config_.cx) * z / config_.fx),
                                      static_cast<float>((points[i].y - config_.cy) * z / config_.fy),
                                      static_cast<float>(z));
    }
    return m;
}

}  // namespace twin_vo
