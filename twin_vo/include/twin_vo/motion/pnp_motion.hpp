#pragma once

#include "twin_vo/stereo_config.hpp"

#include <gtsam/geometry/Pose3.h>
#include <opencv2/core.hpp>

#include <optional>
#include <vector>

namespace twin_vo {

struct MotionEstimate {
    gtsam::Pose3 T_prev_curr;   // camera motion: current camera pose in the previous camera frame
    std::vector<int> inliers;   // indices into the input correspondences
};

// Lesson 3: camera motion from 3D-2D correspondences (Perspective-n-Point).
//
// The previous frame's stereo points are known in 3D, in metres; their pixels in the current
// image fix where the current camera must be. RANSAC rejects wrong tracks, then
// Levenberg-Marquardt refines the pose on the inliers.
class PnpMotion {
public:
    explicit PnpMotion(const StereoConfig& config);

    // Empty if there are too few correspondences or inliers.
    std::optional<MotionEstimate> estimate(const std::vector<cv::Point3f>& prev_points_cam,
                                           const std::vector<cv::Point2f>& curr_pixels) const;

private:
    cv::Mat camera_matrix_;
    int min_inliers_;
};

}  // namespace twin_vo
