#pragma once

#include "twin_vo/backend/sliding_window_ba.hpp"
#include "twin_vo/frontend/feature_tracker.hpp"
#include "twin_vo/frontend/stereo_matcher.hpp"
#include "twin_vo/motion/pnp_motion.hpp"
#include "twin_vo/stereo_config.hpp"

#include <gtsam/geometry/Pose3.h>
#include <opencv2/core.hpp>

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace twin_vo {

// What happened in one frame: the pose, plus what a viewer or logger may want to show.
struct FrameResult {
    gtsam::Pose3 pose;                  // camera-to-world; world = first camera frame
    // Covariance of pose from bundle adjustment: rotation (rad) then translation (m), as a
    // perturbation in the camera frame (pose * Exp(delta), GTSAM's Pose3 convention).
    // Grows with distance travelled, like the drift. Multiplied by covariance_scale.
    // None when bundle adjustment is off.
    std::optional<gtsam::Matrix6> covariance;
    gtsam::Pose3 motion;                // final motion since the previous frame

    std::vector<cv::Point2f> features;  // tracked features in the left image
    std::vector<float> right_u;         // their column in the right image; NaN = no depth

    int stereo_factors = 0;             // stereo observations added to the graph
    int new_landmarks = 0;
    int retired_landmarks = 0;          // disagreed with a new sighting, see SlidingWindowBA
    int pnp_inliers = 0;
    bool pnp_failed = false;            // motion came from the constant-velocity model
    std::string smoother_error;         // non-empty if the window was restarted

    double total_ms = 0.0;
    double smoother_ms = 0.0;
};

// Lesson 5: the full pipeline. Per frame k:
//   1. FeatureTracker   follows the features of left image k-1 into left image k
//   2. PnpMotion        3D points of frame k-1 + their pixels in frame k -> motion in metres
//   3. FeatureTracker   tops the features up; StereoMatcher finds them in the right image
//   4. SlidingWindowBA  refines the pose with the recent frames (unless bundle_adjustment is off)
//
// Scale comes from the stereo baseline only: no GPS, IMU or ground truth.
class StereoOdometry {
public:
    explicit StereoOdometry(const StereoConfig& config);

    // Grayscale, rectified left and right images taken at the same time.
    FrameResult process(const cv::Mat& left, const cv::Mat& right);

    const gtsam::Pose3& pose() const { return pose_; }
    int frameCount() const { return frame_count_; }
    const StereoConfig& config() const { return config_; }
    // Poses and landmarks of the bundle adjustment window, for display (empty when it is off)
    WindowState window() const { return ba_ ? ba_->window() : WindowState{}; }

private:
    StereoConfig config_;
    FeatureTracker tracker_;
    StereoMatcher matcher_;
    PnpMotion pnp_;
    std::unique_ptr<SlidingWindowBA> ba_;  // null when bundle adjustment is off

    // Carried from one frame to the next
    int frame_count_ = 0;
    gtsam::Pose3 pose_;                    // pose of the previous frame
    gtsam::Pose3 motion_;                  // previous motion, the constant-velocity fallback
    cv::Mat prev_left_;
    Features prev_features_;
    StereoMatches prev_stereo_;
};

}  // namespace twin_vo
