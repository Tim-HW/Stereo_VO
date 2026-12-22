#include "twin_vo/stereo_odometry.hpp"

#include <chrono>
#include <stdexcept>

namespace twin_vo {

namespace {
using Clock = std::chrono::steady_clock;

double millisecondsSince(Clock::time_point t) {
    return std::chrono::duration<double, std::milli>(Clock::now() - t).count();
}
}  // namespace

StereoOdometry::StereoOdometry(const StereoConfig& config)
    : config_(config), matcher_(config), pnp_(config) {
    if (config.bundle_adjustment) ba_ = std::make_unique<SlidingWindowBA>(config);
}

FrameResult StereoOdometry::process(const cv::Mat& left, const cv::Mat& right) {
    if (left.empty() || right.empty() || left.size() != right.size()) {
        throw std::invalid_argument("StereoOdometry::process: empty or mismatched images");
    }
    const auto t_start = Clock::now();
    const int k = frame_count_;
    FrameResult result;
    Features features;
    std::optional<gtsam::Pose3> motion;  // T_{k-1,k}; none for the first frame

    if (k == 0) {
        pose_ = gtsam::Pose3();  // the first camera frame is the world frame
        motion_ = gtsam::Pose3();
        if (ba_) ba_->reset(0, pose_);
    } else {
        // ---------- 1. track the features into the new image
        std::vector<size_t> source;
        features = tracker_.track(prev_left_, left, prev_features_, source);

        // ---------- 2. motion from the tracks that had stereo depth in the previous frame
        std::vector<cv::Point3f> prev_points;  // previous camera frame, metres
        std::vector<cv::Point2f> pixels;       // where they are now
        std::vector<size_t> feature_of;        // index into features
        for (size_t i = 0; i < features.size(); ++i) {
            if (!prev_stereo_.hasDepth(source[i])) continue;
            prev_points.push_back(prev_stereo_.points_cam[source[i]]);
            pixels.push_back(features.points[i]);
            feature_of.push_back(i);
        }

        if (const auto estimate = pnp_.estimate(prev_points, pixels)) {
            motion = estimate->T_prev_curr;
            result.pnp_inliers = static_cast<int>(estimate->inliers.size());
            // Stop tracking the PnP outliers
            std::vector<bool> is_inlier(prev_points.size(), false);
            for (int i : estimate->inliers) is_inlier[i] = true;
            std::vector<bool> keep(features.size(), true);
            for (size_t j = 0; j < prev_points.size(); ++j)
                if (!is_inlier[j]) keep[feature_of[j]] = false;
            features.filter(keep);
        } else {
            motion = motion_;  // constant velocity
            result.pnp_failed = true;
        }
    }
    const gtsam::Pose3 predicted = motion ? pose_.compose(*motion) : pose_;

    // ---------- 3. new corners where tracks were lost, then depth for every feature
    if (static_cast<int>(features.size()) < config_.features_min) {
        tracker_.topUp(left, features, config_.features_max);
    }
    StereoMatches stereo = matcher_.match(left, right, features.points);

    // ---------- 4. refine with bundle adjustment
    gtsam::Pose3 estimate = predicted;
    const auto t_ba = Clock::now();
    if (ba_) {
        const WindowUpdate update = ba_->addFrame(k, predicted, motion, features, stereo);
        estimate = update.pose;
        result.stereo_factors = update.stereo_factors;
        result.new_landmarks = update.new_landmarks;
        result.retired_landmarks = update.retired_landmarks;
        result.covariance = config_.covariance_scale * update.covariance;
        result.smoother_error = update.error;
    }
    result.smoother_ms = millisecondsSince(t_ba);

    // ---------- carry the state to the next frame
    // Snap both back to true rotations. Composing and differencing poses leaves rounding errors
    // in the rotation matrices, and in a run of PnP failures the constant-velocity motion is
    // fed back into itself (motion_ = pose_^-1 * pose_ * motion_), so the error grows about
    // 2.4 times per frame. On KITTI 01, 60 failures in a row took it from 1e-14 to non-finite
    // poses, and bundle adjustment then threw on them.
    auto rigid = [](const gtsam::Pose3& p) {
        return gtsam::Pose3(gtsam::Rot3::ClosestTo(p.rotation().matrix()), p.translation());
    };
    if (k > 0) motion_ = rigid(pose_.between(estimate));
    pose_ = rigid(estimate);
    prev_left_ = left.clone();
    result.features = features.points;
    result.right_u = stereo.right_u;
    prev_features_ = std::move(features);
    prev_stereo_ = std::move(stereo);
    ++frame_count_;

    result.pose = pose_;
    result.motion = motion_;
    result.total_ms = millisecondsSince(t_start);
    return result;
}

}  // namespace twin_vo
