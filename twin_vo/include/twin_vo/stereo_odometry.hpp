#pragma once

#include "twin_vo/stereo_config.hpp"

#include <gtsam/geometry/Cal3_S2Stereo.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/IncrementalFixedLagSmoother.h>
#include <opencv2/features2d.hpp>

#include <map>
#include <memory>
#include <string>
#include <vector>

namespace twin_vo {

// What happened in one frame: the pose, plus what a viewer or logger may want to show.
struct FrameResult {
    gtsam::Pose3 pose;                  // camera-to-world; world = first camera frame
    gtsam::Pose3 motion;                // smoothed motion since the previous frame

    std::vector<cv::Point2f> features;  // tracked features in the left image
    std::vector<float> right_u;         // their column in the right image; NaN = no depth

    int stereo_factors = 0;             // stereo observations added to the graph
    int new_landmarks = 0;
    int pnp_inliers = 0;
    bool pnp_failed = false;            // motion came from the constant-velocity model
    std::string smoother_error;         // non-empty if the window was restarted

    double total_ms = 0.0;
    double smoother_ms = 0.0;
};

// Stereo visual odometry with a GTSAM fixed-lag bundle adjustment.
//
// Per frame k:
//   1. Track the left features of frame k-1 into frame k (KLT, forward-backward checked)
//   2. Motion in metres: 3D points of frame k-1 (stereo depth) and their pixels in frame k
//      give PnP RANSAC
//   3. Top up the features with FAST, then match every feature from left to right
//   4. Factor graph: pose X(k), a weak motion factor from PnP, and one stereo factor per
//      observation. An IncrementalFixedLagSmoother keeps the last `smoother_lag_frames`
//      frames and marginalizes older poses and landmarks.
//
// Scale comes from the stereo baseline only.
class StereoOdometry {
public:
    explicit StereoOdometry(const StereoConfig& config);

    // Grayscale, rectified left and right images taken at the same time.
    FrameResult process(const cv::Mat& left, const cv::Mat& right);

    const gtsam::Pose3& pose() const { return last_pose_; }
    int frameCount() const { return frame_count_; }
    const StereoConfig& config() const { return config_; }

private:
    struct StereoObservation {
        int frame;
        float uL, uR, v;
    };

    void resetSmoother(int frame, const gtsam::Pose3& pose);
    void stereoMatch(const cv::Mat& left, const cv::Mat& right,
                     const std::vector<cv::Point2f>& pts, std::vector<float>& right_u,
                     std::vector<cv::Point3f>& points_cam) const;
    bool estimateMotionPnP(const std::vector<cv::Point3f>& prev_points_cam,
                           const std::vector<cv::Point2f>& curr_pixels,
                           gtsam::Pose3& T_prev_curr, std::vector<int>& inliers) const;
    void detectNewFeatures(const cv::Mat& left, std::vector<cv::Point2f>& pts,
                           std::vector<int>& ids);

    StereoConfig config_;
    cv::Mat camera_matrix_;
    cv::Ptr<cv::FastFeatureDetector> detector_;
    cv::TermCriteria klt_criteria_;

    // Back-end
    gtsam::Cal3_S2Stereo::shared_ptr K_stereo_;
    gtsam::noiseModel::Base::shared_ptr stereo_noise_;
    gtsam::noiseModel::Diagonal::shared_ptr motion_noise_;
    gtsam::noiseModel::Diagonal::shared_ptr prior_noise_;
    std::unique_ptr<gtsam::IncrementalFixedLagSmoother> smoother_;

    // State carried from one frame to the next
    int frame_count_ = 0;
    gtsam::Pose3 last_pose_;            // smoothed pose of the previous frame
    gtsam::Pose3 last_motion_;          // constant-velocity fallback
    cv::Mat prev_left_;
    std::vector<cv::Point2f> prev_pts_;
    std::vector<int> prev_ids_;
    std::vector<cv::Point3f> prev_points_cam_;      // previous camera frame; z <= 0 = no depth
    std::map<int, int> track_landmark_;             // track id -> landmark id
    std::map<int, StereoObservation> pending_;      // first stereo sighting, waiting for a second
    int next_track_id_ = 0;
    int next_landmark_id_ = 0;
};

}  // namespace twin_vo
