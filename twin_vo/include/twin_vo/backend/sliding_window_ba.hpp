#pragma once

#include "twin_vo/frontend/feature_tracker.hpp"
#include "twin_vo/frontend/stereo_matcher.hpp"
#include "twin_vo/stereo_config.hpp"

#include <gtsam/base/Matrix.h>
#include <gtsam/geometry/Cal3_S2Stereo.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/IncrementalFixedLagSmoother.h>

#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace twin_vo {

struct WindowUpdate {
    gtsam::Pose3 pose;           // refined pose of the newest frame
    gtsam::Matrix6 covariance;   // its marginal covariance: rotation (rad), translation (m),
                                 // in the camera frame (GTSAM's Pose3 tangent space)
    int stereo_factors = 0;      // observations added
    int new_landmarks = 0;
    int retired_landmarks = 0;   // landmarks that disagreed with a new sighting
    std::string error;           // non-empty if the window had to be restarted
};

// What the window holds now, for display: its poses (oldest first) and landmarks
struct WindowState {
    std::vector<gtsam::Pose3> poses;
    std::vector<gtsam::Point3> landmarks;
    std::vector<bool> seen_now;  // per landmark: observed in the newest frame
};

// Lesson 4: bundle adjustment over a sliding window, with GTSAM.
//
// The factor graph holds the poses X(k) of the last `smoother_lag_frames` frames and the
// landmarks L(j) they see:
//   - one stereo factor per observation: pixel (uL, uR, v) of landmark j seen from pose k
//   - one weak motion factor X(k-1) -> X(k) from PnP, which keeps the graph connected
// A landmark joins the graph once it has been matched in two frames. Older poses and
// landmarks are marginalized: their information stays as a prior on the window.
//
// That prior is linearized once, when it is made, and never again. A landmark tracked for much
// longer than the window keeps the depth it had when it was first seen far away, where stereo
// depth is poor, and new sightings cannot correct it. Such a landmark drifts onto the camera's
// image plane, its Jacobians blow up and the smoother fails ("indeterminant linear system").
// So each new sighting is checked first: if the landmark's estimate projects more than
// `landmark_gate_px` from it, the landmark is retired and the sighting starts a new one.
class SlidingWindowBA {
public:
    explicit SlidingWindowBA(const StereoConfig& config);

    // Start a new, empty window anchored at this pose. covariance is the pose's uncertainty
    // from before (none for the first frame): it is added to what the window reports, but
    // the window itself is anchored with a tight prior, which keeps it well conditioned.
    void reset(int frame, const gtsam::Pose3& pose,
               const std::optional<gtsam::Matrix6>& covariance = std::nullopt);

    // Add frame k at its predicted pose. motion is the PnP motion from frame k-1 (none for the
    // first frame of the window). Features without depth are not used.
    WindowUpdate addFrame(int k, const gtsam::Pose3& predicted,
                          const std::optional<gtsam::Pose3>& motion, const Features& features,
                          const StereoMatches& stereo);

    // The current estimate of every pose and landmark in the window. Not needed by the VO:
    // it costs one pass over the window, so call it only when something will show it.
    WindowState window() const;

private:
    // Marginal covariance of a pose of the window, from the smoother's Bayes tree.
    gtsam::Matrix6 marginalCovariance(gtsam::Key pose) const;

    struct Observation {
        int frame;
        float uL, uR, v;
    };

    StereoConfig config_;
    gtsam::Cal3_S2Stereo::shared_ptr K_;
    gtsam::noiseModel::Base::shared_ptr stereo_noise_;
    gtsam::noiseModel::Diagonal::shared_ptr motion_noise_;
    gtsam::noiseModel::Diagonal::shared_ptr prior_noise_;
    std::unique_ptr<gtsam::IncrementalFixedLagSmoother> smoother_;
    gtsam::Pose3 anchor_pose_;                // first pose of the window
    gtsam::Matrix6 anchor_covariance_;        // its uncertainty from before the window
    gtsam::Matrix6 covariance_;               // of the newest pose, for a restart

    std::map<int, int> track_landmark_;       // track id -> landmark id
    std::map<int, Observation> first_seen_;   // first stereo sighting, waiting for a second
    int next_landmark_id_ = 0;
};

}  // namespace twin_vo
