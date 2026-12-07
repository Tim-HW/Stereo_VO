#pragma once

#include "twin_vo/frontend/feature_tracker.hpp"
#include "twin_vo/frontend/stereo_matcher.hpp"
#include "twin_vo/stereo_config.hpp"

#include <gtsam/geometry/Cal3_S2Stereo.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/IncrementalFixedLagSmoother.h>

#include <map>
#include <memory>
#include <optional>
#include <string>

namespace twin_vo {

struct WindowUpdate {
    gtsam::Pose3 pose;           // refined pose of the newest frame
    int stereo_factors = 0;      // observations added
    int new_landmarks = 0;
    std::string error;           // non-empty if the window had to be restarted
};

// Lesson 4: bundle adjustment over a sliding window, with GTSAM.
//
// The factor graph holds the poses X(k) of the last `smoother_lag_frames` frames and the
// landmarks L(j) they see:
//   - one stereo factor per observation: pixel (uL, uR, v) of landmark j seen from pose k
//   - one weak motion factor X(k-1) -> X(k) from PnP, which keeps the graph connected
// A landmark joins the graph once it has been matched in two frames. Older poses and
// landmarks are marginalized: their information stays as a prior on the window.
class SlidingWindowBA {
public:
    explicit SlidingWindowBA(const StereoConfig& config);

    // Start a new, empty window anchored at this pose.
    void reset(int frame, const gtsam::Pose3& pose);

    // Add frame k at its predicted pose. motion is the PnP motion from frame k-1 (none for the
    // first frame of the window). Features without depth are not used.
    WindowUpdate addFrame(int k, const gtsam::Pose3& predicted,
                          const std::optional<gtsam::Pose3>& motion, const Features& features,
                          const StereoMatches& stereo);

private:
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

    std::map<int, int> track_landmark_;       // track id -> landmark id
    std::map<int, Observation> first_seen_;   // first stereo sighting, waiting for a second
    int next_landmark_id_ = 0;
};

}  // namespace twin_vo
