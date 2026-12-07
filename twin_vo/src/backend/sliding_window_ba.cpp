#include "twin_vo/backend/sliding_window_ba.hpp"

#include <gtsam/geometry/StereoPoint2.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/StereoFactor.h>

namespace twin_vo {

using gtsam::symbol_shorthand::L;  // landmark (Point3)
using gtsam::symbol_shorthand::X;  // camera pose (Pose3)

SlidingWindowBA::SlidingWindowBA(const StereoConfig& config) : config_(config) {
    K_ = std::make_shared<gtsam::Cal3_S2Stereo>(config.fx, config.fy, 0.0, config.cx, config.cy,
                                                config.baseline);

    // 1 px on (uL, uR, v), Huber against bad matches that survive the checks
    stereo_noise_ = gtsam::noiseModel::Robust::Create(
        gtsam::noiseModel::mEstimator::Huber::Create(1.345),
        gtsam::noiseModel::Isotropic::Sigma(3, 1.0));

    // Weak, so the stereo factors do the real work
    gtsam::Vector6 motion_sigmas;
    motion_sigmas << 0.05, 0.05, 0.05, 0.3, 0.3, 0.3;  // rad, m
    motion_noise_ = gtsam::noiseModel::Diagonal::Sigmas(motion_sigmas);

    // Anchors the first pose of a window
    prior_noise_ = gtsam::noiseModel::Diagonal::Sigmas(gtsam::Vector6::Constant(0.001));
}

void SlidingWindowBA::reset(int frame, const gtsam::Pose3& pose) {
    gtsam::ISAM2Params params;
    params.relinearizeThreshold = 0.1;
    params.relinearizeSkip = 10;
    smoother_ = std::make_unique<gtsam::IncrementalFixedLagSmoother>(
        static_cast<double>(config_.smoother_lag_frames), params);
    track_landmark_.clear();
    first_seen_.clear();

    gtsam::NonlinearFactorGraph graph;
    gtsam::Values values;
    gtsam::FixedLagSmoother::KeyTimestampMap stamps;
    graph.addPrior(X(frame), pose, prior_noise_);
    values.insert(X(frame), pose);
    stamps[X(frame)] = static_cast<double>(frame);
    smoother_->update(graph, values, stamps);
}

WindowUpdate SlidingWindowBA::addFrame(int k, const gtsam::Pose3& predicted,
                                       const std::optional<gtsam::Pose3>& motion,
                                       const Features& features, const StereoMatches& stereo) {
    WindowUpdate out;
    gtsam::NonlinearFactorGraph graph;
    gtsam::Values values;
    gtsam::FixedLagSmoother::KeyTimestampMap stamps;
    const double t_k = static_cast<double>(k);

    if (motion) {
        values.insert(X(k), predicted);
        stamps[X(k)] = t_k;
        graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(X(k - 1), X(k), *motion, motion_noise_);
    }

    auto add_stereo_factor = [&](int frame, float uL, float uR, float v, gtsam::Key landmark) {
        graph.emplace_shared<gtsam::GenericStereoFactor<gtsam::Pose3, gtsam::Point3>>(
            gtsam::StereoPoint2(uL, uR, v), stereo_noise_, X(frame), landmark, K_);
        ++out.stereo_factors;
    };

    const auto& alive = smoother_->timestamps();  // keys still inside the window
    std::map<int, int> track_landmark;            // rebuilt each frame: only live tracks
    std::map<int, Observation> first_seen;        // likewise
    // Surviving tracks come first (oldest first) and new corners last, so the cap keeps the
    // long tracks that constrain the window best.
    for (size_t i = 0; i < features.size(); ++i) {
        if (!stereo.hasDepth(i)) continue;
        if (out.stereo_factors >= config_.max_stereo_factors) break;
        const int track = features.ids[i];
        const float uL = features.points[i].x, uR = stereo.right_u[i], v = features.points[i].y;

        // Known landmark: one more observation
        auto it = track_landmark_.find(track);
        if (it != track_landmark_.end() && alive.count(L(it->second))) {
            add_stereo_factor(k, uL, uR, v, L(it->second));
            stamps[L(it->second)] = t_k;
            track_landmark[track] = it->second;
            continue;
        }

        // Second stereo sighting: create the landmark with both observations
        auto first = first_seen_.find(track);
        if (first != first_seen_.end() && alive.count(X(first->second.frame))) {
            const Observation& o = first->second;
            const int id = next_landmark_id_++;
            const cv::Point3f& p = stereo.points_cam[i];
            values.insert(L(id), predicted.transformFrom(gtsam::Point3(p.x, p.y, p.z)));
            add_stereo_factor(o.frame, o.uL, o.uR, o.v, L(id));
            add_stereo_factor(k, uL, uR, v, L(id));
            stamps[L(id)] = t_k;
            track_landmark[track] = id;
            ++out.new_landmarks;
            continue;
        }

        // First sighting: wait for the next frame
        first_seen[track] = Observation{k, uL, uR, v};
    }

    try {
        smoother_->update(graph, values, stamps);
        out.pose = smoother_->calculateEstimate<gtsam::Pose3>(X(k));
        track_landmark_ = std::move(track_landmark);
        first_seen_ = std::move(first_seen);
    } catch (const std::exception& e) {
        // Rare (GTSAM "indeterminant system"): restart the window from the prediction,
        // so the trajectory stays continuous.
        out.error = e.what();
        out.pose = predicted;
        reset(k, predicted);
    }
    return out;
}

}  // namespace twin_vo
