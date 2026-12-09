#include "twin_vo/backend/sliding_window_ba.hpp"

#include <gtsam/geometry/StereoCamera.h>
#include <gtsam/geometry/StereoPoint2.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/GaussianBayesNet.h>
#include <gtsam/linear/GaussianFactorGraph.h>
#include <gtsam/linear/linearExceptions.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/StereoFactor.h>

#include <cmath>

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

void SlidingWindowBA::reset(int frame, const gtsam::Pose3& pose,
                            const std::optional<gtsam::Matrix6>& covariance) {
    gtsam::ISAM2Params params;
    params.relinearizeThreshold = 0.1;
    params.relinearizeSkip = 10;
    // Reuse the slots of marginalized factors. Otherwise the factor list grows by about 150
    // empty slots per frame, and every update gets slower as the window ages.
    params.findUnusedFactorSlots = true;
    smoother_ = std::make_unique<gtsam::IncrementalFixedLagSmoother>(
        static_cast<double>(config_.smoother_lag_frames), params);
    track_landmark_.clear();
    first_seen_.clear();

    gtsam::NonlinearFactorGraph graph;
    gtsam::Values values;
    gtsam::FixedLagSmoother::KeyTimestampMap stamps;
    // A prior as loose as the carried covariance would leave the new window as badly
    // conditioned as the one that just failed, and it fails again within a few frames.
    graph.addPrior(X(frame), pose, prior_noise_);
    anchor_pose_ = pose;
    anchor_covariance_ = covariance.value_or(gtsam::Matrix6::Zero());
    covariance_ = anchor_covariance_ + prior_noise_->covariance();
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

    // Does the landmark's estimate, seen from the predicted pose, land near this sighting?
    const gtsam::StereoCamera camera(predicted, K_);
    auto agrees = [&](gtsam::Key landmark, float uL, float uR, float v) {
        try {
            const gtsam::StereoPoint2 p =
                camera.project(smoother_->calculateEstimate<gtsam::Point3>(landmark));
            return std::hypot(p.uL() - uL, p.uR() - uR, p.v() - v) <= config_.landmark_gate_px;
        } catch (const gtsam::StereoCheiralityException&) {
            return false;  // behind the camera
        }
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

        // Known landmark: one more observation, if the landmark agrees with it
        auto it = track_landmark_.find(track);
        if (it != track_landmark_.end() && alive.count(L(it->second))) {
            if (agrees(L(it->second), uL, uR, v)) {
                add_stereo_factor(k, uL, uR, v, L(it->second));
                stamps[L(it->second)] = t_k;
                track_landmark[track] = it->second;
                continue;
            }
            // Retire the landmark; this sighting starts a new one (first sighting, below)
            ++out.retired_landmarks;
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
        // The anchor's uncertainty, moved to this pose (pose_k = anchor * T, so a tangent
        // error d at the anchor is Ad(T^-1) d here), plus the window's own.
        const gtsam::Matrix6 Ad = out.pose.between(anchor_pose_).AdjointMap();
        covariance_ = Ad * anchor_covariance_ * Ad.transpose() + marginalCovariance(X(k));
        out.covariance = covariance_;
        track_landmark_ = std::move(track_landmark);
        first_seen_ = std::move(first_seen);
        return out;
    } catch (const gtsam::IndeterminantLinearSystemException& e) {
        out.error = "indeterminant linear system near " + gtsam::DefaultKeyFormatter(e.nearbyVariable());
    } catch (const std::exception& e) {
        out.error = e.what();
    }
    // Rare since the landmark gate (never on KITTI 00 and 08): restart the window from the
    // prediction, so the trajectory stays continuous, and keep the last uncertainty rather
    // than claim a perfect pose.
    out.pose = predicted;
    out.covariance = covariance_;
    reset(k, predicted, covariance_);
    // This frame's sightings start the new window's landmarks, as frame 0's do. Without them
    // the next frame is tied to the anchor only by the weak motion factor.
    for (size_t i = 0; i < features.size(); ++i) {
        if (stereo.hasDepth(i))
            first_seen_[features.ids[i]] =
                Observation{k, features.points[i].x, stereo.right_u[i], features.points[i].y};
    }
    return out;
}

WindowState SlidingWindowBA::window() const {
    WindowState w;
    if (!smoother_) return w;
    std::vector<bool> seen(next_landmark_id_, false);  // by landmark id: in the newest frame
    for (const auto& [track, id] : track_landmark_) seen[id] = true;
    const gtsam::Values values = smoother_->calculateEstimate();
    for (const gtsam::Key key : values.keys()) {  // sorted: X(k) oldest first
        const gtsam::Symbol symbol(key);
        if (symbol.chr() == 'x') {
            w.poses.push_back(values.at<gtsam::Pose3>(key));
        } else if (symbol.chr() == 'l') {
            w.landmarks.push_back(values.at<gtsam::Point3>(key));
            w.seen_now.push_back(seen[symbol.index()]);
        }
    }
    return w;
}

gtsam::Matrix6 SlidingWindowBA::marginalCovariance(gtsam::Key pose) const {
    // The Bayes tree holds the square-root information R of the window (H = R^T R), so the
    // covariance is R^-1 R^-T and the pose's block of it is Z^T Z, with R^T Z = E the columns
    // of the identity at the pose. Z is non-zero only on the path from the pose's clique to
    // the root: one triangular solve along that path, instead of GTSAM's marginalCovariance,
    // which eliminates the large, dense root clique again (about 15 ms per frame on KITTI).
    const gtsam::ISAM2& isam = smoother_->getISAM2();
    gtsam::GaussianBayesNet path;  // conditionals from the pose's clique up to the root
    gtsam::Ordering ordering;      // their frontal variables, in elimination order
    std::size_t offset = 0, column = 0;
    for (auto clique = isam[pose]; clique; clique = clique->parent()) {
        const auto& conditional = clique->conditional();
        path.push_back(conditional);
        for (auto it = conditional->beginFrontals(); it != conditional->endFrontals(); ++it) {
            if (*it == pose) column = offset;
            ordering.push_back(*it);
            offset += conditional->getDim(it);
        }
    }
    const gtsam::Matrix R = gtsam::GaussianFactorGraph(path).jacobian(ordering).first;
    gtsam::Matrix E = gtsam::Matrix::Zero(R.rows(), 6);
    E.block<6, 6>(column, 0).setIdentity();
    const gtsam::Matrix Z = R.transpose().triangularView<Eigen::Lower>().solve(E);
    return Z.transpose() * Z;
}

}  // namespace twin_vo
