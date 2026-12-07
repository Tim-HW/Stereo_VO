#include "twin_vo/stereo_odometry.hpp"

#include <gtsam/geometry/StereoPoint2.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/StereoFactor.h>
#include <opencv2/calib3d.hpp>
#include <opencv2/video/tracking.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace twin_vo {

using gtsam::symbol_shorthand::L;  // landmark (Point3)
using gtsam::symbol_shorthand::X;  // camera pose (Pose3)

namespace {
constexpr int kFastThreshold = 20;
constexpr float kStereoMaxRowDiff = 1.5f;         // px, images are rectified
constexpr float kStereoMinDisparity = 1.0f;       // px
constexpr float kStereoMaxDisparity = 250.0f;     // px
constexpr float kMaxForwardBackwardError = 1.0f;  // px
constexpr int kBorder = 8;                        // px
constexpr int kMinFeatureSpacing = 10;            // px
constexpr double kPnPReprojectionError = 2.0;     // px
const cv::Size kKltWindow(21, 21);
constexpr int kKltLevels = 3;

bool hasDepth(const cv::Point3f& p) { return p.z > 0.0f; }

double millisecondsSince(std::chrono::steady_clock::time_point t) {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t).count();
}
}  // namespace

// ============================================================================
// Setup
// ============================================================================

StereoOdometry::StereoOdometry(const StereoConfig& config)
    : config_(config),
      camera_matrix_(config.cameraMatrix()),
      detector_(cv::FastFeatureDetector::create(kFastThreshold, true)),
      klt_criteria_(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 30, 0.01) {
    K_stereo_ = std::make_shared<gtsam::Cal3_S2Stereo>(config.fx, config.fy, 0.0, config.cx,
                                                       config.cy, config.baseline);

    // 1 px on (uL, uR, v), Huber against bad matches that survive the checks
    stereo_noise_ = gtsam::noiseModel::Robust::Create(
        gtsam::noiseModel::mEstimator::Huber::Create(1.345),
        gtsam::noiseModel::Isotropic::Sigma(3, 1.0));

    // Weak frame-to-frame motion factor from PnP: keeps the graph connected when few
    // landmarks are shared, while the stereo factors do the real work.
    gtsam::Vector6 motion_sigmas;
    motion_sigmas << 0.05, 0.05, 0.05, 0.3, 0.3, 0.3;  // rad, m
    motion_noise_ = gtsam::noiseModel::Diagonal::Sigmas(motion_sigmas);

    // Anchors the oldest pose of a (re)started window
    prior_noise_ = gtsam::noiseModel::Diagonal::Sigmas(gtsam::Vector6::Constant(0.001));
}

void StereoOdometry::resetSmoother(int frame, const gtsam::Pose3& pose) {
    gtsam::ISAM2Params params;
    params.relinearizeThreshold = 0.1;
    params.relinearizeSkip = 10;
    smoother_ = std::make_unique<gtsam::IncrementalFixedLagSmoother>(
        static_cast<double>(config_.smoother_lag_frames), params);
    track_landmark_.clear();
    pending_.clear();

    gtsam::NonlinearFactorGraph graph;
    gtsam::Values values;
    gtsam::FixedLagSmoother::KeyTimestampMap stamps;
    graph.addPrior(X(frame), pose, prior_noise_);
    values.insert(X(frame), pose);
    stamps[X(frame)] = static_cast<double>(frame);
    smoother_->update(graph, values, stamps);
}

// ============================================================================
// Front-end
// ============================================================================

void StereoOdometry::stereoMatch(const cv::Mat& left, const cv::Mat& right,
                                 const std::vector<cv::Point2f>& pts, std::vector<float>& right_u,
                                 std::vector<cv::Point3f>& points_cam) const {
    const size_t n = pts.size();
    right_u.assign(n, std::numeric_limits<float>::quiet_NaN());
    points_cam.assign(n, cv::Point3f(0.0f, 0.0f, 0.0f));
    if (n == 0) return;

    // Left -> right, starting at the same pixel (rectified: the match is on the same row),
    // then back for a consistency check
    std::vector<cv::Point2f> in_right = pts, back = pts;
    std::vector<uchar> status, status_back;
    std::vector<float> err;
    cv::calcOpticalFlowPyrLK(left, right, pts, in_right, status, err, kKltWindow, kKltLevels,
                             klt_criteria_, cv::OPTFLOW_USE_INITIAL_FLOW);
    cv::calcOpticalFlowPyrLK(right, left, in_right, back, status_back, err, kKltWindow, kKltLevels,
                             klt_criteria_, cv::OPTFLOW_USE_INITIAL_FLOW);

    for (size_t i = 0; i < n; ++i) {
        if (!status[i] || !status_back[i]) continue;
        const float disparity = pts[i].x - in_right[i].x;
        if (std::abs(in_right[i].y - pts[i].y) > kStereoMaxRowDiff) continue;
        if (disparity < kStereoMinDisparity || disparity > kStereoMaxDisparity) continue;
        if (cv::norm(back[i] - pts[i]) > kMaxForwardBackwardError) continue;

        const double z = config_.fx * config_.baseline / disparity;
        if (z > config_.max_depth) continue;

        right_u[i] = in_right[i].x;
        points_cam[i] = cv::Point3f(static_cast<float>((pts[i].x - config_.cx) * z / config_.fx),
                                    static_cast<float>((pts[i].y - config_.cy) * z / config_.fy),
                                    static_cast<float>(z));
    }
}

bool StereoOdometry::estimateMotionPnP(const std::vector<cv::Point3f>& prev_points_cam,
                                       const std::vector<cv::Point2f>& curr_pixels,
                                       gtsam::Pose3& T_prev_curr, std::vector<int>& inliers) const {
    inliers.clear();
    const int min_inliers = config_.pnp_min_inliers;
    if (static_cast<int>(prev_points_cam.size()) < min_inliers) return false;

    cv::Mat rvec, tvec;
    const bool ok = cv::solvePnPRansac(prev_points_cam, curr_pixels, camera_matrix_, cv::noArray(),
                                       rvec, tvec, false, 100, kPnPReprojectionError, 0.999,
                                       inliers, cv::SOLVEPNP_ITERATIVE);
    if (!ok || static_cast<int>(inliers.size()) < min_inliers) return false;

    // Refine on the inliers
    std::vector<cv::Point3f> obj;
    std::vector<cv::Point2f> img;
    obj.reserve(inliers.size());
    img.reserve(inliers.size());
    for (int i : inliers) {
        obj.push_back(prev_points_cam[i]);
        img.push_back(curr_pixels[i]);
    }
    cv::solvePnPRefineLM(obj, img, camera_matrix_, cv::noArray(), rvec, tvec);

    // PnP gives T_curr_prev (previous-camera points into the current camera);
    // the camera motion is its inverse.
    cv::Mat R;
    cv::Rodrigues(rvec, R);
    gtsam::Matrix3 Rg;
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) Rg(r, c) = R.at<double>(r, c);
    const gtsam::Pose3 T_curr_prev(
        gtsam::Rot3(Rg), gtsam::Point3(tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2)));
    T_prev_curr = T_curr_prev.inverse();
    return true;
}

// FAST corners, strongest first, away from the border and from existing features
void StereoOdometry::detectNewFeatures(const cv::Mat& left, std::vector<cv::Point2f>& pts,
                                       std::vector<int>& ids) {
    cv::Mat mask(left.size(), CV_8UC1, cv::Scalar(255));
    cv::rectangle(mask, cv::Rect(0, 0, left.cols, left.rows), cv::Scalar(0), kBorder);
    for (const auto& p : pts) cv::circle(mask, p, kMinFeatureSpacing, cv::Scalar(0), -1);

    std::vector<cv::KeyPoint> kps;
    detector_->detect(left, kps, mask);
    std::sort(kps.begin(), kps.end(),
              [](const cv::KeyPoint& a, const cv::KeyPoint& b) { return a.response > b.response; });
    for (const auto& kp : kps) {
        if (static_cast<int>(pts.size()) >= config_.features_max) break;
        const cv::Point pi(cvRound(kp.pt.x), cvRound(kp.pt.y));
        if (mask.at<uchar>(pi) == 0) continue;  // too close to a feature added just now
        pts.push_back(kp.pt);
        ids.push_back(next_track_id_++);
        cv::circle(mask, pi, kMinFeatureSpacing, cv::Scalar(0), -1);
    }
}

// ============================================================================
// One frame
// ============================================================================

FrameResult StereoOdometry::process(const cv::Mat& left, const cv::Mat& right) {
    if (left.empty() || right.empty() || left.size() != right.size()) {
        throw std::invalid_argument("StereoOdometry::process: empty or mismatched images");
    }
    const auto t_start = std::chrono::steady_clock::now();
    const int k = frame_count_;
    FrameResult result;

    std::vector<cv::Point2f>& pts = result.features;  // features in the current left image
    std::vector<int> ids;                             // their track ids
    gtsam::Pose3 motion;                              // T_{k-1,k}

    if (k == 0) {
        last_pose_ = gtsam::Pose3();  // the first camera frame is the world frame
        last_motion_ = gtsam::Pose3();
        resetSmoother(0, last_pose_);
    } else {
        // ---------- 1. temporal tracking with a forward-backward check
        std::vector<cv::Point2f> fwd, bwd;
        std::vector<uchar> st_f, st_b;
        std::vector<float> err;
        if (!prev_pts_.empty()) {
            cv::calcOpticalFlowPyrLK(prev_left_, left, prev_pts_, fwd, st_f, err, kKltWindow,
                                     kKltLevels, klt_criteria_);
            cv::calcOpticalFlowPyrLK(left, prev_left_, fwd, bwd, st_b, err, kKltWindow, kKltLevels,
                                     klt_criteria_);
        }

        std::vector<cv::Point3f> obj;   // previous-frame 3D points (previous camera frame)
        std::vector<cv::Point2f> img;   // their pixels now
        std::vector<size_t> obj_to_pt;  // index into pts
        for (size_t i = 0; i < fwd.size(); ++i) {
            if (!st_f[i] || !st_b[i]) continue;
            if (cv::norm(bwd[i] - prev_pts_[i]) > kMaxForwardBackwardError) continue;
            const cv::Point2f& p = fwd[i];
            if (p.x < kBorder || p.y < kBorder || p.x >= left.cols - kBorder ||
                p.y >= left.rows - kBorder)
                continue;
            pts.push_back(p);
            ids.push_back(prev_ids_[i]);
            if (hasDepth(prev_points_cam_[i])) {
                obj.push_back(prev_points_cam_[i]);
                img.push_back(p);
                obj_to_pt.push_back(pts.size() - 1);
            }
        }

        // ---------- 2. motion in metres from PnP
        std::vector<int> inliers;
        if (estimateMotionPnP(obj, img, motion, inliers)) {
            result.pnp_inliers = static_cast<int>(inliers.size());
            // Stop tracking the PnP outliers
            std::vector<bool> keep(pts.size(), true);
            std::vector<bool> is_inlier(obj.size(), false);
            for (int i : inliers) is_inlier[i] = true;
            for (size_t j = 0; j < obj.size(); ++j)
                if (!is_inlier[j]) keep[obj_to_pt[j]] = false;
            size_t w = 0;
            for (size_t i = 0; i < pts.size(); ++i) {
                if (!keep[i]) continue;
                pts[w] = pts[i];
                ids[w] = ids[i];
                ++w;
            }
            pts.resize(w);
            ids.resize(w);
        } else {
            motion = last_motion_;
            result.pnp_failed = true;
        }
    }

    const gtsam::Pose3 predicted = (k == 0) ? last_pose_ : last_pose_.compose(motion);

    // ---------- 3. top up features, then match them in the right image
    if (static_cast<int>(pts.size()) < config_.features_min) detectNewFeatures(left, pts, ids);
    std::vector<cv::Point3f> points_cam;
    stereoMatch(left, right, pts, result.right_u, points_cam);

    // ---------- 4. factor graph
    gtsam::NonlinearFactorGraph graph;
    gtsam::Values values;
    gtsam::FixedLagSmoother::KeyTimestampMap stamps;
    const double t_k = static_cast<double>(k);

    if (k > 0) {
        values.insert(X(k), predicted);
        stamps[X(k)] = t_k;
        graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(X(k - 1), X(k), motion, motion_noise_);
    }

    auto add_stereo_factor = [&](int frame, float uL, float uR, float v, gtsam::Key landmark) {
        graph.emplace_shared<gtsam::GenericStereoFactor<gtsam::Pose3, gtsam::Point3>>(
            gtsam::StereoPoint2(uL, uR, v), stereo_noise_, X(frame), landmark, K_stereo_);
        ++result.stereo_factors;
    };

    // A landmark enters the graph once its track has stereo matches in two frames:
    // single sightings (often far or wrong) would leave it weakly constrained.
    const auto& alive = smoother_->timestamps();  // keys still inside the window
    std::map<int, int> track_landmark;            // rebuilt each frame: only live tracks
    std::map<int, StereoObservation> pending;     // likewise
    // pts holds surviving tracks first (oldest first) and new detections last, so the cap
    // keeps the long tracks that constrain the window best.
    for (size_t i = 0; i < pts.size(); ++i) {
        if (!hasDepth(points_cam[i])) continue;
        if (result.stereo_factors >= config_.max_stereo_factors) break;
        const int tid = ids[i];
        const float uL = pts[i].x, uR = result.right_u[i], v = pts[i].y;

        // Known landmark: one more observation
        auto it = track_landmark_.find(tid);
        if (it != track_landmark_.end() && alive.count(L(it->second))) {
            add_stereo_factor(k, uL, uR, v, L(it->second));
            stamps[L(it->second)] = t_k;
            track_landmark[tid] = it->second;
            continue;
        }

        // Second stereo sighting: create the landmark with both observations
        auto pit = pending_.find(tid);
        if (pit != pending_.end() && alive.count(X(pit->second.frame))) {
            const StereoObservation& first = pit->second;
            const int lid = next_landmark_id_++;
            const cv::Point3f& pc = points_cam[i];
            values.insert(L(lid), predicted.transformFrom(gtsam::Point3(pc.x, pc.y, pc.z)));
            add_stereo_factor(first.frame, first.uL, first.uR, first.v, L(lid));
            add_stereo_factor(k, uL, uR, v, L(lid));
            stamps[L(lid)] = t_k;
            track_landmark[tid] = lid;
            ++result.new_landmarks;
            continue;
        }

        // First sighting: wait for the next frame
        pending[tid] = StereoObservation{k, uL, uR, v};
    }

    const auto t_smoother = std::chrono::steady_clock::now();
    gtsam::Pose3 estimate = predicted;
    try {
        smoother_->update(graph, values, stamps);
        estimate = smoother_->calculateEstimate<gtsam::Pose3>(X(k));
        track_landmark_ = std::move(track_landmark);
        pending_ = std::move(pending);
    } catch (const std::exception& e) {
        // Rare (GTSAM "indeterminant system"): restart the window from the prediction,
        // so the trajectory stays continuous.
        result.smoother_error = e.what();
        resetSmoother(k, predicted);
    }
    result.smoother_ms = millisecondsSince(t_smoother);

    // ---------- 5. carry state to the next frame
    if (k > 0) last_motion_ = last_pose_.between(estimate);
    last_pose_ = estimate;
    prev_left_ = left.clone();
    prev_pts_ = pts;
    prev_ids_ = std::move(ids);
    prev_points_cam_ = std::move(points_cam);
    ++frame_count_;

    result.pose = estimate;
    result.motion = last_motion_;
    result.total_ms = millisecondsSince(t_start);
    return result;
}

}  // namespace twin_vo
