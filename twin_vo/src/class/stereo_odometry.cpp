// Stereo visual odometry with a GTSAM fixed-lag bundle adjustment.
//
// Per frame k:
//   1. KLT-track the left features of frame k-1 into frame k (forward-backward checked)
//   2. Metric motion: 3D points of frame k-1 (stereo depth) <-> pixels in frame k -> PnP RANSAC
//   3. Top up features with FAST, then stereo-match every feature left -> right
//   4. Factor graph: pose X(k), a weak motion factor from PnP, and one GenericStereoFactor per
//      stereo observation; IncrementalFixedLagSmoother keeps the last `smoother_lag_frames_`
//      frames and marginalizes older poses and landmarks.
//
// Scale comes from the stereo baseline only; ground truth is never used here.

#include "twin_vo/visual_odometry.hpp"

#include <chrono>
#include <filesystem>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>

using gtsam::symbol_shorthand::L;  // Point3 (landmark)
using gtsam::symbol_shorthand::X;  // Pose3

namespace {
constexpr float kStereoMaxRowDiff = 1.5f;  // px, images are rectified
constexpr float kStereoMinDisparity = 1.0f;
constexpr float kStereoMaxDisparity = 250.0f;
constexpr float kMaxForwardBackwardError = 1.0f;  // px
constexpr int kBorder = 8;                         // px
constexpr int kMinFeatureSpacing = 10;             // px
constexpr double kPnPReprojectionError = 2.0;      // px

bool hasDepth(const cv::Point3f& p) { return p.z > 0.0f; }
}  // namespace

// ============================================================================
// Setup
// ============================================================================

void FeatureExtractor::initializeStereoBackend() {
    const double fx = camera_matrix_.at<double>(0, 0);
    const double fy = camera_matrix_.at<double>(1, 1);
    const double cx = camera_matrix_.at<double>(0, 2);
    const double cy = camera_matrix_.at<double>(1, 2);
    K_stereo_ = std::make_shared<gtsam::Cal3_S2Stereo>(fx, fy, 0.0, cx, cy, stereo_baseline_);

    // 1 px on (uL, uR, v), Huber against bad matches that survive the checks
    stereo_noise_ = gtsam::noiseModel::Robust::Create(
        gtsam::noiseModel::mEstimator::Huber::Create(1.345),
        gtsam::noiseModel::Isotropic::Sigma(3, 1.0));

    // Weak frame-to-frame motion prior from PnP: keeps the graph connected when few
    // landmarks are shared, while the stereo factors do the real work.
    gtsam::Vector6 motion_sigmas;
    motion_sigmas << 0.05, 0.05, 0.05, 0.3, 0.3, 0.3;  // rad, m
    motion_noise_ = gtsam::noiseModel::Diagonal::Sigmas(motion_sigmas);

    std::cout << "Stereo backend: baseline " << stereo_baseline_ << " m, max depth "
              << stereo_max_depth_ << " m, fixed lag " << smoother_lag_frames_ << " frames"
              << std::endl;
}

void FeatureExtractor::resetSmoother(int pose_id, const gtsam::Pose3& pose) {
    gtsam::ISAM2Params params;
    params.relinearizeThreshold = 0.1;
    params.relinearizeSkip = 10;
    smoother_ = std::make_unique<gtsam::IncrementalFixedLagSmoother>(
        static_cast<double>(smoother_lag_frames_), params);
    st_track_landmark_.clear();
    st_pending_.clear();

    gtsam::NonlinearFactorGraph graph;
    gtsam::Values values;
    gtsam::FixedLagSmoother::KeyTimestampMap stamps;
    graph.addPrior(X(pose_id), pose, prior_noise_);
    values.insert(X(pose_id), pose);
    stamps[X(pose_id)] = static_cast<double>(pose_id);
    smoother_->update(graph, values, stamps);
}

void FeatureExtractor::setTrajectoryOutput(const std::string& path) {
    if (path.empty()) return;
    const std::filesystem::path parent = std::filesystem::path(path).parent_path();
    if (!parent.empty()) std::filesystem::create_directories(parent);
    traj_out_.open(path, std::ios::out | std::ios::trunc);
    if (traj_out_.is_open()) {
        std::cout << "Writing trajectory to " << path << std::endl;
    } else {
        std::cerr << "Cannot write trajectory to " << path << std::endl;
    }
}

// ============================================================================
// Stereo matching and motion
// ============================================================================

void FeatureExtractor::stereoMatch(const cv::Mat& left, const cv::Mat& right,
                                   const std::vector<cv::Point2f>& pts,
                                   std::vector<float>& right_u,
                                   std::vector<cv::Point3f>& points_cam) {
    const size_t n = pts.size();
    right_u.assign(n, std::numeric_limits<float>::quiet_NaN());
    points_cam.assign(n, cv::Point3f(0.0f, 0.0f, 0.0f));
    if (n == 0) return;

    // Left -> right, starting at the same pixel (rectified: the match is on the same row)
    std::vector<cv::Point2f> in_right = pts;
    std::vector<uchar> status;
    std::vector<float> err;
    cv::calcOpticalFlowPyrLK(left, right, pts, in_right, status, err, cv::Size(21, 21), 3,
                             lk_criteria_, cv::OPTFLOW_USE_INITIAL_FLOW);
    // Right -> left consistency check
    std::vector<cv::Point2f> back = pts;
    std::vector<uchar> status_back;
    cv::calcOpticalFlowPyrLK(right, left, in_right, back, status_back, err, cv::Size(21, 21), 3,
                             lk_criteria_, cv::OPTFLOW_USE_INITIAL_FLOW);

    const double fx = camera_matrix_.at<double>(0, 0);
    const double fy = camera_matrix_.at<double>(1, 1);
    const double cx = camera_matrix_.at<double>(0, 2);
    const double cy = camera_matrix_.at<double>(1, 2);

    for (size_t i = 0; i < n; ++i) {
        if (!status[i] || !status_back[i]) continue;
        const float disparity = pts[i].x - in_right[i].x;
        if (std::abs(in_right[i].y - pts[i].y) > kStereoMaxRowDiff) continue;
        if (disparity < kStereoMinDisparity || disparity > kStereoMaxDisparity) continue;
        if (cv::norm(back[i] - pts[i]) > kMaxForwardBackwardError) continue;

        const double z = fx * stereo_baseline_ / disparity;
        if (z > stereo_max_depth_) continue;

        right_u[i] = in_right[i].x;
        points_cam[i] = cv::Point3f(static_cast<float>((pts[i].x - cx) * z / fx),
                                    static_cast<float>((pts[i].y - cy) * z / fy),
                                    static_cast<float>(z));
    }
}

bool FeatureExtractor::estimateMotionPnP(const std::vector<cv::Point3f>& prev_points_cam,
                                         const std::vector<cv::Point2f>& curr_pixels,
                                         gtsam::Pose3& T_prev_curr,
                                         std::vector<int>& inliers) {
    inliers.clear();
    if (static_cast<int>(prev_points_cam.size()) < pnp_min_inliers_) return false;

    cv::Mat rvec, tvec;
    bool ok = cv::solvePnPRansac(prev_points_cam, curr_pixels, camera_matrix_, cv::noArray(),
                                 rvec, tvec, false, 100, kPnPReprojectionError, 0.999, inliers,
                                 cv::SOLVEPNP_ITERATIVE);
    if (!ok || static_cast<int>(inliers.size()) < pnp_min_inliers_) return false;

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
    const gtsam::Pose3 T_curr_prev(gtsam::Rot3(Rg),
                                   gtsam::Point3(tvec.at<double>(0), tvec.at<double>(1),
                                                 tvec.at<double>(2)));
    T_prev_curr = T_curr_prev.inverse();
    return true;
}

// ============================================================================
// Main stereo step
// ============================================================================

int FeatureExtractor::runStereo(const cv::Mat& left, const cv::Mat& right, const Pose* gt,
                                int frame_index) {
    if (!initialized_ || left.empty() || right.empty() || stereo_baseline_ <= 0.0) {
        return -1;
    }
    const auto t_start = std::chrono::steady_clock::now();
    const int k = frame_count_;

    std::vector<cv::Point2f> pts;  // features in the current left image
    std::vector<int> ids;          // their track ids
    gtsam::Pose3 motion;           // T_{k-1,k}
    int pnp_inliers = 0;
    bool motion_from_pnp = false;

    if (k == 0) {
        if (display_enabled_) initTrajectoryWindow();
        last_pose_ = gtsam::Pose3();  // the first camera frame is the world frame
        last_motion_ = gtsam::Pose3();
        resetSmoother(0, last_pose_);
    } else {
        // ---------- 1. temporal tracking with forward-backward check
        std::vector<cv::Point2f> fwd, bwd;
        std::vector<uchar> st_f, st_b;
        std::vector<float> err;
        if (!st_prev_pts_.empty()) {
            cv::calcOpticalFlowPyrLK(st_prev_left_, left, st_prev_pts_, fwd, st_f, err,
                                     cv::Size(21, 21), 3, lk_criteria_);
            cv::calcOpticalFlowPyrLK(left, st_prev_left_, fwd, bwd, st_b, err,
                                     cv::Size(21, 21), 3, lk_criteria_);
        }

        std::vector<cv::Point3f> obj;      // previous-frame 3D points (previous camera frame)
        std::vector<cv::Point2f> img;      // their pixels now
        std::vector<size_t> obj_to_pt;     // index into pts
        for (size_t i = 0; i < fwd.size(); ++i) {
            if (!st_f[i] || !st_b[i]) continue;
            if (cv::norm(bwd[i] - st_prev_pts_[i]) > kMaxForwardBackwardError) continue;
            const cv::Point2f& p = fwd[i];
            if (p.x < kBorder || p.y < kBorder || p.x >= left.cols - kBorder ||
                p.y >= left.rows - kBorder) continue;
            pts.push_back(p);
            ids.push_back(st_prev_ids_[i]);
            if (hasDepth(st_prev_3d_[i])) {
                obj.push_back(st_prev_3d_[i]);
                img.push_back(p);
                obj_to_pt.push_back(pts.size() - 1);
            }
        }

        // ---------- 2. metric motion from PnP
        std::vector<int> inliers;
        motion_from_pnp = estimateMotionPnP(obj, img, motion, inliers);
        if (motion_from_pnp) {
            pnp_inliers = static_cast<int>(inliers.size());
            // Drop PnP outliers from tracking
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
            std::cerr << "  WARNING: frame " << k << ": PnP failed (" << obj.size()
                      << " 3D-2D pairs), using constant-velocity motion" << std::endl;
        }
    }

    const gtsam::Pose3 predicted = (k == 0) ? last_pose_ : last_pose_.compose(motion);

    // ---------- 3. top up features
    if (static_cast<int>(pts.size()) < MIN_FEATURES) {
        cv::Mat mask(left.size(), CV_8UC1, cv::Scalar(255));
        cv::rectangle(mask, cv::Rect(0, 0, left.cols, left.rows), cv::Scalar(0), kBorder);
        for (const auto& p : pts) cv::circle(mask, p, kMinFeatureSpacing, cv::Scalar(0), -1);

        std::vector<cv::KeyPoint> kps;
        fast_detector_->detect(left, kps, mask);
        std::sort(kps.begin(), kps.end(),
                  [](const cv::KeyPoint& a, const cv::KeyPoint& b) { return a.response > b.response; });
        for (const auto& kp : kps) {
            if (static_cast<int>(pts.size()) >= MAX_FEATURES) break;
            const cv::Point pi(cvRound(kp.pt.x), cvRound(kp.pt.y));
            if (mask.at<uchar>(pi) == 0) continue;  // too close to a feature added just now
            pts.push_back(kp.pt);
            ids.push_back(st_next_track_id_++);
            cv::circle(mask, pi, kMinFeatureSpacing, cv::Scalar(0), -1);
        }
    }

    // ---------- 4. stereo matching
    std::vector<float> right_u;
    std::vector<cv::Point3f> points_cam;
    stereoMatch(left, right, pts, right_u, points_cam);

    // ---------- 5. factor graph
    gtsam::NonlinearFactorGraph graph;
    gtsam::Values values;
    gtsam::FixedLagSmoother::KeyTimestampMap stamps;
    const double t_k = static_cast<double>(k);
    int n_stereo = 0, n_new_landmarks = 0;

    if (k > 0) {
        values.insert(X(k), predicted);
        stamps[X(k)] = t_k;
        graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(X(k - 1), X(k), motion, motion_noise_);
    }

    // A landmark enters the graph once its track has stereo matches in two frames:
    // single sightings (often far or wrong) would leave it weakly constrained.
    const auto& alive = smoother_->timestamps();  // keys still inside the window
    std::map<int, int> track_landmark;            // rebuilt each frame: only live tracks
    std::map<int, StereoObservation> pending;     // likewise
    auto add_stereo_factor = [&](int frame, float uL, float uR, float v, gtsam::Key lk) {
        graph.emplace_shared<gtsam::GenericStereoFactor<gtsam::Pose3, gtsam::Point3>>(
            gtsam::StereoPoint2(uL, uR, v), stereo_noise_, X(frame), lk, K_stereo_);
        ++n_stereo;
    };
    // pts holds surviving tracks first (oldest first), new detections last, so the cap
    // keeps the long tracks that constrain the window best.
    for (size_t i = 0; i < pts.size(); ++i) {
        if (!hasDepth(points_cam[i])) continue;
        if (n_stereo >= max_stereo_factors_) break;
        const int tid = ids[i];

        auto it = st_track_landmark_.find(tid);
        if (it != st_track_landmark_.end() && alive.count(L(it->second))) {
            const gtsam::Key lk = L(it->second);
            add_stereo_factor(k, pts[i].x, right_u[i], pts[i].y, lk);
            stamps[lk] = t_k;
            track_landmark[tid] = it->second;
            continue;
        }

        auto pit = st_pending_.find(tid);
        if (pit != st_pending_.end() && alive.count(X(pit->second.frame))) {
            const StereoObservation& first = pit->second;
            const int lid = next_landmark_id_++;
            const gtsam::Key lk = L(lid);
            const cv::Point3f& pc = points_cam[i];
            values.insert(lk, predicted.transformFrom(gtsam::Point3(pc.x, pc.y, pc.z)));
            add_stereo_factor(first.frame, first.uL, first.uR, first.v, lk);
            add_stereo_factor(k, pts[i].x, right_u[i], pts[i].y, lk);
            stamps[lk] = t_k;
            track_landmark[tid] = lid;
            ++n_new_landmarks;
            continue;
        }

        pending[tid] = StereoObservation{k, pts[i].x, right_u[i], pts[i].y, points_cam[i]};
    }

    const auto t_backend = std::chrono::steady_clock::now();
    gtsam::Pose3 estimate = predicted;
    try {
        smoother_->update(graph, values, stamps);
        estimate = smoother_->calculateEstimate<gtsam::Pose3>(X(k));
        st_track_landmark_ = std::move(track_landmark);
        st_pending_ = std::move(pending);
    } catch (const std::exception& e) {
        std::cerr << "  WARNING: frame " << k << ": smoother update failed (" << e.what()
                  << "), restarting the window from the predicted pose" << std::endl;
        resetSmoother(k, predicted);
    }

    // ---------- 6. bookkeeping
    if (k > 0) last_motion_ = last_pose_.between(estimate);
    last_pose_ = estimate;
    st_prev_left_ = left.clone();
    st_prev_pts_ = pts;
    st_prev_ids_ = ids;
    st_prev_3d_ = points_cam;

    const gtsam::Point3 t = estimate.translation();
    estimated_trajectory.emplace_back(t.x(), t.y(), t.z());
    if (gt) gt_trajectory.emplace_back(gt->x, gt->y, gt->z);

    if (traj_out_.is_open()) {
        const gtsam::Matrix3 R = estimate.rotation().matrix();
        traj_out_ << std::setprecision(9);
        if (frame_index >= 0) traj_out_ << frame_index << ' ';
        for (int r = 0; r < 3; ++r) {
            traj_out_ << R(r, 0) << ' ' << R(r, 1) << ' ' << R(r, 2) << ' ' << t(r)
                      << (r < 2 ? ' ' : '\n');
        }
        traj_out_.flush();
    }

    const auto t_end = std::chrono::steady_clock::now();
    const double ms = std::chrono::duration<double, std::milli>(t_end - t_start).count();
    const double ms_backend = std::chrono::duration<double, std::milli>(t_end - t_backend).count();
    if (verbose_) std::cout << "[stereo] frame " << k << ": " << pts.size() << " features, " << n_stereo
              << " stereo (" << n_new_landmarks << " new), PnP inliers "
              << (motion_from_pnp || k == 0 ? std::to_string(pnp_inliers) : std::string("FAILED"))
              << ", step " << std::fixed << std::setprecision(2) << last_motion_.translation().norm()
              << " m, " << std::setprecision(1) << ms << " ms (smoother " << ms_backend << ")"
              << std::defaultfloat << std::endl;

    frame_count_++;

    if (!display_enabled_) return 0;
    try {
        drawTrajectory();
        drawStereoFeatures(left, pts, right_u, pnp_inliers);
    } catch (const std::exception& e) {
        std::cerr << "  WARNING: Visualization error: " << e.what() << std::endl;
    }
    return 0;
}

void FeatureExtractor::drawStereoFeatures(const cv::Mat& left, const std::vector<cv::Point2f>& pts,
                                          const std::vector<float>& right_u, int pnp_inliers) {
    cv::Mat display;
    cv::cvtColor(left, display, cv::COLOR_GRAY2BGR);

    int n_stereo = 0;
    for (size_t i = 0; i < pts.size(); ++i) {
        const bool stereo = !std::isnan(right_u[i]);
        n_stereo += stereo ? 1 : 0;
        // Blue: has stereo depth (landmark in the graph). Yellow: left only.
        const cv::Scalar colour = stereo ? cv::Scalar(255, 0, 0) : cv::Scalar(0, 255, 255);
        cv::circle(display, pts[i], 3, colour, -1, cv::LINE_AA);
    }

    const std::string info1 = "Stereo FAST+KLT | Frame: " + std::to_string(frame_count_);
    const std::string info2 = "Features: " + std::to_string(pts.size()) + " | Stereo: " +
                              std::to_string(n_stereo) + " | PnP inliers: " +
                              std::to_string(pnp_inliers);
    cv::rectangle(display, cv::Rect(0, 0, 470, 82), cv::Scalar(0, 0, 0), -1);
    cv::putText(display, info1, cv::Point(10, 25), cv::FONT_HERSHEY_SIMPLEX, 0.6,
                cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
    cv::putText(display, info2, cv::Point(10, 50), cv::FONT_HERSHEY_SIMPLEX, 0.6,
                cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
    cv::putText(display, "Blue: stereo landmark | Yellow: left only", cv::Point(10, 73),
                cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 255), 1, cv::LINE_AA);

    cv::imshow("Features", display);
    cv::waitKey(1);
}
