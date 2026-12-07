// Lab 8 harness: do not edit. Edit exercise.cpp, rebuild, and run:
//   ros2 run twin_vo_labs lab08_bundle_adjustment
//
// Part 1 checks projectStereo() against GTSAM's StereoCamera. Part 2 runs twin_vo's front-end
// over 12 windows of 20 KITTI frames each, and compares your bundle adjustment with the PnP
// chain it starts from. (The windows skip the first frames of the sequence, where KITTI's
// ground truth is not reliable.)

#include "exercise.hpp"
#include "kitti_poses.hpp"
#include "lab.hpp"

#include "twin_vo/frontend/feature_tracker.hpp"
#include "twin_vo/frontend/stereo_matcher.hpp"
#include "twin_vo/motion/pnp_motion.hpp"

#include <gtsam/geometry/StereoCamera.h>
#include <gtsam/inference/Symbol.h>

#include <opencv2/imgcodecs.hpp>

#include <cmath>
#include <random>

using gtsam::symbol_shorthand::X;

namespace {
cv::Mat load(const std::string& seq, const char* cam, int i) {
    char name[32];
    std::snprintf(name, sizeof(name), "%06d.png", i);
    return cv::imread(seq + "/" + cam + "/" + name, cv::IMREAD_GRAYSCALE);
}

// Track features over frames start .. start + n - 1 with twin_vo's front-end
Window collect(const twin_vo::StereoConfig& camera, const std::string& seq, int start, int n) {
    twin_vo::FeatureTracker tracker;
    twin_vo::StereoMatcher matcher(camera);
    twin_vo::PnpMotion pnp(camera);
    Window w;
    twin_vo::Features prev;
    twin_vo::StereoMatches prev_stereo;
    cv::Mat prev_left;
    gtsam::Pose3 pose;
    for (int j = 0; j < n; ++j) {
        const cv::Mat left = load(seq, "image_0", start + j), right = load(seq, "image_1", start + j);
        twin_vo::Features f;
        if (j > 0) {
            std::vector<size_t> source;
            f = tracker.track(prev_left, left, prev, source);
            std::vector<cv::Point3f> obj;
            std::vector<cv::Point2f> img;
            for (size_t i = 0; i < f.size(); ++i)
                if (prev_stereo.hasDepth(source[i])) {
                    obj.push_back(prev_stereo.points_cam[source[i]]);
                    img.push_back(f.points[i]);
                }
            if (const auto m = pnp.estimate(obj, img)) pose = pose.compose(m->T_prev_curr);
        }
        if (static_cast<int>(f.size()) < camera.features_min) tracker.topUp(left, f, camera.features_max);
        const auto stereo = matcher.match(left, right, f.points);
        for (size_t i = 0; i < f.size(); ++i)
            if (stereo.hasDepth(i))
                w.observations.push_back({j, f.ids[i], f.points[i].x, stereo.right_u[i], f.points[i].y});
        w.initial_poses.push_back(pose);
        prev = std::move(f);
        prev_stereo = stereo;
        prev_left = left;
    }
    return w;
}
}  // namespace

int main() {
    char buf[220];
    const twin_vo::StereoConfig camera = twin_vo::StereoConfig::load(lab::twinVoConfig());

    // ------------------------------------------------------------------ part 1
    lab::section("Part 1: stereo projection");
    const auto K = std::make_shared<gtsam::Cal3_S2Stereo>(camera.fx, camera.fy, 0.0, camera.cx, camera.cy,
                                                          camera.baseline);
    std::mt19937 rng(9);
    std::uniform_real_distribution<double> u(-1, 1);
    double worst = 0;
    for (int i = 0; i < 200; ++i) {
        const gtsam::Pose3 T(gtsam::Rot3::Ypr(0.3 * u(rng), 0.1 * u(rng), 0.1 * u(rng)),
                             gtsam::Point3(5 * u(rng), u(rng), 5 * u(rng)));
        const gtsam::Point3 p = T.transformFrom(gtsam::Point3(8 * u(rng), 2 * u(rng), 20 + 15 * u(rng)));
        const gtsam::StereoPoint2 expected = gtsam::StereoCamera(T, K).project(p);
        const gtsam::StereoPoint2 yours = projectStereo(T, p, camera);
        worst = std::max(worst, (expected.vector() - yours.vector()).norm());
    }
    std::snprintf(buf, sizeof(buf), "worst difference %.1e px over 200 random poses", worst);
    lab::check(worst < 1e-6, "projectStereo matches gtsam::StereoCamera", buf);
    if (lab::failures() > 0) return lab::finish();

    // ------------------------------------------------------------------ part 2
    lab::section("Part 2: 12 windows of 20 frames on KITTI 00 (error of the last pose vs ground truth)");
    const std::string seq = lab::kittiSequence("00");
    const auto gt = lab::loadKittiPoses(lab::kittiPoses("00"));
    if (gt.size() < 1300) {
        std::printf("Cannot read KITTI ground truth\n");
        return 2;
    }
    const int n = 20;
    double sum_pnp = 0, sum_ba = 0, rot_pnp = 0, rot_ba = 0;
    int windows = 0;
    auto degrees = [](const gtsam::Rot3& a, const gtsam::Rot3& b) {
        return gtsam::Rot3::Logmap(a.between(b)).norm() * 180 / M_PI;
    };
    std::printf("  %6s %10s %22s %22s\n", "start", "landmarks", "PnP chain", "bundle adjustment");
    for (int start = 50; start < 1250; start += 100) {
        const Window w = collect(camera, seq, start, n);
        const gtsam::Values result = refineWindow(w, camera);
        const gtsam::Pose3 truth = gt[start].between(gt[start + n - 1]);
        const double e_pnp = (w.initial_poses.back().translation() - truth.translation()).norm();
        const gtsam::Pose3 refined = result.at<gtsam::Pose3>(X(n - 1));
        const double e_ba = (refined.translation() - truth.translation()).norm();
        const double r_pnp = degrees(w.initial_poses.back().rotation(), truth.rotation());
        const double r_ba = degrees(refined.rotation(), truth.rotation());
        const size_t landmarks = result.size() - n;
        std::printf("  %6d %10zu %9.1f cm %7.3f deg %9.1f cm %7.3f deg\n", start, landmarks, 100 * e_pnp, r_pnp,
                    100 * e_ba, r_ba);
        sum_pnp += e_pnp;
        sum_ba += e_ba;
        rot_pnp += r_pnp;
        rot_ba += r_ba;
        ++windows;
    }
    std::snprintf(buf, sizeof(buf), "mean %.1f cm / %.3f deg with PnP, %.1f cm / %.3f deg after BA",
                  100 * sum_pnp / windows, rot_pnp / windows, 100 * sum_ba / windows, rot_ba / windows);
    lab::check(rot_ba < 0.95 * rot_pnp && sum_ba < 1.1 * sum_pnp,
               "bundle adjustment cuts the rotation error without hurting the translation", buf);
    std::printf("  A heading error of 0.05 deg turns into 0.9 m of drift after 1 km: rotation is what BA buys.\n");
    return lab::finish();
}
