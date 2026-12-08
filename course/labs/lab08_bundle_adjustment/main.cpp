// Lab 8 harness: do not edit. Edit exercise.cpp, rebuild, and run:
//   ros2 run twin_vo_labs lab08_bundle_adjustment
//
// Part 1 checks projectStereo() against GTSAM's StereoCamera. Part 2 runs twin_vo's front-end
// over 12 windows of 20 KITTI frames each, and compares your bundle adjustment with the PnP
// chain it starts from. (The windows skip the first frames of the sequence, where KITTI's
// ground truth is not reliable.)

#include "exercise.hpp"
#include "kitti_poses.hpp"
#include "kitti_window.hpp"
#include "lab.hpp"

#include <gtsam/geometry/StereoCamera.h>
#include <gtsam/inference/Symbol.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>

using gtsam::symbol_shorthand::X;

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
    int windows = 0, rot_better = 0;
    size_t fewest = SIZE_MAX, most = 0;
    auto degrees = [](const gtsam::Rot3& a, const gtsam::Rot3& b) {
        return gtsam::Rot3::Logmap(a.between(b)).norm() * 180 / M_PI;
    };
    std::printf("  %6s %10s %22s %22s\n", "start", "landmarks", "PnP chain", "bundle adjustment");
    for (int start = 50; start < 1250; start += 100) {
        const Window w = lab::collectWindow(camera, seq, start, n);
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
        rot_better += r_ba < r_pnp;
        fewest = std::min(fewest, landmarks);
        most = std::max(most, landmarks);
    }
    lab::record("lab08.landmarks_min", fewest);
    lab::record("lab08.landmarks_max", most);
    lab::record("lab08.pnp.cm", 100 * sum_pnp / windows);
    lab::record("lab08.ba.cm", 100 * sum_ba / windows);
    lab::record("lab08.pnp.deg", rot_pnp / windows);
    lab::record("lab08.ba.deg", rot_ba / windows);
    lab::record("lab08.rot_better_windows", rot_better);
    std::snprintf(buf, sizeof(buf), "mean %.1f cm / %.3f deg with PnP, %.1f cm / %.3f deg after BA",
                  100 * sum_pnp / windows, rot_pnp / windows, 100 * sum_ba / windows, rot_ba / windows);
    lab::check(rot_ba < 0.95 * rot_pnp && sum_ba < 1.1 * sum_pnp,
               "bundle adjustment cuts the rotation error without hurting the translation", buf);
    std::printf("  A heading error of 0.05 deg turns into 0.9 m of drift after 1 km: rotation is what BA buys.\n");
    return lab::finish();
}
