// Lab 5 harness: do not edit. Edit exercise.cpp, rebuild, and run:
//   ros2 run twin_vo_labs lab05_pnp_ransac
//
// Part 1 checks each function on synthetic data with known answers. Part 2 builds your first
// complete stereo VO: twin_vo's tracker and stereo matcher, your PnP, and the chaining of
// lab 0, on the first 500 frames of KITTI 00.

#include "exercise.hpp"
#include "lab.hpp"

#include "twin_vo/frontend/feature_tracker.hpp"
#include "twin_vo/frontend/stereo_matcher.hpp"

#include <opencv2/imgcodecs.hpp>

#include <cmath>
#include <fstream>
#include <random>
#include <sstream>

namespace {
std::vector<gtsam::Point3> loadPositions(const std::string& path, size_t n) {
    std::vector<gtsam::Point3> out;
    std::ifstream f(path);
    std::string line;
    while (out.size() < n && std::getline(f, line)) {
        std::istringstream s(line);
        double m[12];
        for (double& v : m) s >> v;
        out.emplace_back(m[3], m[7], m[11]);
    }
    return out;
}
}  // namespace

int main() {
    char buf[220];
    const twin_vo::StereoConfig camera = twin_vo::StereoConfig::load(lab::twinVoConfig());
    const cv::Mat K = camera.cameraMatrix();

    // ------------------------------------------------------------------ part 1
    lab::section("Part 1: synthetic data");
    const int k = ransacIterations(0.9, 0.5, 4);
    std::snprintf(buf, sizeof(buf), "w = 0.5, n = 4, z = 0.9 gives %d (Fischler & Bolles: 35.7)", k);
    lab::check(k == 36, "ransacIterations matches the paper's example", buf);
    std::snprintf(buf, sizeof(buf), "%d samples at 30 %% inliers, %d at 70 %%", ransacIterations(0.999, 0.3, 4),
                  ransacIterations(0.999, 0.7, 4));
    lab::check(ransacIterations(0.999, 0.3, 4) > 10 * ransacIterations(0.999, 0.7, 4),
               "fewer inliers need many more samples", buf);

    // A known motion and 200 points, 35 % of them wrong
    const gtsam::Pose3 truth(gtsam::Rot3::Ypr(0.03, -0.01, 0.005), gtsam::Point3(0.05, -0.02, 0.9));
    const gtsam::Pose3 T_curr_prev = truth.inverse();
    std::mt19937 rng(5);
    std::uniform_real_distribution<double> ux(-12, 12), uy(-2, 3), uz(4, 40), noise(-0.3, 0.3), wrong(0, 1);
    std::vector<cv::Point3f> pts;
    std::vector<cv::Point2f> px;
    std::vector<bool> is_outlier;
    while (pts.size() < 200) {
        const gtsam::Point3 p(ux(rng), uy(rng), uz(rng));
        const gtsam::Point3 c = T_curr_prev.transformFrom(p);
        if (c.z() < 1) continue;
        cv::Point2f pixel(camera.fx * c.x() / c.z() + camera.cx + noise(rng),
                          camera.fy * c.y() / c.z() + camera.cy + noise(rng));
        const bool out = wrong(rng) < 0.35;
        if (out) pixel += cv::Point2f(40 * (wrong(rng) - 0.5), 40 * (wrong(rng) - 0.5));
        pts.emplace_back(p.x(), p.y(), p.z());
        px.push_back(pixel);
        is_outlier.push_back(out);
    }
    cv::Mat rvec, tvec;
    std::vector<int> inliers;
    const bool ok = ransacPnP(pts, px, K, 2.0, 30, rvec, tvec, inliers);
    lab::check(ok, "ransacPnP finds a pose with 35 % outliers");
    if (ok) {
        const gtsam::Pose3 motion = cameraMotion(rvec, tvec);
        const gtsam::Pose3 err = truth.between(motion);
        int false_in = 0;
        for (int i : inliers) false_in += is_outlier[i];
        std::snprintf(buf, sizeof(buf), "%.1f mm and %.3f deg off; %zu inliers, %d of them wrong",
                      1000 * err.translation().norm(), gtsam::Rot3::Logmap(err.rotation()).norm() * 180 / M_PI,
                      inliers.size(), false_in);
        lab::check(err.translation().norm() < 0.01 && gtsam::Rot3::Logmap(err.rotation()).norm() < 0.002,
                   "cameraMotion recovers the true motion (T_prev_curr)", buf);
    }
    if (lab::failures() > 0) return lab::finish();

    // ------------------------------------------------------------------ part 2
    lab::section("Part 2: your first VO, KITTI 00 frames 0-499 (no bundle adjustment)");
    const std::string seq = lab::kittiSequence("00");
    const size_t n = 500;
    const auto gt = loadPositions(lab::kittiPoses("00"), n);
    twin_vo::FeatureTracker tracker;
    twin_vo::StereoMatcher matcher(camera);
    twin_vo::Features prev_features;
    twin_vo::StereoMatches prev_stereo;
    cv::Mat prev_left;
    gtsam::Pose3 pose, last_motion;
    int failures = 0;
    double driven = 0;
    size_t matches = 0, outliers = 0;  // over the frames where RANSAC found a pose
    for (size_t i = 0; i < n; ++i) {
        char name[32];
        std::snprintf(name, sizeof(name), "%06zu.png", i);
        const cv::Mat left = cv::imread(seq + "/image_0/" + name, cv::IMREAD_GRAYSCALE);
        const cv::Mat right = cv::imread(seq + "/image_1/" + name, cv::IMREAD_GRAYSCALE);
        twin_vo::Features features;
        if (i > 0) {
            std::vector<size_t> source;
            features = tracker.track(prev_left, left, prev_features, source);
            std::vector<cv::Point3f> obj;
            std::vector<cv::Point2f> img;
            for (size_t j = 0; j < features.size(); ++j)
                if (prev_stereo.hasDepth(source[j])) {
                    obj.push_back(prev_stereo.points_cam[source[j]]);
                    img.push_back(features.points[j]);
                }
            cv::Mat r, t;
            std::vector<int> in;
            if (ransacPnP(obj, img, K, 2.0, camera.pnp_min_inliers, r, t, in)) {
                last_motion = cameraMotion(r, t);
                matches += obj.size();
                outliers += obj.size() - in.size();
            } else {
                ++failures;  // keep the previous motion: constant velocity
            }
            pose = pose.compose(last_motion);
            driven += (gt[i] - gt[i - 1]).norm();
        }
        if (static_cast<int>(features.size()) < camera.features_min) tracker.topUp(left, features, camera.features_max);
        prev_stereo = matcher.match(left, right, features.points);
        prev_features = std::move(features);
        prev_left = left;
        if ((i + 1) % 100 == 0) std::printf("  frame %zu\n", i + 1);
    }
    const double end_error = (pose.translation() - gt[n - 1]).norm();
    std::snprintf(buf, sizeof(buf), "end-point error %.1f m after %.0f m (%.2f %%), %d PnP failures", end_error,
                  driven, 100 * end_error / driven, failures);
    lab::record("lab05.end_m", end_error);
    lab::record("lab05.driven_m", driven);
    lab::record("lab05.end_pct", 100 * end_error / driven);
    const double outlier_pct = matches ? 100.0 * outliers / matches : 0;
    lab::record("lab05.outlier_pct", outlier_pct);
    std::printf("  RANSAC set aside %.1f %% of %zu matches as outliers (over 2 px off).\n", outlier_pct, matches);
    lab::check(end_error / driven < 0.03 && failures < 5, "your VO stays within 3 % of the distance", buf);
    return lab::finish();
}
