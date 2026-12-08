// Lab 1 harness: do not edit. Edit exercise.cpp, rebuild, and run:
//   ros2 run twin_vo_labs lab01_stereo_depth
//
// Part 1 checks your functions on synthetic points, where the answer is known exactly.
// Part 2 compares them with twin_vo's StereoMatcher on a real KITTI image.
// Part 3 shows how depth uncertainty grows with distance.

#include "exercise.hpp"
#include "lab.hpp"

#include "twin_vo/frontend/feature_tracker.hpp"
#include "twin_vo/frontend/stereo_matcher.hpp"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <cmath>
#include <random>

int main() {
    const twin_vo::StereoConfig camera = twin_vo::StereoConfig::load(lab::twinVoConfig());
    std::printf("KITTI camera: fx = %.1f px, baseline = %.3f m, fx * b = %.1f px.m\n", camera.fx,
                camera.baseline, camera.fx * camera.baseline);
    char buf[200];

    // ------------------------------------------------------------------ part 1
    lab::section("Part 1: synthetic points, projected into both cameras");
    std::mt19937 rng(7);
    std::uniform_real_distribution<double> ux(-15, 15), uy(-2, 3), uz(2, 80);
    double worst_depth = 0.0, worst_point = 0.0;
    for (int i = 0; i < 1000; ++i) {
        const cv::Point3d P(ux(rng), uy(rng), uz(rng));
        const double uL = camera.fx * P.x / P.z + camera.cx;
        const double uR = camera.fx * (P.x - camera.baseline) / P.z + camera.cx;
        const double v = camera.fy * P.y / P.z + camera.cy;
        const double Z = depthFromDisparity(uL - uR, camera);
        const cv::Point3d Q = backProject({uL, v}, Z, camera);
        worst_depth = std::max(worst_depth, std::abs(Z - P.z) / P.z);
        worst_point = std::max(worst_point, cv::norm(Q - P));
    }
    std::snprintf(buf, sizeof(buf), "worst relative error %.1e", worst_depth);
    lab::check(worst_depth < 1e-9, "depthFromDisparity recovers the true depth", buf);
    std::snprintf(buf, sizeof(buf), "worst error %.1e m", worst_point);
    lab::check(worst_point < 1e-6, "backProject recovers the true 3D point", buf);

    const double Z = 20.0, d = camera.fx * camera.baseline / Z;
    const double fb = camera.fx * camera.baseline;
    const double numeric = fb / (d - 0.5) - fb / (d + 0.5);  // the real change, no approximation
    const double yours = 2.0 * depthError(Z, 0.5, camera);
    std::snprintf(buf, sizeof(buf), "at 20 m, +-0.5 px moves the depth by %.2f m; yours says %.2f m", numeric,
                  yours);
    lab::check(std::abs(yours - numeric) < 0.02 * numeric, "depthError matches the real depth change", buf);

    if (lab::failures() > 0) return lab::finish();

    // ------------------------------------------------------------------ part 2
    lab::section("Part 2: a real KITTI stereo pair (sequence 00, frame 0)");
    const std::string seq = lab::kittiSequence("00");
    const cv::Mat left = cv::imread(seq + "/image_0/000000.png", cv::IMREAD_GRAYSCALE);
    const cv::Mat right = cv::imread(seq + "/image_1/000000.png", cv::IMREAD_GRAYSCALE);
    if (left.empty() || right.empty()) {
        std::printf("Cannot read the KITTI images in %s\n", seq.c_str());
        return 2;
    }
    twin_vo::FeatureTracker tracker;
    twin_vo::Features features;
    tracker.topUp(left, features, camera.features_max);
    const twin_vo::StereoMatches stereo = twin_vo::StereoMatcher(camera).match(left, right, features.points);

    int matched = 0;
    double worst = 0.0;
    cv::Mat view;
    cv::cvtColor(left, view, cv::COLOR_GRAY2BGR);
    for (size_t i = 0; i < features.size(); ++i) {
        if (!stereo.hasDepth(i)) continue;
        ++matched;
        const cv::Point2d px = features.points[i];
        const double z = depthFromDisparity(px.x - stereo.right_u[i], camera);
        const cv::Point3d p = backProject(px, z, camera);
        const cv::Point3f& ref = stereo.points_cam[i];
        worst = std::max(worst, cv::norm(p - cv::Point3d(ref.x, ref.y, ref.z)) / ref.z);

        // Colour by depth: red near, blue far
        const double t = std::min(1.0, z / 40.0);
        cv::circle(view, features.points[i], 4, cv::Scalar(255 * t, 0, 255 * (1 - t)), -1, cv::LINE_AA);
    }
    std::snprintf(buf, sizeof(buf), "%d of %zu features have depth; worst difference %.1e (relative)", matched,
                  features.size(), worst);
    lab::record("lab01.depth_features", matched);
    lab::check(matched > 100 && worst < 1e-5, "your back-projection agrees with twin_vo's StereoMatcher", buf);
    cv::putText(view, "depth: red = near, blue = 40 m and farther", {10, 25}, cv::FONT_HERSHEY_SIMPLEX, 0.7,
                cv::Scalar(255, 255, 255), 2);
    cv::imwrite("lab01_depth.png", view);
    std::printf("  Features coloured by depth written to lab01_depth.png\n");

    // ------------------------------------------------------------------ part 3
    lab::section("Part 3: depth uncertainty for a 0.5 px disparity error");
    std::printf("  %8s %12s %16s\n", "depth", "disparity", "depth error");
    for (double z : {5.0, 10.0, 20.0, 40.0, 80.0}) {
        std::printf("  %6.0f m %9.1f px %13.2f m\n", z, camera.fx * camera.baseline / z,
                    depthError(z, 0.5, camera));
    }
    std::printf("  twin_vo ignores stereo points beyond stereo_max_depth = %.0f m.\n", camera.max_depth);
    return lab::finish();
}
