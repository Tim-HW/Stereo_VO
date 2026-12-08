// Lab 0 harness: do not edit. Edit exercise.cpp, rebuild, and run:
//   ros2 run twin_vo_labs lab00_poses
//
// Part 1 checks relativeMotion() and chain() on KITTI ground truth.
// Part 2 uses them to show how a tiny error at every frame turns into drift.

#include "exercise.hpp"
#include "lab.hpp"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <vector>

namespace {

std::vector<gtsam::Pose3> loadPoses(const std::string& path) {
    std::vector<gtsam::Pose3> poses;
    std::ifstream file(path);
    std::string line;
    while (std::getline(file, line)) {
        std::istringstream iss(line);
        double m[12];
        int k = 0;
        while (k < 12 && iss >> m[k]) ++k;
        if (k < 12) continue;
        gtsam::Matrix3 R;
        R << m[0], m[1], m[2], m[4], m[5], m[6], m[8], m[9], m[10];
        // The file keeps 9 digits, so R is not exactly a rotation: snap it to the nearest one
        poses.emplace_back(gtsam::Rot3::ClosestTo(R), gtsam::Point3(m[3], m[7], m[11]));
    }
    return poses;
}

double degrees(double rad) { return rad * 180.0 / M_PI; }

}  // namespace

int main() {
    const auto poses = loadPoses(lab::kittiPoses("00"));
    if (poses.size() < 1001) {
        std::printf("Cannot read KITTI ground truth from %s\n", lab::kittiPoses("00").c_str());
        return 2;
    }
    const size_t n = 1000;  // frames used: 100 s of driving

    // ------------------------------------------------------------------ part 1
    lab::section("Part 1: relative motion and chaining (KITTI 00, first 1000 frames)");

    std::vector<gtsam::Pose3> motions;
    int forward = 0, moving = 0;
    std::vector<double> steps;
    for (size_t k = 1; k <= n; ++k) {
        const gtsam::Pose3 m = relativeMotion(poses[k - 1], poses[k]);
        motions.push_back(m);
        const double step = m.translation().norm();
        steps.push_back(step);
        if (step > 0.1) {
            ++moving;
            if (m.translation().z() > 0.9 * step) ++forward;  // camera z points forward
        }
    }
    std::sort(steps.begin(), steps.end());
    const double median_step = steps[steps.size() / 2];

    char buf[200];
    std::snprintf(buf, sizeof(buf), "median step %.2f m per frame (%.0f km/h at 10 Hz)", median_step,
                  median_step * 10 * 3.6);
    lab::check(median_step > 0.3 && median_step < 2.0, "the car moves a plausible distance per frame", buf);
    std::snprintf(buf, sizeof(buf), "%d of %d moving steps go along +z of the previous camera", forward,
                  moving);
    lab::check(moving > 0 && forward > 0.95 * moving, "motions are in the previous camera's frame", buf);

    gtsam::Pose3 T = poses[0];
    for (const auto& m : motions) T = chain(T, m);
    const double end_error = (T.translation() - poses[n].translation()).norm();
    std::snprintf(buf, sizeof(buf), "end-point error %.2e m after %zu frames", end_error, n);
    lab::check(end_error < 1e-6, "chaining the motions rebuilds the trajectory", buf);

    if (lab::failures() > 0) return lab::finish();

    // ------------------------------------------------------------------ part 2
    lab::section("Part 2: drift. Each motion gets a small, constant error, as a real VO would");
    std::printf("  %-28s %16s %18s\n", "error added to every frame", "end-point error", "heading error");

    cv::Mat canvas(700, 700, CV_8UC3, cv::Scalar(255, 255, 255));
    auto pixel = [](const gtsam::Point3& p) {
        return cv::Point(cvRound(350 + p.x() * 1.2), cvRound(620 - p.z() * 1.2));
    };
    auto draw = [&](const std::vector<gtsam::Point3>& path, const cv::Scalar& colour) {
        for (size_t i = 1; i < path.size(); ++i)
            cv::line(canvas, pixel(path[i - 1]), pixel(path[i]), colour, 2, cv::LINE_AA);
    };
    std::vector<gtsam::Point3> truth;
    for (size_t k = 0; k <= n; ++k) truth.push_back(poses[k].translation());
    draw(truth, cv::Scalar(0, 150, 0));

    struct Case { const char* name; const char* key; double yaw_deg; double scale; cv::Scalar colour; };
    const Case cases[] = {
        {"yaw 0.01 deg", "yaw001", 0.01, 1.0, cv::Scalar(0, 140, 255)},
        {"yaw 0.05 deg", "yaw005", 0.05, 1.0, cv::Scalar(0, 0, 230)},
        {"scale +1 %", "scale1", 0.0, 1.01, cv::Scalar(200, 0, 160)},
    };
    double previous_error = 0.0;
    for (const Case& c : cases) {
        // Rotation about the camera's y axis (down): a heading error
        const gtsam::Rot3 yaw_error = gtsam::Rot3::Ry(c.yaw_deg * M_PI / 180.0);
        gtsam::Pose3 T_est = poses[0];
        std::vector<gtsam::Point3> path{T_est.translation()};
        for (const auto& m : motions) {
            const gtsam::Pose3 noisy(m.rotation() * yaw_error, m.translation() * c.scale);
            T_est = chain(T_est, noisy);
            path.push_back(T_est.translation());
        }
        const double err = (T_est.translation() - poses[n].translation()).norm();
        const double heading = degrees(gtsam::Rot3::Logmap(poses[n].rotation().between(T_est.rotation())).norm());
        std::printf("  %-28s %14.1f m %16.1f deg\n", c.name, err, heading);
        lab::record(std::string("lab00.") + c.key + ".end_m", err);
        draw(path, c.colour);
        if (c.scale == 1.0) {
            lab::check(err > previous_error, std::string(c.name) + ": a bigger error per frame drifts more");
            previous_error = err;
        }
    }
    cv::putText(canvas, "ground truth", {20, 30}, cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 150, 0), 2);
    cv::putText(canvas, "yaw 0.01 deg/frame", {20, 55}, cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 140, 255), 2);
    cv::putText(canvas, "yaw 0.05 deg/frame", {20, 80}, cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 0, 230), 2);
    cv::putText(canvas, "scale +1 %", {20, 105}, cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(200, 0, 160), 2);
    cv::imwrite("lab00_drift.png", canvas);
    std::printf("\n  Top-down plot written to lab00_drift.png\n");
    return lab::finish();
}
