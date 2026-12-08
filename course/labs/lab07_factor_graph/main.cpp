// Lab 7 harness: do not edit. Edit exercise.cpp, rebuild, and run:
//   ros2 run twin_vo_labs lab07_factor_graph
//
// The harness simulates the square drive, optimises your graph with Levenberg-Marquardt,
// and compares the result with the truth: odometry alone, with loop closures, with an outlier,
// and with a robust kernel. Then it asks GTSAM how uncertain each pose is.

#include "exercise.hpp"
#include "lab.hpp"

#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/Marginals.h>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <cmath>
#include <random>

using gtsam::symbol_shorthand::X;

namespace {
std::vector<gtsam::Pose2> truePath() {
    std::vector<gtsam::Pose2> path{gtsam::Pose2()};
    for (int lap = 0; lap < 4; ++lap)
        for (int side = 0; side < 4; ++side)
            for (int step = 0; step < 10; ++step) {
                const double turn = step == 9 ? M_PI / 2 : 0.0;  // turn left at each corner
                path.push_back(path.back().compose(gtsam::Pose2(1.0, 0.0, turn)));
            }
    return path;
}

double rmse(const std::vector<gtsam::Pose2>& truth, const gtsam::Values& v) {
    double s = 0;
    for (size_t i = 0; i < truth.size(); ++i)
        s += std::pow((v.at<gtsam::Pose2>(X(i)).translation() - truth[i].translation()).norm(), 2);
    return std::sqrt(s / truth.size());
}

gtsam::Values optimise(const gtsam::NonlinearFactorGraph& graph, const gtsam::Values& initial) {
    return gtsam::LevenbergMarquardtOptimizer(graph, initial).optimize();
}
}  // namespace

int main() {
    char buf[200];
    const auto truth = truePath();
    std::mt19937 rng(3);
    std::normal_distribution<double> n01(0, 1);

    Problem p;
    p.num_poses = static_cast<int>(truth.size());
    p.odometry_sigmas = gtsam::Vector3(0.05, 0.05, 0.02);
    p.loop_sigmas = gtsam::Vector3(0.05, 0.05, 0.01);
    for (int i = 0; i + 1 < p.num_poses; ++i) {
        const gtsam::Pose2 rel = truth[i].between(truth[i + 1]);
        p.odometry.push_back({i, i + 1, rel.compose(gtsam::Pose2(0.05 * n01(rng), 0.05 * n01(rng), 0.02 * n01(rng)))});
    }
    for (int lap = 1; lap < 4; ++lap)  // back at the start, once per lap
        p.loop_closures.push_back({0, 40 * lap, truth[0].between(truth[40 * lap])});
    for (int lap = 1; lap < 4; ++lap)  // back at the third corner
        p.loop_closures.push_back({20, 20 + 40 * lap, truth[20].between(truth[20 + 40 * lap])});

    // ------------------------------------------------------------------ part 1
    lab::section("Part 1: initial guess and graph structure");
    const gtsam::Values initial = initialGuess(p);
    lab::check(initial.size() == truth.size(), "initialGuess has one value per pose",
               std::to_string(initial.size()) + " of " + std::to_string(truth.size()));
    if (lab::failures() > 0) return lab::finish();
    double chain_error = 0;
    for (int i = 0; i + 1 < p.num_poses; ++i) {
        const gtsam::Pose2 rel = initial.at<gtsam::Pose2>(X(i)).between(initial.at<gtsam::Pose2>(X(i + 1)));
        chain_error = std::max(chain_error, (rel.translation() - p.odometry[i].relative.translation()).norm());
    }
    lab::check(chain_error < 1e-9, "initialGuess chains the odometry");

    const auto graph = buildGraph(p, false);
    std::snprintf(buf, sizeof(buf), "%zu factors (expected 1 + %zu + %zu)", graph.size(), p.odometry.size(),
                  p.loop_closures.size());
    lab::check(graph.size() == 1 + p.odometry.size() + p.loop_closures.size(), "one factor per measurement", buf);
    if (lab::failures() > 0) return lab::finish();

    // ------------------------------------------------------------------ part 2
    lab::section("Part 2: optimisation (position RMSE against the truth)");
    const double e_odo = rmse(truth, initial);
    const auto good = optimise(graph, initial);
    const double e_good = rmse(truth, good);

    Problem with_outlier = p;  // a false loop closure: "X(60) is at X(80)'s place", 14 m away
    with_outlier.loop_closures.push_back({60, 80, gtsam::Pose2()});
    const auto plain = optimise(buildGraph(with_outlier, false), initial);
    const auto robust = optimise(buildGraph(with_outlier, true), initial);
    const double e_plain = rmse(truth, plain), e_robust = rmse(truth, robust);

    lab::record("lab07.odometry_m", e_odo);
    lab::record("lab07.loops_m", e_good);
    lab::record("lab07.outlier_gauss_m", e_plain);
    lab::record("lab07.outlier_huber_m", e_robust);
    std::printf("  %-44s %8.2f m\n", "odometry only (initial guess)", e_odo);
    std::printf("  %-44s %8.2f m\n", "+ loop closures", e_good);
    std::printf("  %-44s %8.2f m\n", "+ loop closures + 1 outlier, Gaussian noise", e_plain);
    std::printf("  %-44s %8.2f m\n", "+ loop closures + 1 outlier, Huber kernel", e_robust);
    lab::check(e_good < 0.5 * e_odo, "loop closures pull the drift back");
    lab::check(e_plain > 2 * e_good, "one outlier with Gaussian noise distorts everything");
    lab::check(e_robust < 0.5 * e_plain, "the Huber kernel limits the outlier's pull");

    // ------------------------------------------------------------------ part 3
    lab::section("Part 3: uncertainty from the graph (1-sigma of x, from the marginal covariance)");
    gtsam::NonlinearFactorGraph odo_only;
    {
        Problem q = p;
        q.loop_closures.clear();
        odo_only = buildGraph(q, false);
    }
    const gtsam::Marginals m_odo(odo_only, initial), m_loop(graph, good);
    std::printf("  %6s %16s %18s\n", "pose", "odometry only", "with loop closures");
    for (int i : {10, 40, 80, 120, 160})
        std::printf("  X(%3d) %14.3f m %16.3f m\n", i, std::sqrt(m_odo.marginalCovariance(X(i))(0, 0)),
                    std::sqrt(m_loop.marginalCovariance(X(i))(0, 0)));
    std::printf("  Uncertainty grows along a chain; closing a loop shrinks it.\n");

    // Picture
    cv::Mat img(600, 600, CV_8UC3, cv::Scalar(255, 255, 255));
    auto px = [](const gtsam::Pose2& q) { return cv::Point(cvRound(150 + q.x() * 30), cvRound(450 - q.y() * 30)); };
    auto draw = [&](const gtsam::Values& v, cv::Scalar colour) {
        for (int i = 1; i < p.num_poses; ++i)
            cv::line(img, px(v.at<gtsam::Pose2>(X(i - 1))), px(v.at<gtsam::Pose2>(X(i))), colour, 2, cv::LINE_AA);
    };
    draw(initial, cv::Scalar(0, 140, 255));
    draw(plain, cv::Scalar(200, 0, 160));
    draw(robust, cv::Scalar(0, 150, 0));
    cv::putText(img, "odometry only", {15, 25}, cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 140, 255), 2);
    cv::putText(img, "outlier, Gaussian", {15, 50}, cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(200, 0, 160), 2);
    cv::putText(img, "outlier, Huber", {15, 75}, cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 150, 0), 2);
    cv::imwrite("lab07_graph.png", img);
    std::printf("\n  Trajectories written to lab07_graph.png\n");
    return lab::finish();
}
