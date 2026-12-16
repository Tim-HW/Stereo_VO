// Lab 10 harness: do not edit. Edit exercise.cpp, rebuild, and run:
//   ros2 run twin_vo_labs lab10_schur
//
// Part 1 checks your elimination on a small random problem, against a dense solve and against
// glass-core's schurMarginalize. Part 2 runs Gauss-Newton with your solver on two 20-frame
// KITTI windows, from the PnP poses, and compares it with GTSAM's Levenberg-Marquardt. Part 3
// marginalises the window's first pose with glass-core, as a sliding window does when a frame
// leaves. Part 4 refines one PnP pose with glass-core's Gauss-Newton, to show that a different
// solver of the same cost finds the same pose.

#include "exercise.hpp"
#include "kitti_poses.hpp"
#include "kitti_window.hpp"
#include "lab.hpp"

#include <glass_core/gauss_newton.hpp>
#include <glass_core/marginalization.hpp>

#include <Eigen/Dense>
#include <gtsam/geometry/Cal3_S2Stereo.h>
#include <gtsam/geometry/StereoCamera.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/GaussianFactorGraph.h>
#include <gtsam/linear/JacobianFactor.h>
#include <gtsam/linear/VectorValues.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/slam/StereoFactor.h>
#include <opencv2/calib3d.hpp>

#include <chrono>
#include <cmath>
#include <map>
#include <random>

using gtsam::symbol_shorthand::L;
using gtsam::symbol_shorthand::X;

namespace {

double millisecondsSince(std::chrono::steady_clock::time_point t0) {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

// The whole H and b, poses last: [landmarks; poses], the order schurMarginalize expects
// (the block to eliminate first).
void denseSystem(const BlockNormalEquations& eq, Eigen::MatrixXd& H, Eigen::VectorXd& b) {
    const int nl = 3 * static_cast<int>(eq.landmarks.size()), np = 6 * eq.poses;
    H = Eigen::MatrixXd::Zero(nl + np, nl + np);
    b = Eigen::VectorXd::Zero(nl + np);
    H.bottomRightCorner(np, np) = eq.Hpp;
    b.tail(np) = eq.bp;
    for (size_t l = 0; l < eq.landmarks.size(); ++l) {
        const LandmarkBlock& lm = eq.landmarks[l];
        H.block<3, 3>(3 * l, 3 * l) = lm.Hll;
        b.segment<3>(3 * l) = lm.bl;
        for (const auto& [i, Hil] : lm.Hpl) {
            H.block<6, 3>(nl + 6 * i, 3 * l) = Hil;
            H.block<3, 6>(3 * l, nl + 6 * i) = Hil.transpose();
        }
    }
}

// Normal equations of a linearised factor graph, split into blocks. GTSAM's linear factors
// are whitened Jacobians: error ||A dx - b||^2, so the normal equations are A^T A dx = A^T b.
BlockNormalEquations blocksFrom(const gtsam::GaussianFactorGraph& linear, int poses,
                                std::map<gtsam::Key, int>& landmark_index) {
    BlockNormalEquations eq;
    eq.poses = poses;
    eq.Hpp = Eigen::MatrixXd::Zero(6 * poses, 6 * poses);
    eq.bp = Eigen::VectorXd::Zero(6 * poses);
    landmark_index.clear();
    std::vector<std::map<int, Eigen::Matrix<double, 6, 3>>> pose_blocks;
    for (const auto& factor : linear) {
        const auto jacobian = std::dynamic_pointer_cast<gtsam::JacobianFactor>(factor);
        const auto [A, b] = jacobian->jacobian();
        if (jacobian->size() == 1) {  // the prior on a pose
            const int i = static_cast<int>(gtsam::Symbol(jacobian->keys()[0]).index());
            eq.Hpp.block<6, 6>(6 * i, 6 * i) += A.transpose() * A;
            eq.bp.segment<6>(6 * i) += A.transpose() * b;
            continue;
        }
        // A stereo factor: keys X(i), L(t); A = [A_p (3x6) | A_l (3x3)]
        const int i = static_cast<int>(gtsam::Symbol(jacobian->keys()[0]).index());
        const gtsam::Key key = jacobian->keys()[1];
        auto [it, added] = landmark_index.try_emplace(key, static_cast<int>(eq.landmarks.size()));
        if (added) {
            eq.landmarks.push_back({Eigen::Matrix3d::Zero(), Eigen::Vector3d::Zero(), {}});
            pose_blocks.emplace_back();
        }
        const Eigen::Matrix<double, 3, 6> Ap = A.leftCols<6>();
        const Eigen::Matrix3d Al = A.rightCols<3>();
        LandmarkBlock& lm = eq.landmarks[it->second];
        lm.Hll += Al.transpose() * Al;
        lm.bl += Al.transpose() * b;
        eq.Hpp.block<6, 6>(6 * i, 6 * i) += Ap.transpose() * Ap;
        eq.bp.segment<6>(6 * i) += Ap.transpose() * b;
        auto& block = pose_blocks[it->second].try_emplace(i, Eigen::Matrix<double, 6, 3>::Zero()).first->second;
        block += Ap.transpose() * Al;
    }
    for (size_t l = 0; l < eq.landmarks.size(); ++l)
        for (const auto& [i, Hil] : pose_blocks[l]) eq.landmarks[l].Hpl.emplace_back(i, Hil);
    return eq;
}

// One Gauss-Newton step with your solver: the corrections of every pose and landmark
gtsam::VectorValues solveWithSchur(const BlockNormalEquations& eq, const std::map<gtsam::Key, int>& landmark_index) {
    Eigen::MatrixXd S;
    Eigen::VectorXd g;
    reducedCameraSystem(eq, S, g);
    const Eigen::VectorXd dp = S.ldlt().solve(g);
    gtsam::VectorValues delta;
    for (int i = 0; i < eq.poses; ++i) delta.insert(X(i), dp.segment<6>(6 * i));
    for (const auto& [key, l] : landmark_index) delta.insert(key, landmarkStep(eq.landmarks[l], dp));
    return delta;
}

double maxRelativeDifference(const Eigen::VectorXd& a, const Eigen::VectorXd& b) {
    return (a - b).cwiseAbs().maxCoeff() / std::max(1e-300, b.cwiseAbs().maxCoeff());
}

// One KITTI window: lab 8's graph (a tight prior on X(0), Huber stereo factors, landmarks from
// their first sighting), solved by Gauss-Newton with your solver, from the PnP poses, then by
// GTSAM's Levenberg-Marquardt for comparison. Prints one row per iteration.
struct WindowRun {
    BlockNormalEquations first;             // the normal equations at the PnP start
    std::map<gtsam::Key, int> landmark_index;
    gtsam::VectorValues first_step;         // your solve of them
    gtsam::GaussianFactorGraph::shared_ptr first_linear;
    double gauss_newton_cost = 0, levenberg_cost = 0;
};

WindowRun runWindow(const twin_vo::StereoConfig& camera, const std::vector<gtsam::Pose3>& gt, int start, int n,
                    int steps) {
    const Window w = lab::collectWindow(camera, lab::kittiSequence("00"), start, n);
    namespace nm = gtsam::noiseModel;
    const auto K = std::make_shared<gtsam::Cal3_S2Stereo>(camera.fx, camera.fy, 0.0, camera.cx, camera.cy,
                                                          camera.baseline);
    const auto noise = nm::Robust::Create(nm::mEstimator::Huber::Create(1.345), nm::Isotropic::Sigma(3, 1.0));
    gtsam::NonlinearFactorGraph graph;
    gtsam::Values values;
    graph.addPrior(X(0), w.initial_poses[0], nm::Isotropic::Sigma(6, 1e-3));
    for (int j = 0; j < n; ++j) values.insert(X(j), w.initial_poses[j]);
    std::map<int, int> sightings;
    for (const Observation& o : w.observations) ++sightings[o.track];
    for (const Observation& o : w.observations) {
        if (sightings[o.track] < 2) continue;
        if (!values.exists(L(o.track))) {
            const gtsam::StereoCamera cam(w.initial_poses[o.frame], K);
            values.insert(L(o.track), cam.backproject(gtsam::StereoPoint2(o.uL, o.uR, o.v)));
        }
        graph.emplace_shared<gtsam::GenericStereoFactor<gtsam::Pose3, gtsam::Point3>>(
            gtsam::StereoPoint2(o.uL, o.uR, o.v), noise, X(o.frame), L(o.track), K);
    }
    const int landmarks = static_cast<int>(values.size()) - n;
    std::printf("  Frames %d-%d: %d poses, %d landmarks, %zu factors. H is %d x %d, S is %d x %d.\n\n", start,
                start + n - 1, n, landmarks, graph.size(), 6 * n + 3 * landmarks, 6 * n + 3 * landmarks, 6 * n,
                6 * n);

    const gtsam::Pose3 truth = gt[start].between(gt[start + n - 1]);
    const std::string tag = "lab10.w" + std::to_string(start) + ".";
    lab::record(tag + "poses", n);
    lab::record(tag + "landmarks", landmarks);
    auto report = [&](const char* name, const std::string& key, const gtsam::Values& v, double step, double ms) {
        const gtsam::Pose3 last = v.at<gtsam::Pose3>(X(n - 1));
        const double cm = 100 * (last.translation() - truth.translation()).norm();
        const double deg = gtsam::Rot3::Logmap(last.rotation().between(truth.rotation())).norm() * 180 / M_PI;
        std::printf("  %-21s %9.1f %8.1f cm %7.3f deg", name, graph.error(v), cm, deg);
        lab::record(tag + key + ".cost", graph.error(v));
        lab::record(tag + key + ".cm", cm);
        lab::record(tag + key + ".deg", deg);
        if (step >= 0) lab::record(tag + key + ".step", step);
        if (step >= 0) std::printf(" %10.1e %6.1f ms", step, ms);
        std::printf("\n");
    };
    std::printf("  %-21s %9s %22s %10s %9s\n", "", "cost", "last pose vs truth", "step |dx|", "solve");
    report("PnP (start)", "pnp", values, -1, -1);

    WindowRun run;
    gtsam::Values gn = values;
    for (int iteration = 1; iteration <= steps; ++iteration) {
        const auto linear = graph.linearize(gn);
        const BlockNormalEquations eq = blocksFrom(*linear, n, run.landmark_index);
        const auto t0 = std::chrono::steady_clock::now();
        const gtsam::VectorValues delta = solveWithSchur(eq, run.landmark_index);
        const double ms = millisecondsSince(t0);
        if (iteration == 1) {
            run.first = eq;
            run.first_step = delta;
            run.first_linear = linear;
        }
        gn = gn.retract(delta);
        char name[32];
        std::snprintf(name, sizeof(name), "Gauss-Newton step %d", iteration);
        if (!std::isfinite(graph.error(gn))) {
            std::printf("  %-21s diverged: the cost is no longer a number\n", name);
            break;
        }
        report(name, "gn" + std::to_string(iteration), gn, delta.vector().norm(), ms);
    }
    const gtsam::Values lm = gtsam::LevenbergMarquardtOptimizer(graph, values).optimize();
    report("GTSAM Levenberg-M.", "lm", lm, -1, -1);
    run.gauss_newton_cost = graph.error(gn);
    run.levenberg_cost = graph.error(lm);
    return run;
}

}  // namespace

int main() {
    char buf[240];

    // ------------------------------------------------------------------ part 1
    lab::section("Part 1: a small random problem (4 poses, 40 landmarks)");
    std::mt19937 rng(10);
    std::normal_distribution<double> gauss;
    std::uniform_int_distribution<int> pick(0, 3);
    BlockNormalEquations toy;
    toy.poses = 4;
    toy.Hpp = Eigen::MatrixXd::Zero(24, 24);
    toy.Hpp.block<6, 6>(0, 0) = 100 * Eigen::Matrix<double, 6, 6>::Identity();  // a prior fixes pose 0
    toy.bp = Eigen::VectorXd::Zero(24);
    for (int l = 0; l < 40; ++l) {
        LandmarkBlock lm{Eigen::Matrix3d::Zero(), Eigen::Vector3d::Zero(), {}};
        const int first = pick(rng), second = (first + 1 + pick(rng) % 3) % 4;  // two different poses
        for (int i : {first, second}) {
            Eigen::Matrix<double, 3, 9> A;  // one random 3-row factor between pose i and landmark l
            Eigen::Vector3d r;
            for (int k = 0; k < 27; ++k) A(k / 9, k % 9) = gauss(rng);
            for (int k = 0; k < 3; ++k) r(k) = gauss(rng);
            const Eigen::Matrix<double, 3, 6> Ap = A.leftCols<6>();
            const Eigen::Matrix3d Al = A.rightCols<3>();
            toy.Hpp.block<6, 6>(6 * i, 6 * i) += Ap.transpose() * Ap;
            toy.bp.segment<6>(6 * i) += Ap.transpose() * r;
            lm.Hll += Al.transpose() * Al;
            lm.bl += Al.transpose() * r;
            lm.Hpl.emplace_back(i, Ap.transpose() * Al);
        }
        toy.landmarks.push_back(lm);
    }
    Eigen::MatrixXd H, Hm, S;
    Eigen::VectorXd b, bm, g;
    denseSystem(toy, H, b);
    reducedCameraSystem(toy, S, g);
    glass_core::schurMarginalize(H, b, 3 * 40, Hm, bm);
    double diff = std::max(maxRelativeDifference(Eigen::Map<Eigen::VectorXd>(S.data(), S.size()),
                                                 Eigen::Map<Eigen::VectorXd>(Hm.data(), Hm.size())),
                           maxRelativeDifference(g, bm));
    std::snprintf(buf, sizeof(buf), "largest difference %.1e (relative)", diff);
    lab::check(diff < 1e-9, "S and g match glass_core::schurMarginalize on the dense H", buf);

    const Eigen::VectorXd full = H.ldlt().solve(b);  // [dl; dp]
    const Eigen::VectorXd dp = S.ldlt().solve(g);
    Eigen::VectorXd mine(full.size());
    for (int l = 0; l < 40; ++l) mine.segment<3>(3 * l) = landmarkStep(toy.landmarks[l], dp);
    mine.tail(24) = dp;
    diff = maxRelativeDifference(mine, full);
    std::snprintf(buf, sizeof(buf), "largest difference %.1e (relative)", diff);
    lab::check(diff < 1e-8, "dp and every dl match the dense solve of H dx = b", buf);
    if (lab::failures() > 0) return lab::finish();

    // ------------------------------------------------------------------ part 2
    lab::section("Part 2: Gauss-Newton with your solver on 20 KITTI frames, from the PnP poses");
    const twin_vo::StereoConfig camera = twin_vo::StereoConfig::load(lab::twinVoConfig());
    const auto gt = lab::loadKittiPoses(lab::kittiPoses("00"));
    if (gt.size() < 800) {
        std::printf("Cannot read KITTI ground truth\n");
        return 2;
    }
    const int n = 20;
    WindowRun run = runWindow(camera, gt, 750, n, 8);

    const gtsam::VectorValues reference = run.first_linear->optimize();  // GTSAM's own elimination
    gtsam::KeyVector keys;
    for (const auto& [key, value] : reference) keys.push_back(key);
    diff = maxRelativeDifference(run.first_step.vector(keys), reference.vector(keys));
    std::snprintf(buf, sizeof(buf), "largest difference %.1e (relative)", diff);
    lab::check(diff < 1e-6, "your first step matches GTSAM's solve of the same linear system", buf);
    std::snprintf(buf, sizeof(buf), "cost %.1f vs %.1f", run.gauss_newton_cost, run.levenberg_cost);
    lab::check(run.gauss_newton_cost < 1.01 * run.levenberg_cost, "Gauss-Newton reaches GTSAM's optimum", buf);

    // The same step without the Schur complement: factorise the whole H
    Eigen::MatrixXd Hfull;
    Eigen::VectorXd bfull;
    denseSystem(run.first, Hfull, bfull);
    auto t0 = std::chrono::steady_clock::now();
    const Eigen::VectorXd dense = Hfull.llt().solve(bfull);
    const double dense_ms = millisecondsSince(t0);
    t0 = std::chrono::steady_clock::now();
    solveWithSchur(run.first, run.landmark_index);
    const double schur_ms = millisecondsSince(t0);
    std::snprintf(buf, sizeof(buf), "%.1f ms with the Schur complement, %.0f ms dense (%.0fx)", schur_ms, dense_ms,
                  dense_ms / schur_ms);
    lab::check(dense.allFinite() && dense_ms > 10 * schur_ms, "eliminating the landmarks is over 10x faster", buf);

    lab::section("Part 2b: the same solver on frames 150-169, where the PnP start is worse");
    runWindow(camera, gt, 150, n, 4);
    std::printf("  Your step is exact for the linearised problem, but far from the optimum the linearisation\n"
                "  is poor and the full step overshoots. Levenberg-Marquardt shortens the step until the\n"
                "  cost goes down: that damping is what plain Gauss-Newton lacks.\n");

    // ------------------------------------------------------------------ part 3
    lab::section("Part 3: marginalise pose 0 with glass-core, as a sliding window does");
    reducedCameraSystem(run.first, S, g);
    glass_core::schurMarginalize(S, g, 6, Hm, bm);  // eliminate pose 0 from the poses-only system
    const Eigen::VectorXd kept = Hm.ldlt().solve(bm), all = S.ldlt().solve(g);
    diff = maxRelativeDifference(kept, all.tail(6 * (n - 1)));
    std::snprintf(buf, sizeof(buf), "largest difference %.1e (relative)", diff);
    lab::check(diff < 1e-6, "the prior left on the other poses gives the same step as the full system", buf);
    const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eig(Hm);
    const double lo = eig.eigenvalues()(0), hi = eig.eigenvalues()(eig.eigenvalues().size() - 1);
    std::printf("  The prior's eigenvalues span %.1e to %.1e (condition number %.0e). It is linearised\n"
                "  at the estimate of the moment and never again: module 8, going further.\n", lo, hi, hi / lo);
    // ------------------------------------------------------------------ part 4
    lab::section("Part 4: same cost, same answer: refine one PnP pose with glass-core (frames 750 -> 751)");
    const Window pair = lab::collectWindow(camera, lab::kittiSequence("00"), 750, 2);
    std::map<int, cv::Point3f> in_prev;  // track -> its point in camera 750, from the stereo pair
    for (const Observation& o : pair.observations)
        if (o.frame == 0) {
            const double z = camera.fx * camera.baseline / (o.uL - o.uR);
            in_prev[o.track] = cv::Point3f((o.uL - camera.cx) * z / camera.fx, (o.v - camera.cy) * z / camera.fy, z);
        }
    std::vector<cv::Point3f> obj;  // what twin_vo's PnP sees: 3D points in 750, pixels in 751
    std::vector<cv::Point2f> img;
    for (const Observation& o : pair.observations)
        if (o.frame == 1 && in_prev.count(o.track)) {
            obj.push_back(in_prev[o.track]);
            img.emplace_back(o.uL, o.v);
        }

    // OpenCV, as twin_vo calls it: RANSAC, then Levenberg-Marquardt on the inliers
    cv::Mat rvec, tvec, Rcv;
    std::vector<int> inliers;
    cv::solvePnPRansac(obj, img, camera.cameraMatrix(), cv::noArray(), rvec, tvec, false, 100, 2.0, 0.999, inliers,
                       cv::SOLVEPNP_ITERATIVE);
    cv::Rodrigues(rvec, Rcv);
    Eigen::Matrix3d R;
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) R(r, c) = Rcv.at<double>(r, c);
    const Sophus::SE3d opencv(Sophus::SO3d::fitToSO3(R), Eigen::Vector3d(tvec.at<double>(0), tvec.at<double>(1),
                                                                          tvec.at<double>(2)));

    // glass-core: the same reprojection cost on the same inliers, from "the camera did not move".
    // Left perturbation, xi = [rho; phi]: d(Exp(xi) T P)/dxi = [I, -[TP]x].
    auto reprojection = [&](const Sophus::SE3d& T, glass_core::NormalEquations& eq) {
        for (int i : inliers) {
            const Eigen::Vector3d p = T * Eigen::Vector3d(obj[i].x, obj[i].y, obj[i].z);
            const double iz = 1.0 / p.z();
            Eigen::Matrix<double, 2, 3> Jproj;
            Jproj << camera.fx * iz, 0, -camera.fx * p.x() * iz * iz, 0, camera.fy * iz, -camera.fy * p.y() * iz * iz;
            Eigen::Matrix<double, 3, 6> Jpose;
            Jpose << Eigen::Matrix3d::Identity(), -Sophus::SO3d::hat(p);
            const Eigen::Matrix<double, 2, 6> J = Jproj * Jpose;
            constexpr double kNoHuber = 1e9;  // plain least squares, as OpenCV minimises
            eq.addScalar(camera.fx * p.x() * iz + camera.cx - img[i].x, J.row(0), kNoHuber);
            eq.addScalar(camera.fy * p.y() * iz + camera.cy - img[i].y, J.row(1), kNoHuber);
        }
    };
    Sophus::SE3d glass;  // identity
    glass_core::GaussNewtonParams params;
    params.min_residuals = 12;
    params.eps_translation = 1e-9;
    params.eps_rotation = 1e-10;
    const glass_core::GaussNewtonResult result = glass_core::optimizeSE3(glass, params, reprojection);

    auto rmse = [&](const Sophus::SE3d& T) {
        glass_core::NormalEquations eq;
        reprojection(T, eq);
        return eq.rmse();
    };
    const double dt = (glass.translation() - opencv.translation()).norm();
    const double dr = (glass.so3().inverse() * opencv.so3()).log().norm();
    lab::check(result.valid && dt < 1e-5 && dr < 1e-6, "glass-core, started from no motion, lands on OpenCV's pose");
    lab::record("lab10.pnp.inliers", inliers.size());
    lab::record("lab10.pnp.iterations", result.iterations);
    lab::record("lab10.pnp.rmse_px", rmse(opencv));
    std::printf("  %zu inliers, %d iterations: %.1e m and %.1e rad apart\n", inliers.size(), result.iterations, dt, dr);
    std::printf("  reprojection RMSE: OpenCV %.6f px, glass-core %.6f px\n", rmse(opencv), rmse(glass));

    // Both against the ground truth's motion: the same answer has the same error
    const gtsam::Pose3 truth = gt[750].between(gt[751]);
    auto error = [&](const Sophus::SE3d& T_curr_prev) {
        const Sophus::SE3d m = T_curr_prev.inverse();  // the camera's motion
        const gtsam::Pose3 motion(gtsam::Rot3(m.rotationMatrix()), gtsam::Point3(m.translation()));
        const gtsam::Pose3 e = truth.between(motion);
        return std::make_pair(100 * e.translation().norm(), e.rotation().axisAngle().second * 180 / M_PI);
    };
    const auto [cv_cm, cv_deg] = error(opencv);
    const auto [gc_cm, gc_deg] = error(glass);
    lab::record("lab10.pnp.cm", cv_cm);
    lab::record("lab10.pnp.deg", cv_deg);
    std::printf("  vs ground truth: OpenCV %.2f cm %.4f deg, glass-core %.2f cm %.4f deg\n"
                "  The minimum belongs to the cost, not to the solver. To beat PnP, a solver needs a cost with\n"
                "  more information in it: Part 2's window, where a landmark is seen by up to 20 frames.\n",
                cv_cm, cv_deg, gc_cm, gc_deg);
    return lab::finish();
}
