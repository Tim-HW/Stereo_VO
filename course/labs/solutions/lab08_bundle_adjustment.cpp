#include "exercise.hpp"

#include <gtsam/geometry/Cal3_S2Stereo.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/slam/StereoFactor.h>

#include <map>

using gtsam::symbol_shorthand::L;
using gtsam::symbol_shorthand::X;

gtsam::StereoPoint2 projectStereo(const gtsam::Pose3& T_w_c, const gtsam::Point3& p_w,
                                  const twin_vo::StereoConfig& camera) {
    const gtsam::Point3 p = T_w_c.transformTo(p_w);  // T_c_w * p_w
    const double uL = camera.fx * p.x() / p.z() + camera.cx;
    const double uR = camera.fx * (p.x() - camera.baseline) / p.z() + camera.cx;
    const double v = camera.fy * p.y() / p.z() + camera.cy;
    return gtsam::StereoPoint2(uL, uR, v);
}

gtsam::Values refineWindow(const Window& window, const twin_vo::StereoConfig& camera) {
    namespace nm = gtsam::noiseModel;
    const auto K = std::make_shared<gtsam::Cal3_S2Stereo>(camera.fx, camera.fy, 0.0, camera.cx, camera.cy,
                                                          camera.baseline);
    const auto noise = nm::Robust::Create(nm::mEstimator::Huber::Create(1.345), nm::Isotropic::Sigma(3, 1.0));

    gtsam::NonlinearFactorGraph graph;
    gtsam::Values values;
    graph.addPrior(X(0), gtsam::Pose3(), nm::Diagonal::Sigmas(gtsam::Vector6::Constant(1e-3)));
    for (size_t j = 0; j < window.initial_poses.size(); ++j) values.insert(X(j), window.initial_poses[j]);

    std::map<int, int> seen;  // track -> number of observations
    for (const auto& o : window.observations) ++seen[o.track];

    for (const auto& o : window.observations) {
        if (seen[o.track] < 2) continue;
        if (!values.exists(L(o.track))) {
            // First observation: back-project with the stereo depth, then into the world frame
            const double z = camera.fx * camera.baseline / (o.uL - o.uR);
            const gtsam::Point3 p_c((o.uL - camera.cx) * z / camera.fx, (o.v - camera.cy) * z / camera.fy, z);
            values.insert(L(o.track), window.initial_poses[o.frame].transformFrom(p_c));
        }
        graph.emplace_shared<gtsam::GenericStereoFactor<gtsam::Pose3, gtsam::Point3>>(
            gtsam::StereoPoint2(o.uL, o.uR, o.v), noise, X(o.frame), L(o.track), K);
    }
    return gtsam::LevenbergMarquardtOptimizer(graph, values).optimize();
}
