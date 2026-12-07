#include "exercise.hpp"

#include <gtsam/geometry/Cal3_S2Stereo.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/slam/StereoFactor.h>

using gtsam::symbol_shorthand::L;
using gtsam::symbol_shorthand::X;

gtsam::StereoPoint2 projectStereo(const gtsam::Pose3& T_w_c, const gtsam::Point3& p_w,
                                  const twin_vo::StereoConfig& camera) {
    // TODO: move the point into the camera frame, then project into both cameras
    (void)T_w_c;
    (void)p_w;
    (void)camera;
    return gtsam::StereoPoint2(0, 0, 0);
}

gtsam::Values refineWindow(const Window& window, const twin_vo::StereoConfig& camera) {
    // TODO. Useful:
    //   auto K = std::make_shared<gtsam::Cal3_S2Stereo>(fx, fy, 0.0, cx, cy, baseline);
    //   graph.emplace_shared<gtsam::GenericStereoFactor<gtsam::Pose3, gtsam::Point3>>(
    //       gtsam::StereoPoint2(uL, uR, v), noise, X(frame), L(track), K);
    (void)camera;
    gtsam::Values values;
    for (size_t j = 0; j < window.initial_poses.size(); ++j) values.insert(X(j), window.initial_poses[j]);
    return values;
}
