#pragma once
// Lab 8: bundle adjustment over a window of frames
//
// The harness tracks features over a window of consecutive KITTI frames with twin_vo's
// front-end, and gives you every stereo observation plus a first guess of each pose from PnP.
// You build the factor graph that twin_vo's SlidingWindowBA builds, and solve it.
//
//   poses     X(j): T_w_c of frame j of the window; the window's first frame is the world
//   landmarks L(t): the 3D point (world frame) of feature track t
//   factors   one stereo factor per observation: measured (uL, uR, v) vs projected

#include "twin_vo/stereo_config.hpp"

#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/StereoPoint2.h>
#include <gtsam/nonlinear/Values.h>

#include <vector>

struct Observation {
    int frame;          // 0 .. number of frames - 1
    int track;          // feature track id: the same 3D point in every frame
    double uL, uR, v;   // pixels: left column, right column, row
};

struct Window {
    std::vector<gtsam::Pose3> initial_poses;  // from PnP; initial_poses[0] is the identity
    std::vector<Observation> observations;
};

// Where a world point appears in the stereo pair of a camera at pose T_w_c (module 1, plus
// a change of frame). Return (uL, uR, v).
gtsam::StereoPoint2 projectStereo(const gtsam::Pose3& T_w_c, const gtsam::Point3& p_w,
                                  const twin_vo::StereoConfig& camera);

// Build and solve the window's factor graph:
//   - a tight prior (sigmas 1e-3) holding X(0) at the identity: it fixes the world frame
//   - every pose X(j) starts at initial_poses[j]
//   - every track seen in at least 2 frames becomes a landmark L(track), initialised by
//     back-projecting its first observation (module 1) and moving it into the world frame
//   - one gtsam::GenericStereoFactor<gtsam::Pose3, gtsam::Point3> per observation of those
//     tracks, with an isotropic 1 px noise wrapped in a Huber kernel (k = 1.345)
// Optimise with gtsam::LevenbergMarquardtOptimizer and return the result.
gtsam::Values refineWindow(const Window& window, const twin_vo::StereoConfig& camera);
