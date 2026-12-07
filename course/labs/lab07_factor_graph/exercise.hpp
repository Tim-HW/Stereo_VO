#pragma once
// Lab 7: a first factor graph with GTSAM
//
// A robot drives a 10 m x 10 m square, four times round, in 1 m steps: poses X(0) .. X(160)
// (gtsam::Pose2: x, y, heading). It measures:
//   - odometry: the noisy motion between consecutive poses (like a VO)
//   - loop closures: the relative pose between two poses at the same place, from recognising it
// The harness then adds one wrong loop closure (an outlier), as happens in practice.
//
// GTSAM cheat sheet (see course/reference/factor-graphs.html):
//   using gtsam::symbol_shorthand::X;                  X(i) is the key of pose i
//   graph.addPrior(X(0), pose, noise);                 a unary factor
//   graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose2>>(X(i), X(j), measured, noise);
//   gtsam::noiseModel::Diagonal::Sigmas(gtsam::Vector3(sx, sy, stheta))
//   gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Huber::Create(1.345), noise)
//   values.insert(X(i), pose);

#include <gtsam/geometry/Pose2.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>

#include <vector>

struct Measurement {
    int from, to;           // pose indices
    gtsam::Pose2 relative;  // measured T_from_to
};

struct Problem {
    int num_poses;
    std::vector<Measurement> odometry;       // from = i, to = i + 1
    std::vector<Measurement> loop_closures;  // may include a wrong one
    gtsam::Vector3 odometry_sigmas;          // x (m), y (m), heading (rad)
    gtsam::Vector3 loop_sigmas;
};

// The factor graph: a tight prior holding X(0) at the origin (sigmas 1e-3), one BetweenFactor
// per odometry measurement and one per loop closure. With robust = true, the loop-closure
// noise model is wrapped in a Huber kernel.
gtsam::NonlinearFactorGraph buildGraph(const Problem& problem, bool robust);

// The starting point for the optimiser: chain the odometry from the origin (lab 0 again).
gtsam::Values initialGuess(const Problem& problem);
