#include "exercise.hpp"

#include <gtsam/inference/Symbol.h>
#include <gtsam/slam/BetweenFactor.h>

using gtsam::symbol_shorthand::X;

gtsam::NonlinearFactorGraph buildGraph(const Problem& problem, bool robust) {
    namespace nm = gtsam::noiseModel;
    gtsam::NonlinearFactorGraph graph;
    graph.addPrior(X(0), gtsam::Pose2(), nm::Diagonal::Sigmas(gtsam::Vector3::Constant(1e-3)));

    const auto odometry_noise = nm::Diagonal::Sigmas(problem.odometry_sigmas);
    for (const auto& m : problem.odometry)
        graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose2>>(X(m.from), X(m.to), m.relative, odometry_noise);

    nm::Base::shared_ptr loop_noise = nm::Diagonal::Sigmas(problem.loop_sigmas);
    if (robust) loop_noise = nm::Robust::Create(nm::mEstimator::Huber::Create(1.345), loop_noise);
    for (const auto& m : problem.loop_closures)
        graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose2>>(X(m.from), X(m.to), m.relative, loop_noise);
    return graph;
}

gtsam::Values initialGuess(const Problem& problem) {
    gtsam::Values values;
    gtsam::Pose2 pose;
    values.insert(X(0), pose);
    for (const auto& m : problem.odometry) {
        pose = pose.compose(m.relative);
        values.insert(X(m.to), pose);
    }
    return values;
}
