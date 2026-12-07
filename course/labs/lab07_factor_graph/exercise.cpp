#include "exercise.hpp"

#include <gtsam/inference/Symbol.h>
#include <gtsam/slam/BetweenFactor.h>

using gtsam::symbol_shorthand::X;

gtsam::NonlinearFactorGraph buildGraph(const Problem& problem, bool robust) {
    gtsam::NonlinearFactorGraph graph;
    // TODO: prior, odometry factors, loop-closure factors
    (void)problem;
    (void)robust;
    return graph;
}

gtsam::Values initialGuess(const Problem& problem) {
    gtsam::Values values;
    // TODO: X(0) at the origin, then chain the odometry
    (void)problem;
    return values;
}
