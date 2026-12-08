#include "exercise.hpp"

#include <Eigen/Dense>

void reducedCameraSystem(const BlockNormalEquations& eq, Eigen::MatrixXd& S, Eigen::VectorXd& g) {
    S = eq.Hpp;
    g = eq.bp;
    // TODO: subtract every landmark's share (the formulas are in exercise.hpp). Useful:
    //   S.block<6, 6>(6 * i, 6 * j)   the block of S for poses i and j
    //   g.segment<6>(6 * i)           the part of g for pose i
    //   landmark.Hll.inverse()        fine for a 3x3 block
    (void)eq;
}

Eigen::Vector3d landmarkStep(const LandmarkBlock& landmark, const Eigen::VectorXd& dp) {
    // TODO: dl = H_ll^-1 (b_l - sum_i H_il^T dp_i)
    (void)landmark;
    (void)dp;
    return Eigen::Vector3d::Zero();
}
