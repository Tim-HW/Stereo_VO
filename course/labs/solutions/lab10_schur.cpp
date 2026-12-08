#include "exercise.hpp"

#include <Eigen/Dense>

void reducedCameraSystem(const BlockNormalEquations& eq, Eigen::MatrixXd& S, Eigen::VectorXd& g) {
    S = eq.Hpp;
    g = eq.bp;
    for (const LandmarkBlock& l : eq.landmarks) {
        const Eigen::Matrix3d Hll_inv = l.Hll.inverse();
        for (const auto& [i, Hil] : l.Hpl) {
            const Eigen::Matrix<double, 6, 3> HilHllInv = Hil * Hll_inv;
            for (const auto& [j, Hjl] : l.Hpl) S.block<6, 6>(6 * i, 6 * j) -= HilHllInv * Hjl.transpose();
            g.segment<6>(6 * i) -= HilHllInv * l.bl;
        }
    }
}

Eigen::Vector3d landmarkStep(const LandmarkBlock& landmark, const Eigen::VectorXd& dp) {
    Eigen::Vector3d rhs = landmark.bl;
    for (const auto& [i, Hil] : landmark.Hpl) rhs -= Hil.transpose() * dp.segment<6>(6 * i);
    return landmark.Hll.ldlt().solve(rhs);
}
