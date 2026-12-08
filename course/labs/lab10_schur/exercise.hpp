#pragma once
// Lab 10: inside the solver
//
// One Gauss-Newton step of bundle adjustment solves the normal equations H dx = b, where
// dx holds a correction for every pose (6 numbers) and every landmark (3 numbers). The
// harness linearises a KITTI window and gives you H and b already split into blocks:
//
//        poses  landmarks
//      [ H_pp    H_pl ] [dp]   [b_p]
//      [ H_lp    H_ll ] [dl] = [b_l]       H_lp = H_pl^T
//
// H_ll is block diagonal: a stereo factor touches one pose and one landmark, so two
// landmarks are never coupled directly. Each landmark therefore brings its own 3x3 block,
// its own 3 numbers of b, and one 6x3 block for each pose that sees it. That is all you need
// to solve for dp without ever building the whole H.

#include <Eigen/Core>

#include <utility>
#include <vector>

// What one landmark contributes to the normal equations
struct LandmarkBlock {
    Eigen::Matrix3d Hll;                                            // its 3x3 diagonal block
    Eigen::Vector3d bl;                                             // its 3 entries of b
    std::vector<std::pair<int, Eigen::Matrix<double, 6, 3>>> Hpl;   // (pose index i, block H_il)
};

struct BlockNormalEquations {
    int poses = 0;
    Eigen::MatrixXd Hpp;   // 6 poses x 6 poses: pose-pose terms (the prior on pose 0, ...)
    Eigen::VectorXd bp;    // 6 poses
    std::vector<LandmarkBlock> landmarks;
};

// Eliminate every landmark (the Schur complement): the reduced camera system S dp = g, with
//   S = H_pp - sum over landmarks of H_pl H_ll^-1 H_lp
//   g = b_p  - sum over landmarks of H_pl H_ll^-1 b_l
// For one landmark, H_pl H_ll^-1 H_lp has a 6x6 block (i, j) for every pair of poses i, j
// that both see it: H_il H_ll^-1 H_jl^T.
void reducedCameraSystem(const BlockNormalEquations& eq, Eigen::MatrixXd& S, Eigen::VectorXd& g);

// Back-substitution: once dp is known, one landmark's correction is
//   dl = H_ll^-1 (b_l - H_lp dp)      with H_lp dp = sum over its poses i of H_il^T dp_i
// (dp_i: the 6 entries of dp from 6 i).
Eigen::Vector3d landmarkStep(const LandmarkBlock& landmark, const Eigen::VectorXd& dp);
