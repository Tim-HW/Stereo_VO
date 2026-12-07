#pragma once
// Lab 0: chaining camera poses
//
// Notation (see course/reference/notation.html):
//   T_a_b is the pose of frame b expressed in frame a. It maps a point from frame b into
//   frame a:  p_a = T_a_b * p_b.  Frames: w = world (the first camera), prev / curr = the
//   camera at two consecutive images.
//
// gtsam::Pose3 cheat sheet:
//   A.compose(B)   the product A * B
//   A.inverse()    A^-1

#include <gtsam/geometry/Pose3.h>

// The camera's motion between two images, T_prev_curr, from the two absolute poses.
gtsam::Pose3 relativeMotion(const gtsam::Pose3& T_w_prev, const gtsam::Pose3& T_w_curr);

// The new absolute pose T_w_curr, from the previous pose and the motion. This is what a VO
// does at every frame.
gtsam::Pose3 chain(const gtsam::Pose3& T_w_prev, const gtsam::Pose3& T_prev_curr);
