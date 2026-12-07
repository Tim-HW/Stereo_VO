#pragma once
// Lab 6: measuring a VO
//
// gt[i] and est[i] are camera poses T_w_c at frame i, both starting at the identity, so no
// alignment is needed. Every metric uses translations in metres.
//
//   ATE (absolute trajectory error): RMSE over frames of || t(gt[i]) - t(est[i]) ||
//   RPE (relative pose error, Sturm et al. 2012): compare the motion over delta frames,
//       E_i = (gt[i]^-1 gt[i+delta])^-1 (est[i]^-1 est[i+delta]),  RMSE of || t(E_i) ||
//   KITTI drift (Geiger et al. 2012): for segments of `length` metres of ground-truth path,
//       starting every 10th frame, || t(E) || / length, averaged, in percent; E as for RPE,
//       from the segment's first frame to the first frame at least `length` metres further.

#include <gtsam/geometry/Pose3.h>

#include <vector>

double ateRmse(const std::vector<gtsam::Pose3>& gt, const std::vector<gtsam::Pose3>& est);

double rpeRmse(const std::vector<gtsam::Pose3>& gt, const std::vector<gtsam::Pose3>& est, int delta);

// Returns a negative value if the path is shorter than `length`.
double kittiDrift(const std::vector<gtsam::Pose3>& gt, const std::vector<gtsam::Pose3>& est, double length);
