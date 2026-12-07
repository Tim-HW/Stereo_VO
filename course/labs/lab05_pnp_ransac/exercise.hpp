#pragma once
// Lab 5: camera motion with PnP + RANSAC
//
// Perspective-n-Point: given 3D points (previous camera frame, metres) and the pixels where
// they appear now, find the rotation rvec and translation tvec that project them there:
//     pixel ~ K * (R(rvec) * point + tvec)
// RANSAC (Fischler & Bolles, 1981) makes it robust to wrong tracks: fit the pose to random
// minimal samples, keep the one most points agree with, refit on those inliers.

#include <gtsam/geometry/Pose3.h>
#include <opencv2/core.hpp>

#include <vector>

// Number of random samples needed so that, with probability `confidence`, at least one
// sample holds only inliers, when a fraction `inlier_ratio` of the data are inliers and a
// sample has `sample_size` points. Round up.
int ransacIterations(double confidence, double inlier_ratio, int sample_size);

// Indices of the correspondences whose reprojection error under (rvec, tvec) is at most
// `threshold` pixels. cv::projectPoints() does the projection.
std::vector<int> findInliers(const std::vector<cv::Point3f>& points, const std::vector<cv::Point2f>& pixels,
                             const cv::Mat& K, const cv::Mat& rvec, const cv::Mat& tvec, double threshold);

// RANSAC around a minimal solver: sample 4 correspondences, solve with
// cv::solvePnP(..., cv::SOLVEPNP_AP3P), count inliers, keep the best; update the number of
// iterations from the best inlier ratio so far (at most max_iterations). Then refine on all
// inliers with cv::solvePnP(..., useExtrinsicGuess = true, cv::SOLVEPNP_ITERATIVE).
// Return false if no sample reached min_inliers.
bool ransacPnP(const std::vector<cv::Point3f>& points, const std::vector<cv::Point2f>& pixels, const cv::Mat& K,
               double threshold, int min_inliers, cv::Mat& rvec, cv::Mat& tvec, std::vector<int>& inliers,
               int max_iterations = 200);

// PnP's (rvec, tvec) maps previous-camera points into the current camera: T_curr_prev.
// Return the camera's motion T_prev_curr. cv::Rodrigues() turns rvec into a matrix.
gtsam::Pose3 cameraMotion(const cv::Mat& rvec, const cv::Mat& tvec);
