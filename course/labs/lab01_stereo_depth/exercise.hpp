#pragma once
// Lab 1: depth from a rectified stereo pair
//
// A point at (X, Y, Z) in the left camera frame (metres; x right, y down, z forward) appears at
//   left image:   u_L = fx * X / Z + cx          v = fy * Y / Z + cy
//   right image:  u_R = fx * (X - b) / Z + cx    (same row v: the pair is rectified)
// where b is the baseline. The disparity is d = u_L - u_R.

#include "twin_vo/stereo_config.hpp"

#include <opencv2/core.hpp>

// Depth Z (metres) of a point whose disparity is `disparity` pixels.
double depthFromDisparity(double disparity, const twin_vo::StereoConfig& camera);

// The 3D point (left camera frame, metres) seen at `pixel` in the left image, at depth Z.
cv::Point3d backProject(const cv::Point2d& pixel, double depth, const twin_vo::StereoConfig& camera);

// How far the depth moves (metres) when the disparity is wrong by `disparity_error` pixels,
// to first order. Write it as a function of the depth.
double depthError(double depth, double disparity_error, const twin_vo::StereoConfig& camera);
