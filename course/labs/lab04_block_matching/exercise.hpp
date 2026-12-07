#pragma once
// Lab 4: stereo matching along a row
//
// In a rectified pair, the match of left pixel (x, y) is at (x - d, y) in the right image for
// some disparity d >= 0. Block matching compares a small window around the left pixel with
// windows along that row of the right image, and keeps the most similar one.

#include <opencv2/core.hpp>

#include <vector>

// Sum of squared differences between the (2*half+1)^2 window around (x, y) in `left` and the
// window around (x - d, y) in `right`, for every d = 0 .. max_disparity. Images are 8-bit
// grayscale; (x, y) is at least `half` pixels from the border. A window that would leave the
// right image gets an infinite cost (std::numeric_limits<double>::infinity()).
std::vector<double> rowCosts(const cv::Mat& left, const cv::Mat& right, int x, int y, int half,
                             int max_disparity);

// Sub-pixel position of the minimum: fit a parabola through costs[best - 1], costs[best],
// costs[best + 1] and return the position of its lowest point. Return `best` unchanged at the
// ends of the range.
double subpixelMinimum(const std::vector<double>& costs, int best);

// True if the best cost is clearly better than every cost more than 1 step away from it:
// best_cost < ratio * second_best. Repetitive texture (fences, windows) fails this.
bool isUnique(const std::vector<double>& costs, int best, double ratio);
