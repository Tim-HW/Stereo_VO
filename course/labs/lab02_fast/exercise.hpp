#pragma once
// Lab 2: FAST corners
//
// The segment test (Rosten & Drummond, 2006): look at the 16 pixels on a circle of radius 3
// around a candidate pixel p. p is a corner if at least N = 9 *contiguous* circle pixels are
// all brighter than I(p) + t, or all darker than I(p) - t. The circle wraps around: pixel 15
// is next to pixel 0.

#include <opencv2/core.hpp>
#include <opencv2/features2d.hpp>

#include <vector>

// The circle, clockwise from the top: kCircle[i] = (dx, dy) offset of circle pixel i.
constexpr int kCircle[16][2] = {{0, -3}, {1, -3}, {2, -2}, {3, -1}, {3, 0},  {3, 1},  {2, 2},  {1, 3},
                                {0, 3},  {-1, 3}, {-2, 2}, {-3, 1}, {-3, 0}, {-3, -1}, {-2, -2}, {-1, -3}};
constexpr int kContiguous = 9;

// Segment test at (x, y) of an 8-bit grayscale image. (x, y) is at least 3 px from the border.
bool isFastCorner(const cv::Mat& image, int x, int y, int threshold);

// Keep at most max_features corners, strongest response first, skipping any corner closer
// than min_spacing pixels to one already kept, or closer than border pixels to the edge.
std::vector<cv::KeyPoint> spreadFeatures(std::vector<cv::KeyPoint> corners, cv::Size image_size,
                                         int max_features, double min_spacing, int border);
