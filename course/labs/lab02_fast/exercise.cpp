#include "exercise.hpp"

bool isFastCorner(const cv::Mat& image, int x, int y, int threshold) {
    // TODO: classify each circle pixel as brighter, darker or similar, then look for
    // kContiguous brighter (or darker) pixels in a row. Remember the circle wraps around.
    (void)image;
    (void)x;
    (void)y;
    (void)threshold;
    return false;
}

std::vector<cv::KeyPoint> spreadFeatures(std::vector<cv::KeyPoint> corners, cv::Size image_size,
                                         int max_features, double min_spacing, int border) {
    // TODO: sort by response (strongest first), then keep greedily.
    (void)corners;
    (void)image_size;
    (void)max_features;
    (void)min_spacing;
    (void)border;
    return {};
}
