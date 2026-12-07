#include "exercise.hpp"

#include <limits>

std::vector<double> rowCosts(const cv::Mat& left, const cv::Mat& right, int x, int y, int half,
                             int max_disparity) {
    // TODO: one SSD per disparity
    (void)left;
    (void)right;
    (void)x;
    (void)y;
    (void)half;
    return std::vector<double>(max_disparity + 1, std::numeric_limits<double>::infinity());
}

double subpixelMinimum(const std::vector<double>& costs, int best) {
    // TODO: vertex of the parabola through the three costs around best
    (void)costs;
    return best;
}

bool isUnique(const std::vector<double>& costs, int best, double ratio) {
    // TODO
    (void)costs;
    (void)best;
    (void)ratio;
    return true;
}
