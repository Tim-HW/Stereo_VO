#include "exercise.hpp"

#include <cstdlib>
#include <limits>

std::vector<double> rowCosts(const cv::Mat& left, const cv::Mat& right, int x, int y, int half,
                             int max_disparity) {
    std::vector<double> costs(max_disparity + 1, std::numeric_limits<double>::infinity());
    for (int d = 0; d <= max_disparity; ++d) {
        if (x - d - half < 0) break;
        double ssd = 0.0;
        for (int dy = -half; dy <= half; ++dy)
            for (int dx = -half; dx <= half; ++dx) {
                const double diff = double(left.at<uchar>(y + dy, x + dx)) - right.at<uchar>(y + dy, x - d + dx);
                ssd += diff * diff;
            }
        costs[d] = ssd;
    }
    return costs;
}

double subpixelMinimum(const std::vector<double>& costs, int best) {
    if (best <= 0 || best + 1 >= static_cast<int>(costs.size())) return best;
    const double a = costs[best - 1], b = costs[best], c = costs[best + 1];
    const double denom = a - 2 * b + c;
    if (!(denom > 0)) return best;
    return best + 0.5 * (a - c) / denom;
}

bool isUnique(const std::vector<double>& costs, int best, double ratio) {
    double second = std::numeric_limits<double>::infinity();
    for (int d = 0; d < static_cast<int>(costs.size()); ++d)
        if (std::abs(d - best) > 1 && costs[d] < second) second = costs[d];
    return costs[best] < ratio * second;
}
