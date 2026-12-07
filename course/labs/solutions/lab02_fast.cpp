#include "exercise.hpp"

#include <algorithm>
#include <cmath>

bool isFastCorner(const cv::Mat& image, int x, int y, int threshold) {
    const int p = image.at<uchar>(y, x);
    int state[16];  // +1 brighter, -1 darker, 0 similar
    for (int i = 0; i < 16; ++i) {
        const int v = image.at<uchar>(y + kCircle[i][1], x + kCircle[i][0]);
        state[i] = v > p + threshold ? 1 : (v < p - threshold ? -1 : 0);
    }
    for (int sign : {1, -1}) {
        int run = 0;
        for (int i = 0; i < 16 + kContiguous - 1; ++i) {  // go round twice to handle the wrap
            run = state[i % 16] == sign ? run + 1 : 0;
            if (run >= kContiguous) return true;
        }
    }
    return false;
}

std::vector<cv::KeyPoint> spreadFeatures(std::vector<cv::KeyPoint> corners, cv::Size image_size,
                                         int max_features, double min_spacing, int border) {
    std::sort(corners.begin(), corners.end(),
              [](const cv::KeyPoint& a, const cv::KeyPoint& b) { return a.response > b.response; });
    std::vector<cv::KeyPoint> kept;
    for (const auto& c : corners) {
        if (static_cast<int>(kept.size()) >= max_features) break;
        if (c.pt.x < border || c.pt.y < border || c.pt.x >= image_size.width - border ||
            c.pt.y >= image_size.height - border)
            continue;
        const bool too_close = std::any_of(kept.begin(), kept.end(), [&](const cv::KeyPoint& k) {
            return std::hypot(k.pt.x - c.pt.x, k.pt.y - c.pt.y) < min_spacing;
        });
        if (!too_close) kept.push_back(c);
    }
    return kept;
}
