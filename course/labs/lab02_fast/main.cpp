// Lab 2 harness: do not edit. Edit exercise.cpp, rebuild, and run:
//   ros2 run twin_vo_labs lab02_fast
//
// Part 1 compares your segment test with OpenCV's FAST-9 on every pixel of a KITTI image.
// Part 2 checks your feature spreading and measures how much of the image it covers.

#include "exercise.hpp"
#include "lab.hpp"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <cmath>
#include <set>
#include <utility>

namespace {
// Share of the cells of a 12 x 4 grid that hold at least one feature
double coverage(const std::vector<cv::KeyPoint>& kps, cv::Size size) {
    std::set<std::pair<int, int>> cells;
    for (const auto& k : kps) cells.insert({int(k.pt.x * 12 / size.width), int(k.pt.y * 4 / size.height)});
    return cells.size() / 48.0;
}
}  // namespace

int main() {
    const cv::Mat image = cv::imread(lab::kittiSequence("00") + "/image_0/000000.png", cv::IMREAD_GRAYSCALE);
    if (image.empty()) {
        std::printf("Cannot read KITTI sequence 00\n");
        return 2;
    }
    const int t = 20;  // twin_vo's threshold
    char buf[200];

    // ------------------------------------------------------------------ part 1
    lab::section("Part 1: segment test on KITTI 00, frame 0 (threshold 20, no non-max suppression)");
    std::vector<cv::KeyPoint> reference;
    cv::FAST(image, reference, t, false, cv::FastFeatureDetector::TYPE_9_16);
    std::set<std::pair<int, int>> ref;
    for (const auto& k : reference) ref.insert({cvRound(k.pt.x), cvRound(k.pt.y)});

    int yours = 0, agree = 0;
    for (int y = 3; y < image.rows - 3; ++y)
        for (int x = 3; x < image.cols - 3; ++x)
            if (isFastCorner(image, x, y, t)) {
                ++yours;
                agree += ref.count({x, y});
            }
    std::snprintf(buf, sizeof(buf), "OpenCV finds %zu corners, you find %d, %d in common", ref.size(), yours,
                  agree);
    lab::record("lab02.corners", ref.size());
    lab::check(yours == static_cast<int>(ref.size()) && agree == yours, "your segment test matches FAST-9", buf);

    // A synthetic corner with an arc that wraps past pixel 15 -> 0
    cv::Mat patch(9, 9, CV_8UC1, cv::Scalar(100));
    for (int i : {12, 13, 14, 15, 0, 1, 2, 3, 4}) patch.at<uchar>(4 + kCircle[i][1], 4 + kCircle[i][0]) = 200;
    lab::check(isFastCorner(patch, 4, 4, t), "an arc that wraps around the circle still counts");
    patch.at<uchar>(4 + kCircle[0][1], 4 + kCircle[0][0]) = 100;  // break the arc
    lab::check(!isFastCorner(patch, 4, 4, t), "a broken arc is not a corner");

    if (lab::failures() > 0) return lab::finish();

    // ------------------------------------------------------------------ part 2
    lab::section("Part 2: spreading 700 corners over the image (twin_vo: 10 px apart, 8 px border)");
    std::vector<cv::KeyPoint> corners;
    cv::FAST(image, corners, t, true, cv::FastFeatureDetector::TYPE_9_16);
    const auto kept = spreadFeatures(corners, image.size(), 700, 10.0, 8);

    double closest = 1e9;
    bool inside = true;
    float strongest = 0.0f;
    for (const auto& c : corners) strongest = std::max(strongest, c.response);
    bool has_strongest = false;
    for (size_t i = 0; i < kept.size(); ++i) {
        const auto& a = kept[i];
        inside &= a.pt.x >= 8 && a.pt.y >= 8 && a.pt.x < image.cols - 8 && a.pt.y < image.rows - 8;
        has_strongest |= a.response == strongest;
        for (size_t j = i + 1; j < kept.size(); ++j)
            closest = std::min(closest, double(std::hypot(a.pt.x - kept[j].pt.x, a.pt.y - kept[j].pt.y)));
    }
    std::snprintf(buf, sizeof(buf), "%zu of %zu corners kept", kept.size(), corners.size());
    lab::check(kept.size() == 700, "keeps exactly max_features when there are enough", buf);
    std::snprintf(buf, sizeof(buf), "closest pair %.1f px", closest);
    lab::check(closest >= 10.0, "no two features closer than 10 px", buf);
    lab::check(inside, "no feature inside the 8 px border");
    lab::check(has_strongest, "the strongest corner is kept");

    // Compare with simply taking the 700 strongest
    std::vector<cv::KeyPoint> strongest700 = corners;
    std::sort(strongest700.begin(), strongest700.end(),
              [](const cv::KeyPoint& a, const cv::KeyPoint& b) { return a.response > b.response; });
    strongest700.resize(std::min<size_t>(700, strongest700.size()));
    const double c_spread = coverage(kept, image.size()), c_strong = coverage(strongest700, image.size());
    std::snprintf(buf, sizeof(buf), "grid cells covered: %.0f %% spread vs %.0f %% for the 700 strongest",
                  100 * c_spread, 100 * c_strong);
    lab::record("lab02.cells_spread_pct", 100 * c_spread);
    lab::record("lab02.cells_strongest_pct", 100 * c_strong);
    lab::check(c_spread > c_strong, "spreading covers more of the image", buf);

    cv::Mat view;
    cv::cvtColor(image, view, cv::COLOR_GRAY2BGR);
    cv::Mat top = view.clone(), bottom = view.clone();
    for (const auto& k : strongest700) cv::circle(top, k.pt, 3, cv::Scalar(0, 200, 255), -1, cv::LINE_AA);
    for (const auto& k : kept) cv::circle(bottom, k.pt, 3, cv::Scalar(255, 80, 0), -1, cv::LINE_AA);
    cv::putText(top, "700 strongest", {10, 30}, cv::FONT_HERSHEY_SIMPLEX, 0.9, cv::Scalar(0, 200, 255), 2);
    cv::putText(bottom, "700 spread (your spreadFeatures)", {10, 30}, cv::FONT_HERSHEY_SIMPLEX, 0.9,
                cv::Scalar(255, 80, 0), 2);
    cv::vconcat(top, bottom, view);
    cv::imwrite("lab02_features.png", view);
    std::printf("\n  Both selections written to lab02_features.png\n");
    return lab::finish();
}
