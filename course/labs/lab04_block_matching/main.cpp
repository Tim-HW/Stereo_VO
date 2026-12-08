// Lab 4 harness: do not edit. Edit exercise.cpp, rebuild, and run:
//   ros2 run twin_vo_labs lab04_block_matching
//
// Part 1 checks your matcher on a synthetic shift. Part 2 compares it with twin_vo's
// StereoMatcher, which uses KLT instead of block matching, on a real KITTI pair.

#include "exercise.hpp"
#include "lab.hpp"

#include "twin_vo/frontend/feature_tracker.hpp"
#include "twin_vo/frontend/stereo_matcher.hpp"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>

namespace {
constexpr int kHalf = 5;          // 11 x 11 window
constexpr int kMaxDisparity = 250;  // as twin_vo
constexpr double kUniqueness = 0.8;

// Full matcher: costs -> best integer disparity -> uniqueness -> sub-pixel
bool match(const cv::Mat& l, const cv::Mat& r, int x, int y, double& disparity, bool& rejected) {
    const auto costs = rowCosts(l, r, x, y, kHalf, kMaxDisparity);
    const int best = int(std::min_element(costs.begin(), costs.end()) - costs.begin());
    rejected = false;
    if (!std::isfinite(costs[best])) return false;
    if (!isUnique(costs, best, kUniqueness)) {
        rejected = true;
        return false;
    }
    disparity = subpixelMinimum(costs, best);
    return true;
}
}  // namespace

int main() {
    char buf[220];

    // ------------------------------------------------------------------ part 1
    lab::section("Part 1: a synthetic pair, right = left shifted by 12.4 px");
    cv::theRNG().state = 11;
    cv::Mat noise(200, 400, CV_32F);
    cv::randn(noise, 0, 1);
    cv::GaussianBlur(noise, noise, cv::Size(0, 0), 2.0);
    cv::normalize(noise, noise, 0, 255, cv::NORM_MINMAX);
    cv::Mat left, right;
    noise.convertTo(left, CV_8U);
    const cv::Mat M = (cv::Mat_<double>(2, 3) << 1, 0, -12.4, 0, 1, 0);
    cv::warpAffine(left, right, M, left.size(), cv::INTER_LINEAR, cv::BORDER_REFLECT);

    const auto c = rowCosts(left, right, 200, 100, kHalf, 60);
    lab::check(c.size() == 61 && std::isfinite(c[12]) && c[12] < c[0] && c[12] < c[30],
               "rowCosts is lowest near the true disparity");
    lab::check(std::isinf(rowCosts(left, right, 20, 100, kHalf, 60)[40]),
               "a window that leaves the image costs infinity");
    double worst = 0;
    int failed = 0;
    for (int y = 30; y < 170; y += 20)
        for (int x = 100; x < 380; x += 20) {
            double d;
            bool rejected;
            if (!match(left, right, x, y, d, rejected)) { ++failed; continue; }
            worst = std::max(worst, std::abs(d - 12.4));
        }
    std::snprintf(buf, sizeof(buf), "worst error %.3f px, %d not matched", worst, failed);
    lab::check(failed == 0 && worst < 0.15, "sub-pixel disparity is within 0.15 px", buf);
    {
        // A periodic stripe pattern: every 8 px looks the same
        cv::Mat stripes(60, 200, CV_8UC1);
        for (int x = 0; x < 200; ++x) stripes.col(x).setTo(x % 8 < 4 ? 60 : 190);
        const auto costs = rowCosts(stripes, stripes, 150, 30, kHalf, 60);
        lab::check(!isUnique(costs, 0, kUniqueness), "repeating texture is rejected as not unique");
    }
    if (lab::failures() > 0) return lab::finish();

    // ------------------------------------------------------------------ part 2
    lab::section("Part 2: KITTI 00 frame 0, block matching vs twin_vo's KLT matcher");
    const std::string seq = lab::kittiSequence("00");
    const cv::Mat L = cv::imread(seq + "/image_0/000000.png", cv::IMREAD_GRAYSCALE);
    const cv::Mat R = cv::imread(seq + "/image_1/000000.png", cv::IMREAD_GRAYSCALE);
    if (L.empty() || R.empty()) {
        std::printf("Cannot read KITTI sequence 00\n");
        return 2;
    }
    const twin_vo::StereoConfig camera = twin_vo::StereoConfig::load(lab::twinVoConfig());
    twin_vo::FeatureTracker tracker;
    twin_vo::Features features;
    tracker.topUp(L, features, camera.features_max);
    const auto klt = twin_vo::StereoMatcher(camera).match(L, R, features.points);

    int both = 0, agree = 0, ours_only = 0, klt_only = 0, rejected_count = 0;
    for (size_t i = 0; i < features.size(); ++i) {
        const int x = cvRound(features.points[i].x), y = cvRound(features.points[i].y);
        double d = 0;
        bool rejected = false;
        const bool ours = x >= kHalf && y >= kHalf && x < L.cols - kHalf && y < L.rows - kHalf &&
                          match(L, R, x, y, d, rejected) && d >= 1.0;
        rejected_count += rejected;
        const bool theirs = klt.hasDepth(i);
        if (ours && theirs) {
            ++both;
            agree += std::abs(d - (features.points[i].x - klt.right_u[i])) < 1.0;
        }
        ours_only += ours && !theirs;
        klt_only += theirs && !ours;
    }
    std::printf("  %zu features: both matched %d, block matching only %d, KLT only %d, not unique %d\n",
                features.size(), both, ours_only, klt_only, rejected_count);
    std::snprintf(buf, sizeof(buf), "%d of %d within 1 px of twin_vo's disparity", agree, both);
    lab::record("lab04.both", both);
    lab::record("lab04.agree_pct", 100.0 * agree / both);
    lab::record("lab04.bm_only", ours_only);
    lab::record("lab04.klt_only", klt_only);
    lab::record("lab04.not_unique", rejected_count);
    lab::check(both > 300 && agree > 0.8 * both, "most of your disparities agree with twin_vo's", buf);
    return lab::finish();
}
