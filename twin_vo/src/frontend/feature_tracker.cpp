#include "twin_vo/frontend/feature_tracker.hpp"

#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

#include <algorithm>

namespace twin_vo {

namespace {
constexpr int kFastThreshold = 20;
constexpr float kMaxRoundTripError = 1.0f;  // px
constexpr int kBorder = 8;                  // px
constexpr int kMinSpacing = 10;             // px between features
const cv::Size kKltWindow(21, 21);
constexpr int kKltLevels = 3;
}  // namespace

void Features::filter(const std::vector<bool>& keep) {
    size_t w = 0;
    for (size_t i = 0; i < points.size(); ++i) {
        if (!keep[i]) continue;
        points[w] = points[i];
        ids[w] = ids[i];
        ++w;
    }
    points.resize(w);
    ids.resize(w);
}

FeatureTracker::FeatureTracker()
    : detector_(cv::FastFeatureDetector::create(kFastThreshold, true)),
      klt_criteria_(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 30, 0.01) {}

Features FeatureTracker::track(const cv::Mat& prev_image, const cv::Mat& image,
                               const Features& previous, std::vector<size_t>& source) const {
    Features tracked;
    source.clear();
    if (previous.points.empty()) return tracked;

    std::vector<cv::Point2f> forward, back;
    std::vector<uchar> ok_forward, ok_back;
    std::vector<float> err;
    cv::calcOpticalFlowPyrLK(prev_image, image, previous.points, forward, ok_forward, err,
                             kKltWindow, kKltLevels, klt_criteria_);
    cv::calcOpticalFlowPyrLK(image, prev_image, forward, back, ok_back, err, kKltWindow,
                             kKltLevels, klt_criteria_);

    for (size_t i = 0; i < forward.size(); ++i) {
        if (!ok_forward[i] || !ok_back[i]) continue;
        if (cv::norm(back[i] - previous.points[i]) > kMaxRoundTripError) continue;
        const cv::Point2f& p = forward[i];
        if (p.x < kBorder || p.y < kBorder || p.x >= image.cols - kBorder ||
            p.y >= image.rows - kBorder)
            continue;
        tracked.points.push_back(p);
        tracked.ids.push_back(previous.ids[i]);
        source.push_back(i);
    }
    return tracked;
}

void FeatureTracker::topUp(const cv::Mat& image, Features& features, int max_features) {
    // Where new corners may go: not at the border, not next to an existing feature
    // (Not cv::rectangle with thickness kBorder: a thick line is centred on the edge, so it
    // would mask only half the border, and track() drops the corners it lets through.)
    cv::Mat mask = cv::Mat::zeros(image.size(), CV_8UC1);
    if (image.cols <= 2 * kBorder || image.rows <= 2 * kBorder) return;
    mask(cv::Rect(kBorder, kBorder, image.cols - 2 * kBorder, image.rows - 2 * kBorder)).setTo(255);
    for (const auto& p : features.points) cv::circle(mask, p, kMinSpacing, cv::Scalar(0), -1);

    std::vector<cv::KeyPoint> corners;
    detector_->detect(image, corners, mask);
    std::sort(corners.begin(), corners.end(),
              [](const cv::KeyPoint& a, const cv::KeyPoint& b) { return a.response > b.response; });

    for (const auto& c : corners) {
        if (static_cast<int>(features.size()) >= max_features) break;
        const cv::Point pixel(cvRound(c.pt.x), cvRound(c.pt.y));
        if (mask.at<uchar>(pixel) == 0) continue;  // too close to a corner added just now
        features.points.push_back(c.pt);
        features.ids.push_back(next_id_++);
        cv::circle(mask, pixel, kMinSpacing, cv::Scalar(0), -1);
    }
}

}  // namespace twin_vo
