#pragma once

#include <opencv2/core.hpp>
#include <opencv2/features2d.hpp>

#include <vector>

namespace twin_vo {

// Features in one image. Each has a track id that stays the same while it is tracked.
struct Features {
    std::vector<cv::Point2f> points;
    std::vector<int> ids;

    size_t size() const { return points.size(); }
    // Keep only the features where keep[i] is true, in order
    void filter(const std::vector<bool>& keep);
};

// Lesson 1: follow corners from one image to the next.
//
//   track():   Lucas-Kanade optical flow (KLT) from the previous image to the current one,
//              then back again. A feature whose round trip does not land within 1 px of where
//              it started is dropped, as are features near the border.
//   topUp():   when too few features remain, add FAST corners, strongest first, at least
//              10 px from existing ones.
class FeatureTracker {
public:
    FeatureTracker();

    // Track `previous` features from prev_image into image. source[i] is the index in
    // `previous` of returned feature i.
    Features track(const cv::Mat& prev_image, const cv::Mat& image, const Features& previous,
                   std::vector<size_t>& source) const;

    // Add new corners with fresh ids until `features` holds max_features.
    void topUp(const cv::Mat& image, Features& features, int max_features);

private:
    cv::Ptr<cv::FastFeatureDetector> detector_;
    cv::TermCriteria klt_criteria_;
    int next_id_ = 0;
};

}  // namespace twin_vo
