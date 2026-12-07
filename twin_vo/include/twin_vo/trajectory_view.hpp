#pragma once

#include "twin_vo/stereo_odometry.hpp"

#include <opencv2/core.hpp>

#include <optional>
#include <string>
#include <vector>

namespace twin_vo {

// Two images for watching the VO run:
//   features:   the left image with tracked features (blue: stereo depth, yellow: left only)
//   trajectory: top-down view (x right, z up), estimate in red, ground truth in green,
//               optionally on a map (see python/build_osm_background.py)
class TrajectoryView {
public:
    // background: YAML with image, pixels_per_meter, origin_u, origin_v; empty = black canvas
    explicit TrajectoryView(const std::string& background = "");

    // Draw one frame. ground_truth is the true camera position, if known.
    void update(const cv::Mat& left, const FrameResult& result, int frame,
                const std::optional<cv::Point3d>& ground_truth = std::nullopt);

    // Show both images in OpenCV windows ("Features", "Trajectory").
    void show() const;

    const cv::Mat& featuresImage() const { return features_; }
    const cv::Mat& trajectoryImage() const { return trajectory_; }

private:
    void loadBackground(const std::string& path);
    cv::Point toPixel(const cv::Point3d& p) const;

    cv::Mat canvas_;        // background with the paths drawn so far
    cv::Mat features_;
    cv::Mat trajectory_;    // canvas_ plus the legend and current positions
    double pixels_per_meter_ = 1.0;
    cv::Point2d origin_{500.0, 750.0};  // pixel of position (x = 0, z = 0)
    std::vector<cv::Point3d> estimate_, ground_truth_;
};

}  // namespace twin_vo
