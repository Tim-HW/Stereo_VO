#include "twin_vo/trajectory_view.hpp"

#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <cmath>
#include <filesystem>
#include <iostream>

namespace twin_vo {

namespace {
const cv::Scalar kGroundTruthColour(0, 170, 0);
const cv::Scalar kEstimateColour(0, 0, 230);
const cv::Scalar kStereoColour(255, 0, 0);
const cv::Scalar kLeftOnlyColour(0, 255, 255);

void text(cv::Mat& img, const std::string& s, cv::Point at, const cv::Scalar& colour,
          double scale = 0.6, int thickness = 2) {
    cv::putText(img, s, at, cv::FONT_HERSHEY_SIMPLEX, scale, colour, thickness, cv::LINE_AA);
}
}  // namespace

TrajectoryView::TrajectoryView(const std::string& background) {
    if (!background.empty()) loadBackground(background);
    if (canvas_.empty()) canvas_ = cv::Mat::zeros(1000, 1000, CV_8UC3);
    trajectory_ = canvas_.clone();
}

void TrajectoryView::loadBackground(const std::string& path) {
    cv::FileStorage fs(path, cv::FileStorage::READ);
    if (!fs.isOpened()) {
        std::cerr << "Trajectory background: cannot open " << path << std::endl;
        return;
    }
    std::filesystem::path image = static_cast<std::string>(fs["image"]);
    if (image.is_relative()) image = std::filesystem::path(path).parent_path() / image;
    const double ppm = fs["pixels_per_meter"];
    const cv::Point2d origin(static_cast<double>(fs["origin_u"]), static_cast<double>(fs["origin_v"]));

    const cv::Mat img = cv::imread(image.string(), cv::IMREAD_COLOR);
    if (img.empty() || ppm <= 0.0) {
        std::cerr << "Trajectory background: cannot load " << image << std::endl;
        return;
    }
    canvas_ = img;
    pixels_per_meter_ = ppm;
    origin_ = origin;
}

// Top-down view: +x to the right, +z (forward) up
cv::Point TrajectoryView::toPixel(const cv::Point3d& p) const {
    return {cvRound(origin_.x + p.x * pixels_per_meter_), cvRound(origin_.y - p.z * pixels_per_meter_)};
}

void TrajectoryView::update(const cv::Mat& left, const FrameResult& result, int frame,
                            const std::optional<cv::Point3d>& ground_truth) {
    // ---- features
    cv::cvtColor(left, features_, cv::COLOR_GRAY2BGR);
    int n_stereo = 0;
    for (size_t i = 0; i < result.features.size(); ++i) {
        const bool stereo = !std::isnan(result.right_u[i]);
        n_stereo += stereo ? 1 : 0;
        cv::circle(features_, result.features[i], 3, stereo ? kStereoColour : kLeftOnlyColour, -1,
                   cv::LINE_AA);
    }
    cv::rectangle(features_, cv::Rect(0, 0, 470, 82), cv::Scalar(0, 0, 0), -1);
    const cv::Scalar green(0, 255, 0);
    text(features_, "Stereo FAST+KLT | Frame: " + std::to_string(frame), {10, 25}, green);
    text(features_,
         "Features: " + std::to_string(result.features.size()) + " | Stereo: " +
             std::to_string(n_stereo) + " | PnP inliers: " + std::to_string(result.pnp_inliers),
         {10, 50}, green);
    text(features_, "Blue: stereo landmark | Yellow: left only", {10, 73}, cv::Scalar(255, 255, 255),
         0.5, 1);

    // ---- trajectory: extend each path by its newest segment
    const gtsam::Point3 t = result.pose.translation();
    estimate_.emplace_back(t.x(), t.y(), t.z());
    if (ground_truth) ground_truth_.push_back(*ground_truth);
    const size_t n_est = estimate_.size(), n_gt = ground_truth_.size();
    if (n_gt >= 2) {
        cv::line(canvas_, toPixel(ground_truth_[n_gt - 2]), toPixel(ground_truth_[n_gt - 1]),
                 kGroundTruthColour, 2, cv::LINE_AA);
    }
    if (n_est >= 2) {
        cv::line(canvas_, toPixel(estimate_[n_est - 2]), toPixel(estimate_[n_est - 1]),
                 kEstimateColour, 2, cv::LINE_AA);
    }

    // Current positions and legend go on a copy, so they don't accumulate
    trajectory_ = canvas_.clone();
    if (n_gt >= 1) cv::circle(trajectory_, toPixel(ground_truth_.back()), 5, kGroundTruthColour, -1, cv::LINE_AA);
    cv::circle(trajectory_, toPixel(estimate_.back()), 5, kEstimateColour, -1, cv::LINE_AA);
    cv::rectangle(trajectory_, cv::Rect(0, 0, 220, 88), cv::Scalar(255, 255, 255), -1);
    text(trajectory_, n_gt > 0 ? "Ground truth" : "Ground truth (n/a)", {10, 25}, kGroundTruthColour);
    text(trajectory_, "Twin VO", {10, 50}, kEstimateColour);
    text(trajectory_, "Frame: " + std::to_string(frame), {10, 75}, cv::Scalar(40, 40, 40));
}

void TrajectoryView::show() const {
    cv::imshow("Features", features_);
    cv::imshow("Trajectory", trajectory_);
    cv::waitKey(1);
}

}  // namespace twin_vo
