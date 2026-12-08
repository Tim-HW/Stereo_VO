#include "twin_vo/motion/pnp_motion.hpp"

#include <opencv2/calib3d.hpp>

namespace twin_vo {

namespace {
constexpr int kRansacIterations = 100;
constexpr double kReprojectionError = 2.0;  // px, when bundle adjustment follows
constexpr double kConfidence = 0.999;
}  // namespace

PnpMotion::PnpMotion(const StereoConfig& config)
    : camera_matrix_(config.cameraMatrix()),
      min_inliers_(config.pnp_min_inliers),
      ransac_px_(config.bundle_adjustment ? kReprojectionError : config.pnp_only_ransac_px) {}

std::optional<MotionEstimate> PnpMotion::estimate(const std::vector<cv::Point3f>& prev_points_cam,
                                                  const std::vector<cv::Point2f>& curr_pixels) const {
    if (static_cast<int>(prev_points_cam.size()) < min_inliers_) return std::nullopt;

    MotionEstimate result;
    cv::Mat rvec, tvec;
    const bool ok = cv::solvePnPRansac(prev_points_cam, curr_pixels, camera_matrix_, cv::noArray(),
                                       rvec, tvec, false, kRansacIterations, ransac_px_,
                                       kConfidence, result.inliers, cv::SOLVEPNP_ITERATIVE);
    if (!ok || static_cast<int>(result.inliers.size()) < min_inliers_) return std::nullopt;

    // Refine on the inliers
    std::vector<cv::Point3f> obj;
    std::vector<cv::Point2f> img;
    obj.reserve(result.inliers.size());
    img.reserve(result.inliers.size());
    for (int i : result.inliers) {
        obj.push_back(prev_points_cam[i]);
        img.push_back(curr_pixels[i]);
    }
    cv::solvePnPRefineLM(obj, img, camera_matrix_, cv::noArray(), rvec, tvec);

    // PnP gives T_curr_prev, which maps previous-camera points into the current camera.
    // The camera's motion is its inverse.
    cv::Mat R;
    cv::Rodrigues(rvec, R);
    gtsam::Matrix3 Rg;
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) Rg(r, c) = R.at<double>(r, c);
    const gtsam::Pose3 T_curr_prev(
        gtsam::Rot3(Rg), gtsam::Point3(tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2)));
    result.T_prev_curr = T_curr_prev.inverse();
    return result;
}

}  // namespace twin_vo
