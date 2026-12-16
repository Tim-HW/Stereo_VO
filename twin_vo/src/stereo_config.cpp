#include "twin_vo/stereo_config.hpp"

#include <filesystem>
#include <stdexcept>

namespace twin_vo {

StereoConfig StereoConfig::load(const std::string& path) {
    cv::FileStorage fs(path, cv::FileStorage::READ);
    if (!fs.isOpened()) throw std::runtime_error("cannot read camera config " + path);

    auto number = [&fs](const char* key, double fallback) {
        const cv::FileNode n = fs[key];
        return n.empty() ? fallback : static_cast<double>(n);
    };

    StereoConfig c;
    const cv::FileNode K = fs["projection_parameters"];
    c.fx = K["fx"];
    c.fy = K["fy"];
    c.cx = K["cx"];
    c.cy = K["cy"];
    c.baseline = number("stereo_baseline", 0.0);
    c.max_depth = number("stereo_max_depth", c.max_depth);
    c.features_min = static_cast<int>(number("features_min", c.features_min));
    c.features_max = static_cast<int>(number("features_max", c.features_max));
    c.smoother_lag_frames = static_cast<int>(number("smoother_lag_frames", c.smoother_lag_frames));
    c.pnp_min_inliers = static_cast<int>(number("pnp_min_inliers", c.pnp_min_inliers));
    c.max_stereo_factors = static_cast<int>(number("max_stereo_factors", c.max_stereo_factors));
    c.landmark_gate_px = number("landmark_gate_px", c.landmark_gate_px);
    c.covariance_scale = number("covariance_scale", c.covariance_scale);
    c.bundle_adjustment = number("bundle_adjustment", 1.0) != 0.0;
    c.pnp_only_ransac_px = number("pnp_only_ransac_px", c.pnp_only_ransac_px);

    // The background path is relative to the config file
    const std::string background = fs["trajectory_background"].empty()
                                       ? std::string()
                                       : static_cast<std::string>(fs["trajectory_background"]);
    if (!background.empty()) {
        const std::filesystem::path p(background);
        c.trajectory_background =
            p.is_absolute() ? background : (std::filesystem::path(path).parent_path() / p).string();
    }

    auto require = [&path](bool ok, const char* what) {
        if (!ok) throw std::runtime_error(path + ": " + what);
    };
    require(c.fx > 0.0 && c.fy > 0.0 && c.cx > 0.0 && c.cy > 0.0,
            "projection_parameters needs fx, fy, cx and cy, all > 0");
    require(c.baseline > 0.0, "stereo_baseline must be > 0");
    require(c.max_depth > 0.0, "stereo_max_depth must be > 0");
    require(c.features_max > 0 && c.features_min >= 0 && c.features_min <= c.features_max,
            "need 0 <= features_min <= features_max, and features_max > 0");
    require(c.smoother_lag_frames >= 1, "smoother_lag_frames must be >= 1");
    require(c.pnp_min_inliers >= 4, "pnp_min_inliers must be >= 4 (PnP needs 4 points)");
    require(c.max_stereo_factors >= 1, "max_stereo_factors must be >= 1");
    require(c.landmark_gate_px > 0.0, "landmark_gate_px must be > 0");
    require(c.covariance_scale > 0.0, "covariance_scale must be > 0");
    require(c.pnp_only_ransac_px > 0.0, "pnp_only_ransac_px must be > 0");
    return c;
}

cv::Mat StereoConfig::cameraMatrix() const {
    return (cv::Mat_<double>(3, 3) << fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0);
}

}  // namespace twin_vo
