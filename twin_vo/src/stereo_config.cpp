#include "twin_vo/stereo_config.hpp"

#include <array>
#include <filesystem>
#include <fstream>
#include <sstream>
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

    if (!fs["trajectory_background_sequence"].empty())
        c.trajectory_background_sequence =
            static_cast<std::string>(fs["trajectory_background_sequence"]);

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
    // Not supported, so refuse it rather than ignore it: the results would be quietly wrong
    const cv::FileNode distortion = fs["distortion_parameters"];
    for (const char* key : {"k1", "k2", "k3", "p1", "p2"}) {
        if (distortion.empty() || distortion[key].empty()) continue;
        require(static_cast<double>(distortion[key]) == 0.0,
                "distortion_parameters must be 0: twin_vo needs rectified images");
    }
    return c;
}

void StereoConfig::applyKittiCalib(const std::string& calib_txt) {
    std::ifstream file(calib_txt);
    if (!file) throw std::runtime_error("cannot read " + calib_txt);
    std::array<double, 12> P0{}, P1{};
    bool has0 = false, has1 = false;
    std::string line;
    while (std::getline(file, line)) {
        const bool is0 = line.rfind("P0:", 0) == 0, is1 = line.rfind("P1:", 0) == 0;
        if (!is0 && !is1) continue;
        std::istringstream values(line.substr(3));
        auto& P = is0 ? P0 : P1;
        bool ok = true;
        for (double& v : P) ok = ok && static_cast<bool>(values >> v);
        (is0 ? has0 : has1) = ok;
    }
    // P0 = [fx 0 cx 0; 0 fy cy 0; 0 0 1 0], P1 the same with -fx * baseline in its first row
    if (!has0 || !has1 || P0[0] <= 0.0 || P0[5] <= 0.0 || P1[0] <= 0.0 || P1[3] >= 0.0)
        throw std::runtime_error(calib_txt + ": needs P0 and P1 lines of 12 numbers, with P1[0,3] < 0");
    fx = P0[0];
    cx = P0[2];
    fy = P0[5];
    cy = P0[6];
    baseline = -P1[3] / P1[0];
}

void StereoConfig::matchBackgroundTo(const std::string& sequence_dir) {
    if (trajectory_background_sequence.empty()) return;
    std::filesystem::path dir = std::filesystem::path(sequence_dir).lexically_normal();
    if (dir.filename().empty()) dir = dir.parent_path();  // trailing slash
    if (dir.filename().string() != trajectory_background_sequence) trajectory_background.clear();
}

cv::Mat StereoConfig::cameraMatrix() const {
    return (cv::Mat_<double>(3, 3) << fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0);
}

}  // namespace twin_vo
