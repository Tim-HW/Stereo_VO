#pragma once

#include <opencv2/core.hpp>

#include <string>

namespace twin_vo {

// Camera and tuning parameters, read from a YAML file such as config/kitti.yaml.
// Images must be rectified, with the same intrinsics for both cameras.
struct StereoConfig {
    // Left camera intrinsics, in pixels
    double fx = 0.0, fy = 0.0, cx = 0.0, cy = 0.0;
    double baseline = 0.0;        // metres between the two cameras
    double max_depth = 80.0;      // metres; farther stereo points are not used

    int features_min = 300;       // re-detect when fewer features are tracked
    int features_max = 700;
    int smoother_lag_frames = 10; // bundle adjustment window
    int pnp_min_inliers = 30;
    int max_stereo_factors = 150; // stereo observations added per frame
    double landmark_gate_px = 5.0; // retire a landmark whose estimate projects farther than
                                   // this from a new sighting (pixels, on uL, uR, v together)
    double covariance_scale = 1.0; // multiplies the reported pose covariance: bundle adjustment
                                   // alone is overconfident, see config/kitti.yaml
    bool bundle_adjustment = true; // false: PnP motion only (dead reckoning)
    double pnp_only_ransac_px = 2.0; // PnP's RANSAC inlier threshold when bundle_adjustment is
                                     // off (pixels). With it on, PnP always uses 2 px.

    // Optional map drawn behind the trajectory (absolute path, or empty)
    std::string trajectory_background;
    // The KITTI sequence that map was built for, e.g. "00" (empty: any)
    std::string trajectory_background_sequence;

    // Throws std::runtime_error if the file cannot be read, is incomplete, or holds a value
    // out of range.
    static StereoConfig load(const std::string& path);

    // Replace fx, fy, cx, cy and the baseline with a KITTI odometry calib.txt's: its P0 and P1
    // lines, the rectified projection matrices of the left and right grey cameras. KITTI's
    // sequences come from three recording days with different cameras: 00-02 (config/kitti.yaml),
    // 03, and 04-21. Throws std::runtime_error if the file has no usable P0/P1.
    void applyKittiCalib(const std::string& calib_txt);

    // Drop the map if it was built for another KITTI sequence than the one in this folder
    // (.../sequences/05), whose path would be drawn over the wrong streets.
    void matchBackgroundTo(const std::string& sequence_dir);

    // 3x3 camera matrix (CV_64F)
    cv::Mat cameraMatrix() const;
};

}  // namespace twin_vo
