#pragma once
// A window of consecutive KITTI frames, tracked with twin_vo's front-end: every stereo
// observation, plus a first guess of each pose from PnP. Used by labs 8 and 10.

#include "twin_vo/frontend/feature_tracker.hpp"
#include "twin_vo/frontend/stereo_matcher.hpp"
#include "twin_vo/motion/pnp_motion.hpp"
#include "twin_vo/stereo_config.hpp"

#include <gtsam/geometry/Pose3.h>

#include <opencv2/imgcodecs.hpp>

#include <cstdio>
#include <string>
#include <vector>

struct Observation {
    int frame;          // 0 .. number of frames - 1
    int track;          // feature track id: the same 3D point in every frame
    double uL, uR, v;   // pixels: left column, right column, row
};

struct Window {
    std::vector<gtsam::Pose3> initial_poses;  // from PnP; initial_poses[0] is the identity
    std::vector<Observation> observations;
};

namespace lab {

inline cv::Mat loadKittiImage(const std::string& seq, const char* cam, int i) {
    char name[32];
    std::snprintf(name, sizeof(name), "%06d.png", i);
    return cv::imread(seq + "/" + cam + "/" + name, cv::IMREAD_GRAYSCALE);
}

// Track features over frames start .. start + n - 1 with twin_vo's front-end
inline Window collectWindow(const twin_vo::StereoConfig& camera, const std::string& seq, int start, int n) {
    twin_vo::FeatureTracker tracker;
    twin_vo::StereoMatcher matcher(camera);
    twin_vo::PnpMotion pnp(camera);
    Window w;
    twin_vo::Features prev;
    twin_vo::StereoMatches prev_stereo;
    cv::Mat prev_left;
    gtsam::Pose3 pose;
    for (int j = 0; j < n; ++j) {
        const cv::Mat left = loadKittiImage(seq, "image_0", start + j);
        const cv::Mat right = loadKittiImage(seq, "image_1", start + j);
        twin_vo::Features f;
        if (j > 0) {
            std::vector<size_t> source;
            f = tracker.track(prev_left, left, prev, source);
            std::vector<cv::Point3f> obj;
            std::vector<cv::Point2f> img;
            for (size_t i = 0; i < f.size(); ++i)
                if (prev_stereo.hasDepth(source[i])) {
                    obj.push_back(prev_stereo.points_cam[source[i]]);
                    img.push_back(f.points[i]);
                }
            if (const auto m = pnp.estimate(obj, img)) pose = pose.compose(m->T_prev_curr);
        }
        if (static_cast<int>(f.size()) < camera.features_min) tracker.topUp(left, f, camera.features_max);
        const auto stereo = matcher.match(left, right, f.points);
        for (size_t i = 0; i < f.size(); ++i)
            if (stereo.hasDepth(i))
                w.observations.push_back({j, f.ids[i], f.points[i].x, stereo.right_u[i], f.points[i].y});
        w.initial_poses.push_back(pose);
        prev = std::move(f);
        prev_stereo = stereo;
        prev_left = left;
    }
    return w;
}

}  // namespace lab
