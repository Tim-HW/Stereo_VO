// Lab 9 harness: do not edit. Edit exercise.cpp, rebuild, and run:
//   ros2 run twin_vo_labs lab09_ros_camera
//
// Part 1 reads KITTI's stereo calibration as ROS writes it, one camera_info YAML file per camera,
// and turns it into twin_vo's settings. Part 2 turns KITTI ground truth into a REP 103 body
// trajectory and checks that it behaves like a car.

#include "exercise.hpp"
#include "kitti_poses.hpp"
#include "lab.hpp"

#include <opencv2/core/persistence.hpp>

#include <algorithm>
#include <cmath>
#include <exception>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace {
// Load a camera_info YAML file, as camera_calibration writes it, into the ROS message. OpenCV
// 4.6 only reads YAML that starts with "%YAML:1.0", which ROS's files do not, so add it.
sensor_msgs::msg::CameraInfo loadCameraInfo(const std::string& path) {
    std::ifstream file(path);
    if (!file) throw std::runtime_error("cannot open " + path);
    std::stringstream text;
    text << "%YAML:1.0\n" << file.rdbuf();
    cv::FileStorage fs(text.str(), cv::FileStorage::READ | cv::FileStorage::MEMORY);
    auto read = [&](const char* key, auto& out) {
        std::vector<double> v;
        fs[key]["data"] >> v;
        if (v.size() != out.size()) throw std::runtime_error(std::string("bad ") + key + " in " + path);
        std::copy(v.begin(), v.end(), out.begin());
    };
    sensor_msgs::msg::CameraInfo info;
    info.width = static_cast<int>(fs["image_width"]);
    info.height = static_cast<int>(fs["image_height"]);
    info.distortion_model = static_cast<std::string>(fs["distortion_model"]);
    info.d.resize(5);
    read("camera_matrix", info.k);
    read("distortion_coefficients", info.d);
    read("rectification_matrix", info.r);
    read("projection_matrix", info.p);
    return info;
}

// true if configFromCameraInfo(left, right) throws
bool rejects(const sensor_msgs::msg::CameraInfo& left, const sensor_msgs::msg::CameraInfo& right) {
    try {
        configFromCameraInfo(left, right);
    } catch (const std::exception&) {
        return true;
    }
    return false;
}
}  // namespace

int main() {
    char buf[220];

    // ------------------------------------------------------------------ part 1
    lab::section("Part 1: a ROS stereo calibration");
    const std::string dir = std::string(TWIN_VO_REPO) + "/course/labs/lab09_ros_camera/calibration/";
    sensor_msgs::msg::CameraInfo left, right;
    try {
        left = loadCameraInfo(dir + "kitti_left.yaml");
        right = loadCameraInfo(dir + "kitti_right.yaml");
    } catch (const std::exception& e) {
        lab::check(false, "the harness loads the calibration files", e.what());
        return lab::finish();
    }
    std::printf("  Loaded kitti_left.yaml and kitti_right.yaml: %u x %u images, %s distortion.\n", left.width,
                left.height, left.distortion_model.c_str());
    std::printf("  The raw image's k: fx %.3f, cx %.3f, cy %.3f\n", left.k[0], left.k[2], left.k[5]);

    twin_vo::StereoConfig cam;
    try {
        cam = configFromCameraInfo(left, right);
    } catch (const std::exception& e) {
        lab::check(false, "KITTI's calibration is accepted", e.what());
        return lab::finish();
    }
    const auto yaml = twin_vo::StereoConfig::load(lab::twinVoConfig());
    std::snprintf(buf, sizeof(buf), "fx %.3f, cx %.3f, cy %.3f, baseline %.4f m%s", cam.fx, cam.cx, cam.cy,
                  cam.baseline, cam.fx == left.k[0] ? " (that fx is k's: twin_vo needs p's)" : "");
    lab::check(std::abs(cam.fx - yaml.fx) < 1e-6 && std::abs(cam.fy - yaml.fy) < 1e-6 &&
                   std::abs(cam.cx - yaml.cx) < 1e-6 && std::abs(cam.cy - yaml.cy) < 1e-6 &&
                   std::abs(cam.baseline - yaml.baseline) < 1e-6,
               "the rectified camera matches config/kitti.yaml", buf);
    lab::check(rejects(right, left), "left and right swapped are rejected", "the right camera's Tx must be < 0");
    lab::check(rejects(sensor_msgs::msg::CameraInfo(), right), "an uncalibrated camera is rejected",
               "k[0] == 0");
    std::printf("  A 12 cm rig with fx = 450 px: 0.5 px of disparity error costs %.1f m at 10 m (KITTI: %.2f m).\n",
                10.0 * 10.0 / (450 * 0.12) * 0.5, 10.0 * 10.0 / (yaml.fx * yaml.baseline) * 0.5);

    // ------------------------------------------------------------------ part 2
    lab::section("Part 2: optical frame -> REP 103 body frame");
    const gtsam::Rot3 R = bodyFromOptical();
    const bool axes = (R * gtsam::Point3(0, 0, 1) - gtsam::Point3(1, 0, 0)).norm() < 1e-9 &&
                      (R * gtsam::Point3(1, 0, 0) - gtsam::Point3(0, -1, 0)).norm() < 1e-9 &&
                      (R * gtsam::Point3(0, 1, 0) - gtsam::Point3(0, 0, -1)).norm() < 1e-9;
    lab::check(axes, "optical forward is body x, optical right is body -y, optical down is body -z");
    if (lab::failures() > 0) return lab::finish();

    const auto gt = lab::loadKittiPoses(lab::kittiPoses("00"), 1001);
    // KITTI's camera is about 1.65 m above the ground; put it 1.2 m ahead of the body origin
    const gtsam::Pose3 T_body_cam(R, gtsam::Point3(1.2, 0.0, 1.65));
    int forward = 0, moving = 0;
    double max_height = 0, driven = 0;
    gtsam::Pose3 prev = toBodyFrame(gt[0], T_body_cam);
    lab::check(prev.equals(gtsam::Pose3(), 1e-9), "the body starts at the odom origin");
    for (size_t i = 1; i < gt.size(); ++i) {
        const gtsam::Pose3 body = toBodyFrame(gt[i], T_body_cam);
        const gtsam::Point3 step = prev.between(body).translation();
        if (step.norm() > 0.1) {
            ++moving;
            forward += step.x() > 0.9 * step.norm();
        }
        max_height = std::max(max_height, std::abs(body.z()));
        driven += step.norm();
        prev = body;
    }
    std::snprintf(buf, sizeof(buf), "%d of %d steps along body +x", forward, moving);
    lab::check(moving > 0 && forward > 0.95 * moving, "the car drives forward along its own x axis", buf);
    std::snprintf(buf, sizeof(buf), "largest |z| %.1f m over %.0f m driven (the road climbs gently)", max_height,
                  driven);
    lab::record("lab09.max_height_m", max_height);
    lab::record("lab09.driven_m", driven);
    lab::check(max_height < 0.03 * driven, "z is up: the height changes little compared with the distance", buf);
    const gtsam::Pose3 end = toBodyFrame(gt[1000], T_body_cam);
    lab::record("lab09.end_x_m", end.x());
    lab::record("lab09.end_y_m", end.y());
    lab::record("lab09.end_yaw_deg", end.rotation().yaw() * 180 / M_PI);
    std::printf("  After 1000 frames: x %.1f m, y %.1f m, yaw %.1f deg (REP 103: counter-clockwise positive)\n",
                end.x(), end.y(), end.rotation().yaw() * 180 / M_PI);
    return lab::finish();
}
