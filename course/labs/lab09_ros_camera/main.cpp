// Lab 9 harness: do not edit. Edit exercise.cpp, rebuild, and run:
//   ros2 run twin_vo_labs lab09_ros_camera
//
// Part 1 reads KITTI's calibration and a second, made-up camera. Part 2 turns KITTI ground
// truth into a REP 103 body trajectory and checks that it behaves like a car.

#include "exercise.hpp"
#include "kitti_poses.hpp"
#include "lab.hpp"

#include <cmath>
#include <fstream>

int main() {
    char buf[220];

    // ------------------------------------------------------------------ part 1
    lab::section("Part 1: calibration files");
    const auto kitti = configFromKittiCalib(lab::kittiSequence("00") + "/calib.txt");
    const auto yaml = twin_vo::StereoConfig::load(lab::twinVoConfig());
    std::snprintf(buf, sizeof(buf), "fx %.3f, cx %.3f, cy %.3f, baseline %.6f m", kitti.fx, kitti.cx, kitti.cy,
                  kitti.baseline);
    lab::check(std::abs(kitti.fx - yaml.fx) < 1e-6 && std::abs(kitti.cx - yaml.cx) < 1e-6 &&
                   std::abs(kitti.cy - yaml.cy) < 1e-6 && std::abs(kitti.baseline - yaml.baseline) < 1e-6,
               "KITTI 00 matches config/kitti.yaml", buf);

    const std::string other = "lab09_other_camera.txt";  // a small 12 cm stereo camera
    {
        std::ofstream f(other);
        f << "P0: 4.5e+02 0 3.2e+02 0 0 4.5e+02 2.4e+02 0 0 0 1 0\n"
             "P1: 4.5e+02 0 3.2e+02 -5.4e+01 0 4.5e+02 2.4e+02 0 0 0 1 0\n";
    }
    const auto small = configFromKittiCalib(other);
    std::snprintf(buf, sizeof(buf), "fx %.1f, baseline %.3f m", small.fx, small.baseline);
    lab::check(std::abs(small.fx - 450) < 1e-9 && std::abs(small.baseline - 0.12) < 1e-9,
               "another camera's file", buf);
    std::printf("  With b = 0.12 m and fx = 450 px, 0.5 px of disparity error costs %.1f m at 10 m (KITTI: %.2f m).\n",
                10.0 * 10.0 / (small.fx * small.baseline) * 0.5, 10.0 * 10.0 / (kitti.fx * kitti.baseline) * 0.5);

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
