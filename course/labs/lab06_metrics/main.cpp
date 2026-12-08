// Lab 6 harness: do not edit. Edit exercise.cpp, rebuild, and run:
//   ros2 run twin_vo_labs lab06_metrics
//
// Part 1 feeds your metrics trajectories with known errors. Part 2 measures twin_vo itself,
// with and without bundle adjustment, on the first 1200 frames of KITTI 00 (about a minute).

#include "exercise.hpp"
#include "kitti_poses.hpp"
#include "lab.hpp"

#include "twin_vo/stereo_odometry.hpp"

#include <opencv2/imgcodecs.hpp>

#include <cmath>

namespace {
using Trajectory = std::vector<gtsam::Pose3>;

bool near(double a, double b, double tol) { return std::abs(a - b) <= tol; }

Trajectory runTwinVo(size_t n, bool bundle_adjustment) {
    twin_vo::StereoConfig config = twin_vo::StereoConfig::load(lab::twinVoConfig());
    config.bundle_adjustment = bundle_adjustment;
    twin_vo::StereoOdometry vo(config);
    const std::string seq = lab::kittiSequence("00");
    Trajectory out;
    for (size_t i = 0; i < n; ++i) {
        char name[32];
        std::snprintf(name, sizeof(name), "%06zu.png", i);
        out.push_back(vo.process(cv::imread(seq + "/image_0/" + name, cv::IMREAD_GRAYSCALE),
                                 cv::imread(seq + "/image_1/" + name, cv::IMREAD_GRAYSCALE))
                          .pose);
    }
    return out;
}
}  // namespace

int main() {
    char buf[200];

    // ------------------------------------------------------------------ part 1
    lab::section("Part 1: synthetic trajectories, 1000 frames of 1 m straight ahead");
    Trajectory gt;
    for (int i = 0; i < 1000; ++i) gt.emplace_back(gtsam::Rot3(), gtsam::Point3(0, 0, i));

    lab::check(near(ateRmse(gt, gt), 0, 1e-9) && near(rpeRmse(gt, gt, 1), 0, 1e-9) && near(kittiDrift(gt, gt, 100), 0, 1e-9),
               "a perfect estimate scores zero everywhere");

    Trajectory offset = gt;  // the whole estimate shifted 5 m sideways
    for (auto& p : offset) p = gtsam::Pose3(p.rotation(), p.translation() + gtsam::Point3(5, 0, 0));
    std::snprintf(buf, sizeof(buf), "ATE %.2f m, RPE %.2f m", ateRmse(gt, offset), rpeRmse(gt, offset, 10));
    lab::check(near(ateRmse(gt, offset), 5, 1e-6) && near(rpeRmse(gt, offset, 10), 0, 1e-6),
               "a constant offset is all ATE, no RPE", buf);

    Trajectory glitch = gt;  // one bad frame: everything after 500 is 3 m sideways
    for (int i = 500; i < 1000; ++i) glitch[i] = offset[i] * gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(-2, 0, 0));
    const double ate_g = ateRmse(gt, glitch), rpe_g = rpeRmse(gt, glitch, 1);
    std::snprintf(buf, sizeof(buf), "ATE %.2f m, RPE(1 frame) %.3f m", ate_g, rpe_g);
    lab::check(near(ate_g, 3 * std::sqrt(0.5), 1e-3) && near(rpe_g, 3 / std::sqrt(999.0), 1e-3),
               "one glitch: large ATE, tiny RPE", buf);

    Trajectory scaled = gt;  // every step 1 % too long
    for (int i = 0; i < 1000; ++i) scaled[i] = gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0, 0, 1.01 * i));
    std::snprintf(buf, sizeof(buf), "%.3f %% over 100 m, %.3f %% over 400 m", kittiDrift(gt, scaled, 100),
                  kittiDrift(gt, scaled, 400));
    lab::check(near(kittiDrift(gt, scaled, 100), 1.0, 1e-3) && near(kittiDrift(gt, scaled, 400), 1.0, 1e-3),
               "a 1 % scale error is 1 % KITTI drift", buf);
    lab::check(kittiDrift(gt, scaled, 2000) < 0, "segments longer than the path give a negative result");

    Trajectory heading = gt;  // a constant 0.02 deg turn per frame that the truth does not make
    gtsam::Pose3 T;
    for (int i = 0; i < 1000; ++i) {
        heading[i] = T;
        T = T * gtsam::Pose3(gtsam::Rot3::Ry(0.02 * M_PI / 180), gtsam::Point3(0, 0, 1));
    }
    std::snprintf(buf, sizeof(buf), "RPE %.3f m over 10 frames, %.3f m over 100", rpeRmse(gt, heading, 10),
                  rpeRmse(gt, heading, 100));
    lab::check(rpeRmse(gt, heading, 10) > 0 && rpeRmse(gt, heading, 100) > 50 * rpeRmse(gt, heading, 10),
               "with a heading error, RPE grows faster than the interval", buf);
    if (lab::failures() > 0) return lab::finish();

    // ------------------------------------------------------------------ part 2
    lab::section("Part 2: twin_vo on KITTI 00, frames 0-1199, with and without bundle adjustment");
    const size_t n = 1200;
    const Trajectory truth = lab::loadKittiPoses(lab::kittiPoses("00"), n);
    if (truth.size() < n) {
        std::printf("Cannot read KITTI ground truth\n");
        return 2;
    }
    std::printf("  running twin_vo twice...\n");
    const Trajectory pnp = runTwinVo(n, false), ba = runTwinVo(n, true);

    auto drift = [&](const Trajectory& est) {  // KITTI-style: average over 100 .. 800 m
        double sum = 0;
        int k = 0;
        for (double len = 100; len <= 800; len += 100) {
            const double d = kittiDrift(truth, est, len);
            if (d >= 0) { sum += d; ++k; }
        }
        return k ? sum / k : -1.0;
    };
    // PnP only is twin_vo with --no-ba; PnP + BA adds the sliding-window bundle adjustment
    std::printf("\n  %-10s %9s %12s %14s %12s\n", "", "ATE", "RPE 1 frame", "RPE 50 frames", "KITTI drift");
    for (const auto& [name, est] : {std::pair<const char*, const Trajectory&>{"PnP only", pnp}, {"PnP + BA", ba}}) {
        std::printf("  %-10s %7.2f m %10.3f m %12.3f m %10.2f %%\n", name, ateRmse(truth, est), rpeRmse(truth, est, 1),
                    rpeRmse(truth, est, 50), drift(est));
    }
    for (const auto& [run, est] : {std::pair<const char*, const Trajectory&>{"pnp", pnp}, {"ba", ba}}) {
        const std::string key = std::string("lab06.") + run;
        lab::record(key + ".ate_m", ateRmse(truth, est));
        lab::record(key + ".rpe1_m", rpeRmse(truth, est, 1));
        lab::record(key + ".rpe50_m", rpeRmse(truth, est, 50));
        lab::record(key + ".drift_pct", drift(est));
        for (int h : {1, 10, 50, 200, 800})
            lab::record(std::string("lab06.horizon.") + run + "." + std::to_string(h), rpeRmse(truth, est, h));
    }
    lab::check(drift(ba) < drift(pnp), "bundle adjustment lowers the drift");

    // The same two runs, RPE over longer and longer intervals
    const int horizons[] = {1, 10, 50, 200, 800};
    std::printf("\n  %-10s", "RPE over");
    for (int h : horizons) std::printf(" %9d", h);
    std::printf(" frames\n  %-10s", "PnP only");
    for (int h : horizons) std::printf(" %7.3f m", rpeRmse(truth, pnp, h));
    std::printf("\n  %-10s", "PnP + BA");
    for (int h : horizons) std::printf(" %7.3f m", rpeRmse(truth, ba, h));
    std::printf("\n  %-10s", "BA / PnP");
    for (int h : horizons) std::printf(" %9.2f", rpeRmse(truth, ba, h) / rpeRmse(truth, pnp, h));
    std::printf("\n\n  Bundle adjustment cuts the drift by %.0f %%, yet over one frame it changes\n"
                "  nothing: where does its gain come from? Module 8 answers it.\n",
                100 * (1 - drift(ba) / drift(pnp)));
    return lab::finish();
}
