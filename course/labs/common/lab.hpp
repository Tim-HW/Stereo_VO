#pragma once
// Small helpers shared by the labs: checks that print PASS / FAIL, and dataset paths.

#include <cstdio>
#include <cstdlib>
#include <string>

namespace lab {

inline int& failures() {
    static int n = 0;
    return n;
}

// Print one check result. Returns ok so a lab can stop early.
inline bool check(bool ok, const std::string& what, const std::string& detail = "") {
    std::printf("  [%s] %s%s%s\n", ok ? "PASS" : "FAIL", what.c_str(), detail.empty() ? "" : ": ",
                detail.c_str());
    if (!ok) ++failures();
    return ok;
}

inline void section(const std::string& title) { std::printf("\n%s\n", title.c_str()); }

// Summary line and exit code: 0 when every check passed
inline int finish() {
    if (failures() == 0) {
        std::printf("\nAll checks passed.\n");
        return 0;
    }
    std::printf("\n%d check(s) failed. Edit exercise.cpp, rebuild, run again.\n", failures());
    return 1;
}

// KITTI folder: $KITTI_DIR, or doc/data/KITTI in the repository
inline std::string kittiDir() {
    if (const char* env = std::getenv("KITTI_DIR")) return env;
    return std::string(TWIN_VO_REPO) + "/doc/data/KITTI";
}

inline std::string kittiPoses(const std::string& seq) {
    return kittiDir() + "/data_odometry_poses/dataset/poses/" + seq + ".txt";
}

inline std::string kittiSequence(const std::string& seq) {
    return kittiDir() + "/data_odometry_gray/dataset/sequences/" + seq;
}

inline std::string twinVoConfig() { return std::string(TWIN_VO_REPO) + "/twin_vo/config/kitti.yaml"; }

}  // namespace lab
