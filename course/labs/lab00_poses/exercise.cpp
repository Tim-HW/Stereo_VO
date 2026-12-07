#include "exercise.hpp"

gtsam::Pose3 relativeMotion(const gtsam::Pose3& T_w_prev, const gtsam::Pose3& T_w_curr) {
    // TODO: return T_prev_curr. Hint: write the subscripts out so that they cancel.
    (void)T_w_prev;
    (void)T_w_curr;
    return gtsam::Pose3();
}

gtsam::Pose3 chain(const gtsam::Pose3& T_w_prev, const gtsam::Pose3& T_prev_curr) {
    // TODO: return T_w_curr.
    (void)T_w_prev;
    (void)T_prev_curr;
    return gtsam::Pose3();
}
