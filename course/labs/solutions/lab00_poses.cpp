#include "exercise.hpp"

gtsam::Pose3 relativeMotion(const gtsam::Pose3& T_w_prev, const gtsam::Pose3& T_w_curr) {
    // T_prev_curr = T_prev_w * T_w_curr: the inner "w" subscripts cancel
    return T_w_prev.inverse().compose(T_w_curr);
}

gtsam::Pose3 chain(const gtsam::Pose3& T_w_prev, const gtsam::Pose3& T_prev_curr) {
    // T_w_curr = T_w_prev * T_prev_curr: the inner "prev" subscripts cancel
    return T_w_prev.compose(T_prev_curr);
}
