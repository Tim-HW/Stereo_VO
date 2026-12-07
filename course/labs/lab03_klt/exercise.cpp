#include "exercise.hpp"

bool solveFlow(const Window& w, double min_eigenvalue, cv::Point2f& delta) {
    // TODO:
    //   1. accumulate G and b over the window
    //   2. smaller eigenvalue of the symmetric 2x2 matrix G / n: reject if below min_eigenvalue
    //   3. solve G * delta = -b (a 2x2 inverse is enough)
    (void)w;
    (void)min_eigenvalue;
    (void)delta;
    return false;
}
