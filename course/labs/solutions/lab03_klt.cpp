#include "exercise.hpp"

#include <cmath>

bool solveFlow(const Window& w, double min_eigenvalue, cv::Point2f& delta) {
    double gxx = 0, gxy = 0, gyy = 0, bx = 0, by = 0;
    for (size_t i = 0; i < w.Ix.size(); ++i) {
        gxx += w.Ix[i] * w.Ix[i];
        gxy += w.Ix[i] * w.Iy[i];
        gyy += w.Iy[i] * w.Iy[i];
        bx += w.Ix[i] * w.It[i];
        by += w.Iy[i] * w.It[i];
    }
    // Smaller eigenvalue of [a c; c d]: (a + d)/2 - sqrt(((a - d)/2)^2 + c^2)
    const double n = static_cast<double>(w.Ix.size());
    const double a = gxx / n, c = gxy / n, d = gyy / n;
    const double lambda_min = (a + d) / 2 - std::sqrt((a - d) * (a - d) / 4 + c * c);
    if (lambda_min < min_eigenvalue) return false;

    const double det = gxx * gyy - gxy * gxy;
    delta.x = static_cast<float>(-(gyy * bx - gxy * by) / det);
    delta.y = static_cast<float>(-(gxx * by - gxy * bx) / det);
    return true;
}
