#include "exercise.hpp"

double depthFromDisparity(double disparity, const twin_vo::StereoConfig& camera) {
    // TODO: solve the projection equations in exercise.hpp for Z.
    (void)disparity;
    (void)camera;
    return 0.0;
}

cv::Point3d backProject(const cv::Point2d& pixel, double depth, const twin_vo::StereoConfig& camera) {
    // TODO: invert the left-image projection, knowing Z.
    (void)pixel;
    (void)depth;
    (void)camera;
    return {0.0, 0.0, 0.0};
}

double depthError(double depth, double disparity_error, const twin_vo::StereoConfig& camera) {
    // TODO: differentiate Z(d) with respect to d, then write the result using Z instead of d.
    (void)depth;
    (void)disparity_error;
    (void)camera;
    return 0.0;
}
