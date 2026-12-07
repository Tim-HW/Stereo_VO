#include "exercise.hpp"

#include <cmath>

double depthFromDisparity(double disparity, const twin_vo::StereoConfig& camera) {
    // d = u_L - u_R = fx * b / Z
    return camera.fx * camera.baseline / disparity;
}

cv::Point3d backProject(const cv::Point2d& pixel, double depth, const twin_vo::StereoConfig& camera) {
    return {(pixel.x - camera.cx) * depth / camera.fx, (pixel.y - camera.cy) * depth / camera.fy, depth};
}

double depthError(double depth, double disparity_error, const twin_vo::StereoConfig& camera) {
    // |dZ/dd| = fx * b / d^2 = Z^2 / (fx * b)
    return depth * depth / (camera.fx * camera.baseline) * std::abs(disparity_error);
}
