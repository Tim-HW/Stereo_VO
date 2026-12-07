#pragma once
// Lab 3: one Lucas-Kanade step
//
// Brightness constancy: a patch of the previous image I, moved by the flow, looks the same
// in the current image J:  I(x) = J(x + d). Linearising for a small update delta,
//     It(x) + Ix(x) * delta_x + Iy(x) * delta_y = 0      for every pixel x of the window,
// where Ix, Iy are the gradients of I and It = J(x + d) - I(x) is the remaining difference.
// One pixel gives one equation for two unknowns (the aperture problem); the window gives
// many, solved by least squares:
//
//     G * delta = -b,   G = [ sum Ix*Ix  sum Ix*Iy ]     b = [ sum Ix*It ]
//                           [ sum Ix*Iy  sum Iy*Iy ]         [ sum Iy*It ]
//
// G is the structure tensor: both its eigenvalues are large only at a corner.

#include <opencv2/core.hpp>

#include <vector>

struct Window {
    std::vector<float> Ix, Iy, It;  // one value per pixel of the window
};

// Solve for the update delta. Return false, leaving delta unchanged, when the window cannot
// be tracked: when the smaller eigenvalue of G / (number of pixels) is below min_eigenvalue.
bool solveFlow(const Window& w, double min_eigenvalue, cv::Point2f& delta);
