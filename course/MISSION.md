# Mission: Stereo visual odometry, taught through twin_vo

## Why
Give robotics students a course that takes them from "I know what a camera is" to building and
evaluating a working stereo VO themselves, using the real twin_vo code on KITTI. The author
(Tim) already knows the material; the lessons are for students.

## Success looks like
- A student can explain and implement each stage: FAST features, KLT optical flow, stereo
  depth, PnP + RANSAC, factor-graph bundle adjustment (GTSAM)
- A student can run twin_vo on KITTI, measure it (ATE, RPE, KITTI drift) and explain what bundle
  adjustment does to the drift
- A student can adapt it to their own calibrated stereo camera through ROS 2
- A student can open the solver: write a Gauss-Newton step of bundle adjustment with the Schur
  complement, and say why real solvers damp their steps

## Constraints
- Each module takes about 30 minutes
- Emphasis on the front-end (features, optical flow, stereo matching) and on PnP and factor graphs
- Built on the twin_vo code in this repository and the KITTI odometry dataset
- Audience: robotics students; assume basic linear algebra and C++, not computer vision

## Out of scope
- Monocular VO, deep-learning features, full SLAM (loop closure, relocalization), IMU fusion:
  mentioned as next steps only
