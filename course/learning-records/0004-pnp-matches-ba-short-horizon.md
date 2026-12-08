# Show where bundle adjustment does not help

Tim asked whether the course should show that a plain PnP can give the same result as bundle
adjustment. Measured, it does over a short horizon and not over a long one, so the course shows
both and explains the difference rather than claiming either.

**Evidence (2026-12-08).** Lab 6's two runs over KITTI 00 frames 0–1199, RPE of BA divided by
RPE of PnP alone: 1.00 over 1 frame, 0.99 over 10, 0.97 over 50, 0.72 over 200, 0.69 over 800.
On all of KITTI 00 the drift is 1.70 % against 0.96 %. Refining one PnP pose (frames 750 → 751)
with glass-core's Gauss-Newton, from the identity, lands on OpenCV's `solvePnPRansac` pose to
5e-13 m: OpenCV already runs Levenberg-Marquardt on the inliers, so the same cost gives the same
pose whatever the solver. Tuning PnP's RANSAC threshold (2 → 0.5 px) closed 48 % of PnP's gap
to BA; with BA, the threshold made no measurable difference between 0.5 and 4 px.

**Decision:** module 8 gets a section, "Where it does not help", with the horizon table and the
two reasons (same cost, same answer; the extra information shows slowly). Lab 6 prints the
horizon sweep, lab 10 gets a part 4 with the glass-core refinement, and module 6's puzzle now
points at the sweep. The lesson's message for students: judge a back-end against the best
front-end alone, over the horizon the robot cares about.
