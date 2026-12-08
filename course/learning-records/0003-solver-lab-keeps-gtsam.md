# Open the solver in a lab; keep GTSAM as twin_vo's back-end

Tim asked whether glass-core, his own estimation engine, should replace GTSAM in twin_vo for the
course. It cannot be a drop-in replacement: glass-core is a dense, fixed-size Gauss-Newton with
a Schur-complement marginalisation and IMU preintegration, with no factor-graph abstraction,
sparse or incremental solver, landmarks or stereo factor. A replacement would mean roughly
1 000 lines plus tests, a re-validation of every KITTI number and rewriting modules 7–8. And
GTSAM is what students meet in papers and in other VO/SLAM code.

**Decision (2026-12-08):** keep GTSAM, and add module 10, "Inside the solver", where students
write the Schur elimination and back-substitution of a bundle-adjustment step. Lab 10 checks
them against a dense solve, glass-core's `schurMarginalize` and GTSAM's own linear solve, and
uses `schurMarginalize` to marginalise a pose. glass-core is a git submodule in
`course/labs/third_party/`; without it CMake skips lab 10 and builds the rest.

Module 10 comes after module 9 so the existing lesson files and links keep their numbers, even
though it follows module 8 in subject.

**Evidence it is worth a module:** the lab's two KITTI windows show the optimiser at work from
the PnP start. On frames 750–769 Gauss-Newton converges to GTSAM's optimum and the rotation
error falls 0.412° → 0.359° while translation stays put (learning record 0002 again). On frames
150–169 plain Gauss-Newton diverges and Levenberg-Marquardt does not: step control is visible,
not just stated. Eliminating the landmarks is about 260× faster than the dense solve there
(1.2 ms vs 320 ms).
