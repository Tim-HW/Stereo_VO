# Stereo Visual Odometry Resources

## Knowledge

- [Paper: _Visual Odometry, Part I: The First 30 Years and Fundamentals_ by Scaramuzza & Fraundorfer (IEEE RAM, 2011)](https://rpg.ifi.uzh.ch/docs/VO_Part_I_Scaramuzza.pdf)
  The standard introduction to VO. Use for: definition of VO, pose chaining (C_n = C_{n-1} T_n), drift, stereo vs monocular, windowed bundle adjustment (2–5× lower error, Konolige et al.). Primary source for module 0.
- [Paper: _Visual Odometry, Part II: Matching, Robustness, Optimization, and Applications_ by Fraundorfer & Scaramuzza (IEEE RAM, 2012)](https://rpg.ifi.uzh.ch/docs/VO_Part_II_Scaramuzza.pdf)
  Feature detection and matching, RANSAC, bundle adjustment. Use for: modules 2–5 and 8.
- [Paper: _Vision meets Robotics: The KITTI Dataset_ by Geiger, Lenz, Stiller & Urtasun (IJRR, 2013)](https://www.cvlibs.net/publications/Geiger2013IJRR.pdf)
  Sensor setup (section II, ~54 cm stereo baseline), calibration and rectified projection matrices (section IV, eq. 3–4). Use for: module 1, anything about the KITTI cameras.
- [Benchmark: KITTI odometry](https://www.cvlibs.net/datasets/kitti/eval_odometry.php)
  The dataset, its downloads and its drift metric. Use for: modules 0, 6.
- [Book: _Multiple View Geometry in Computer Vision_ by Hartley & Zisserman](https://www.robots.ox.ac.uk/~vgg/hzbook/)
  The reference for camera models (chapter 6) and multi-view geometry. Use for: depth on pinhole models, triangulation, PnP background.
- [Paper: _A micro Lie theory for state estimation in robotics_ by Solà, Deray & Atchuthan (2018)](https://arxiv.org/abs/1812.01537)
  Poses as Lie groups, composition, Jacobians. Use for: notation sheet, module 7 (why optimisation on poses needs care).
- [Docs: GTSAM tutorial](https://gtsam.org/tutorials/intro.html)
  Factor graphs, noise models, the GTSAM API. Use for: modules 7–8.
- [Paper: _Machine learning for high-speed corner detection_ by Rosten & Drummond (ECCV 2006)](https://www.edwardrosten.com/work/rosten_2006_machine.pdf)
  The segment test (section 2.1: 16-pixel circle, n contiguous, threshold t; original n = 12 with the 1/5/9/13 pre-test), decision tree (2.26 questions per pixel for n = 9, section 2.4), non-max suppression score (2.3). Primary source for module 2.
- [Paper: _Faster and better: a machine learning approach to corner detection_ by Rosten, Porter & Drummond (arXiv 0810.2434)](https://arxiv.org/abs/0810.2434)
  "n = 9 produces the best repeatability results"; FAST-9 vs FAST-12 and others. Use for: module 2 (why FAST-9).
- [Paper: _An Iterative Image Registration Technique with an Application to Stereo Vision_ by Lucas & Kanade (IJCAI 1981)](https://www.ri.cmu.edu/pub_files/pub3/lucas_bruce_d_1981_1/lucas_bruce_d_1981_1.pdf)
  The original Lucas-Kanade method (scanned PDF, no text layer). Use for: module 3, history only.
- [Paper: _Lucas-Kanade 20 Years On: A Unifying Framework_ by Baker & Matthews (IJCV 2004)](https://www.ri.cmu.edu/pub_files/pub3/baker_simon_2004_1/baker_simon_2004_1.pdf)
  The variants of LK in one framework. Use for: module 3, going further.
- [Report: _Pyramidal Implementation of the Lucas Kanade Feature Tracker_ by Bouguet (Intel)](https://web.stanford.edu/class/cs231m/references/pyr-lucas-kanade-feature-tracker-bouget.pdf)
  The algorithm behind OpenCV's calcOpticalFlowPyrLK: pyramid (2.2, eq. 10: gain 2^(Lm+1) − 1, 15 for Lm = 3), iterative step (2.3), lost features (2.7), feature selection by min eigenvalue (3). Primary source for module 3.
- [Report: _Good Features to Track_ by Shi & Tomasi (Cornell TR 93-1399, 1993)](https://users.cs.duke.edu/~tomasi/papers/shi/TR_93-1399_Cornell.pdf)
  Eigenvalues of the gradient matrix: flat / edge / corner; accept a window if min(λ1, λ2) > λ (eq. 4.1). Use for: module 3.
- [Paper: _Random Sample Consensus_ by Fischler & Bolles (CACM 1981)](https://www.sri.com/wp-content/uploads/2021/12/ransac-publication.pdf)
  RANSAC (section II): k = log(1 − z)/log(1 − b), b = w^n; example w = 0.5, n = 4, z = 0.9 → 35.7. P3P (section III): at most four positive solutions. Primary source for module 5.
- [Page: EPnP (EPFL CVLab)](https://www.epfl.ch/labs/cvlab/software/multi-view-stereo/epnp/)
  Lepetit, Moreno-Noguer & Fua's O(n) PnP solver, with paper and code. Use for: module 5.
- [Paper: _A Benchmark for the Evaluation of RGB-D SLAM Systems_ by Sturm et al. (IROS 2012)](https://cvg.cit.tum.de/_media/spezial/bib/sturm12iros.pdf)
  Section VII: RPE (eq. 1–2; Δ = 1 is drift per frame; Δ = n is misleading) and ATE (VII-B: trajectories first need to be aligned). Primary source for module 6.
- [Paper: _A Tutorial on Quantitative Trajectory Evaluation for Visual(-Inertial) Odometry_ by Zhang & Scaramuzza (IROS 2018)](https://rpg.ifi.uzh.ch/docs/IROS18_Zhang.pdf)
  Which alignment for which sensor; ATE vs relative error, strengths and weaknesses. Use for: module 6, going further.
- [Paper: _Are we ready for Autonomous Driving? The KITTI Vision Benchmark Suite_ by Geiger, Lenz & Urtasun (CVPR 2012)](https://www.cvlibs.net/publications/Geiger2012CVPR.pdf)
  Section 2.5, eq. 2–3: the KITTI odometry metric, and why end-point error misleads. Use for: module 6.
- [Monograph: _Factor Graphs for Robot Perception_ by Dellaert & Kaess (FnT Robotics, 2017)](https://www.cs.cmu.edu/~kaess/pub/Dellaert17fnt.pdf)
  1.6–1.7 MAP inference and factor graphs; 2.2 MAP = nonlinear least squares with Gaussian noise; 7.4 robust estimation (Huber). Primary source for module 7.
- [Paper: _iSAM2: Incremental Smoothing and Mapping Using the Bayes Tree_ by Kaess et al. (IJRR 2012)](https://www.cs.cmu.edu/~kaess/pub/Kaess12ijrr.pdf)
  The incremental solver under GTSAM's fixed-lag smoother. Use for: module 8.
- [Code: GTSAM `IncrementalFixedLagSmoother.h`](https://github.com/borglab/gtsam/blob/develop/gtsam/nonlinear/IncrementalFixedLagSmoother.h)
  The smoother twin_vo uses. Use for: module 8.
- [Paper: _Bundle Adjustment — A Modern Synthesis_ by Triggs, McLauchlan, Hartley & Fitzgibbon (Vision Algorithms 2000)](https://inria.hal.science/inria-00548290/document)
  4.2 step control (damped Newton, Levenberg-Marquardt: "for large steps the second order cost prediction may be inaccurate"); 6.1 the Schur complement and the reduced camera system, eq. (20), and Brown's 1958 method. Primary source for module 10.
- [Code: glass-core](https://github.com/Tim-HW/glass-core)
  The course author's estimation engine (Gauss-Newton on a manifold, `schurMarginalize`, IMU preintegration), a submodule in `course/labs/third_party/`. Use for: module 10's lab; IMU preintegration if the course adds VIO.
- [Standard: REP 103, Standard Units of Measure and Coordinate Conventions](https://www.ros.org/reps/rep-0103.html)
  Body axes x forward, y left, z up; `_optical` frames z forward, x right, y down. Use for: module 9.
- [Standard: REP 105, Coordinate Frames for Mobile Platforms](https://www.ros.org/reps/rep-0105.html)
  The odom frame: world-fixed, continuous, drifts without bound; visual odometry named as a typical source. Primary source for module 9.
- [Docs: ROS `camera_calibration`](https://docs.ros.org/en/rolling/p/camera_calibration/)
  Monocular and stereo calibration with a checkerboard. Use for: module 9.

## Wisdom (Communities)

- [ROS Discourse](https://discourse.ros.org/)
  The official ROS forum. Use for: module 9, running VO on real robots.
- [Robotics Stack Exchange](https://robotics.stackexchange.com/)
  Moderated Q&A, including estimation and computer vision. Use for: student questions beyond the course.

## Gaps

- Some sites (docs.opencv.org, szeliski.org) refuse automated fetches; check them by hand before citing.
- Semi-global matching (Hirschmüller) is mentioned only as a question for the instructor; its paper was not checked, so it is not cited.
- No source checked yet for camera synchronisation requirements (module 9 states it as engineering reasoning, not a citation).
