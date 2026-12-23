<div align="center">

# 👁️👁️ Stereo VO

**Stereo visual odometry for ROS 2: two cameras, a known baseline, and the camera's motion in metres.**<br/>
No GPS, no IMU, no ground truth.

[![Checks](https://github.com/Tim-HW/Stereo_VO/actions/workflows/checks.yml/badge.svg)](https://github.com/Tim-HW/Stereo_VO/actions/workflows/checks.yml)
[![Course](https://img.shields.io/badge/course-11%20modules-1d4ed8)](https://tim-hw.github.io/Stereo_VO/)
![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros)
![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus)
![GTSAM 4.3](https://img.shields.io/badge/GTSAM-4.3-6a3d9a)
[![License: MIT](https://img.shields.io/badge/license-MIT-2f7d32)](twin_vo/LICENSE)

[**Course**](https://tim-hw.github.io/Stereo_VO/) ·
[Results](#-results) ·
[How it works](#-how-it-works) ·
[Quick start](#-quick-start) ·
[ROS 2 interface](#-ros-2-interface-stereo_vo_node) ·
[Configuration](#%EF%B8%8F-configuration) ·
[Troubleshooting](#-troubleshooting)

<img src="course/assets/img/twin_vo_rviz.gif" alt="twin_vo in RViz on KITTI 00: a chase camera follows the newest camera (red) and the bundle adjustment window's cameras (orange) through blue and grey landmarks, with the left camera image inset, and beside it a top-down OpenStreetMap view of the trajectory" width="840"/>

<sub>KITTI sequence 00 in RViz, at 7.5× real time. The newest camera (red) and the bundle adjustment
window's cameras (orange) move through the window's landmarks: <b>blue</b> when seen in this frame,
<b>grey</b> when seen only by older frames of the window. Ground truth in green. On the left, the
estimate (red) and ground truth (green) from above on OpenStreetMap; the map re-centres as the car drives on.</sub>

</div>

---

**twin_vo** estimates a calibrated stereo camera's motion and refines it in real time with a GTSAM
bundle adjustment over a sliding window of recent frames. The result is published as standard ROS 2
odometry (`nav_msgs/Odometry` and TF). The name comes from the two cameras: the pair's known
baseline is what gives depth and scale. It is evaluated on the KITTI odometry benchmark.

> [!TIP]
> **Learning stereo VO?** The [course](https://tim-hw.github.io/Stereo_VO/) ([source](course/))
> walks through every stage of twin_vo in eleven 30-minute modules, with C++ labs on KITTI.

## 📊 Results

KITTI odometry sequence 00 (4541 stereo frames, 3.7 km), offline runner on 4 CPU cores:

| Metric | Result |
|---|---|
| **KITTI drift** (100–800 m segments) | **<!--r kitti00.ba.drift_pct-->0.98<!--/r--> %** translation, <!--r kitti00.ba.rot_deg_100m-->0.39<!--/r--> deg/100 m rotation |
| **ATE RMSE** (rigid alignment, no scale correction) | <!--r kitti00.ba.ate_m:1-->4.7<!--/r--> m |
| **End-point error** | <!--r kitti00.ba.end_m:1-->5.1<!--/r--> m (<!--r kitti00.ba.end_pct_path-->0.14<!--/r--> % of the path) |
| **Scale** | 3706 m estimated vs 3724 m ground truth (0.995) |
| **Speed** | 44–51 frames/s offline (four runs, 4 cores of an AMD Ryzen AI 7 350 laptop); 16 ms per frame through ROS at 10 Hz |

Through ROS, where the images travel as JPEG, the result is about the same: 0.92 % drift.

**What bundle adjustment adds.** Run `kitti_runner` with `--no-ba` (or set `bundle_adjustment: 0`)
and the poses come from PnP alone:

| | KITTI drift | ATE RMSE (rigid alignment) | End-point error |
|---|---|---|---|
| PnP only (`--no-ba`) | <!--r kitti00.pnp.drift_pct-->1.73<!--/r--> %, <!--r kitti00.pnp.rot_deg_100m-->0.65<!--/r--> deg/100 m | <!--r kitti00.pnp.ate_m:1-->14.8<!--/r--> m | <!--r kitti00.pnp.end_m:1-->24.7<!--/r--> m |
| PnP + bundle adjustment | **<!--r kitti00.ba.drift_pct-->0.98<!--/r--> %**, <!--r kitti00.ba.rot_deg_100m-->0.39<!--/r--> deg/100 m | **<!--r kitti00.ba.ate_m:1-->4.7<!--/r--> m** | **<!--r kitti00.ba.end_m:1-->5.1<!--/r--> m** |

**The other sequences** (same settings, each with its own `calib.txt`; ground truth only to score):

| Sequence | 00 | 01 | 02 | 03 | 04 | 05 | 06 | 07 | 08 | 09 | 10 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| KITTI drift (%) | 0.98 | 40.8 | 0.98 | 0.93 | 1.21 | 0.82 | 0.93 | 0.65 | 1.39 | 1.08 | 0.66 |

01 is a highway and twin_vo fails on it: PnP finds no motion on 145 of its 1101 frames, and the
estimated path is a third too short. The features with a stereo depth there are mostly guardrail
posts, which repeat every few metres; most of the rest is beyond `stereo_max_depth`.

**How precise these numbers are.** Changing the baseline by less than a micrometre (0.537165 m to
the 0.5371657 m of `calib.txt`) moves sequence 00's drift from 0.96 % to 0.98 % and its ATE from
3.9 m to 4.7 m. Read differences of a few hundredths of a percent in drift, or about a metre in
ATE, as noise. What bundle adjustment adds is far larger.

Without bundle adjustment PnP uses its own RANSAC threshold (`pnp_only_ransac_px`, 0.5 px in
`kitti.yaml`). With bundle adjustment it uses 2 px; there the threshold makes no measurable difference.

## 🧭 How it works

```mermaid
flowchart LR
    L[/"Left image"/] --> T
    R[/"Right image"/] --> S
    subgraph core["twin_vo_core · C++, no ROS"]
        direction LR
        T["<b>1 · Tracking</b><br/>KLT optical flow<br/>left k-1 → k<br/>+ new FAST corners"]
        S["<b>2 · Stereo matching</b><br/>left → right, same row<br/>depth = fx·b / d"]
        P["<b>3 · Motion</b><br/>PnP + RANSAC<br/>metres, no GPS"]
        B["<b>4 · Bundle adjustment</b><br/>GTSAM fixed-lag smoother<br/>last 10 frames"]
        T --> S --> P --> B
    end
    B --> O(["Pose<br/>nav_msgs/Odometry + TF"])

    classDef stage fill:#eef2ff,stroke:#1d4ed8,stroke-width:1.5px,color:#1f1f1f
    classDef io fill:#f4f1e8,stroke:#5f6368,color:#1f1f1f
    classDef out fill:#eef6ee,stroke:#2f7d32,stroke-width:1.5px,color:#1f1f1f
    class T,S,P,B stage
    class L,R io
    class O out
    style core fill:#fbfaf6,stroke:#d9d6cf,color:#5f6368
```

| | Stage | What happens |
|:-:|---|---|
| 1 | **Tracking** | Lucas-Kanade optical flow follows the previous left image's features into the current one, and tracking them back rejects bad tracks. When too few remain, new FAST corners are added. |
| 2 | **Stereo matching** | Each feature is found on the same row of the right image. Its depth, fx · baseline / disparity, is what gives the scale. |
| 3 | **Motion** | PnP + RANSAC turns the previous frame's 3D points and their current pixels into the camera's motion, in metres. |
| 4 | **Bundle adjustment** | GTSAM's `IncrementalFixedLagSmoother` refines the last 10 frames and the landmarks they see. Each observation adds one stereo factor; a landmark joins the graph once it has been matched in two frames. A landmark whose estimate no longer agrees with a new sighting (`landmark_gate_px`) is retired, and the sighting starts a new landmark. The smoother also gives the pose's covariance. |

The same core runs in two programs: **`kitti_runner`** (offline, images from disk) and
**`stereo_vo_node`** (ROS 2, live cameras).

## 🚀 Quick start

Clone with `--recursive`, to also get [glass-core](https://github.com/Tim-HW/glass-core), which the
course's lab 10 uses (in a clone made without it: `git submodule update --init`):

```bash
git clone --recursive https://github.com/Tim-HW/Stereo_VO.git
cd Stereo_VO
```

### One command

On a Linux host with Docker: builds the image, downloads KITTI if it is missing (23 GB, asks
first), builds the code and launches the stereo VO with its windows.

```bash
./run.sh                          # sequence 00
./run.sh sequence:=05 fps:=5.0    # any launch argument
./run.sh rviz:=true               # also the 3D view in RViz
```

### For development

The [dev container](.devcontainer/) has every dependency: open the folder in VS Code and choose
**Reopen in Container**. Then:

```bash
cd /root/ros2_ws
MAKEFLAGS=-j2 colcon build --packages-select twin_vo   # -j2: GTSAM builds need memory
source install/setup.bash
```

### Offline: run and evaluate a KITTI sequence (no ROS)

```bash
DATA=/root/ros2_ws/src/twin_vo/doc/data/KITTI
ros2 run twin_vo kitti_runner \
    --sequence $DATA/data_odometry_gray/dataset/sequences/00 \
    --calib install/twin_vo/share/twin_vo/config/kitti.yaml \
    --output results/stereo_00.txt

python3 src/twin_vo/twin_vo/python/evaluate_kitti.py \
    --gt $DATA/data_odometry_poses/dataset/poses/00.txt --est results/stereo_00.txt
```

`kitti_runner` processes every frame as fast as the CPU allows, so results are reproducible.
KITTI recorded its sequences on three days with different calibrations (00–02, 03, 04–21), and
`kitti.yaml` holds the first. When the sequence folder has KITTI's `calib.txt`, `kitti_runner`
takes fx, fy, cx, cy and the baseline from its `P0` and `P1` lines and prints them.
`ros2 run` only locates the program: no ROS graph is needed.

| Option | Effect |
|---|---|
| `--display` | Opens the two windows. Add `--gt <poses file>` to draw ground truth too |
| `--record DIR` | Saves both views as PNG files, with no display needed. `--record-every N` keeps every Nth frame |
| `--max-frames N` | Stops after N frames |
| `--no-ba` | PnP only, no bundle adjustment |

### Live: ROS 2

```bash
ros2 launch twin_vo kitti_stereo_vo.launch.py
```

This plays KITTI as camera topics (`kitti_reader`) and runs `stereo_vo_node`, which opens a
Features window and a top-down Trajectory window, on an OpenStreetMap background for sequence 00
(black for the others).

| Launch argument | Default | Meaning |
|---|---|---|
| `data_root` | `.../doc/data/KITTI` | Folder with `data_odometry_gray/` and `data_odometry_poses/` |
| `sequence` | `00` | KITTI sequence |
| `fps` | `10.0` | Playback rate |
| `ground_truth` | `true` | Publish ground truth (drawn for comparison only) |
| `display` | `true` | OpenCV windows |
| `rviz` | `false` | RViz 3D view: see below |
| `trajectory_output` | `~/ros2_ws/results/stereo_<seq>.txt` | Estimated poses for `evaluate_kitti.py` |

### In 3D: RViz

```bash
ros2 launch twin_vo kitti_stereo_vo.launch.py rviz:=true
```

A chase camera follows the car through the bundle adjustment window as it slides. The window's
landmarks are **blue** when this frame sees them and **grey** when only older frames of the
window do. Its cameras are **orange**, the newest **red**. The estimated path is red, ground truth
green. Landmarks appear once matched in two frames, and disappear when they leave the window or
fail the `landmark_gate_px` check. The **Views** panel also has a top-down view.

## 🔌 ROS 2 interface: `stereo_vo_node`

| | Topic | Type |
|---|---|---|
| **In** | `left_topic`, `right_topic` | `sensor_msgs/Image`, or `CompressedImage` if `compressed: true`. Paired by exact timestamp |
| **In** (optional) | `ground_truth_topic` | `geometry_msgs/PoseStamped`, only drawn |
| **Out** | `~/odometry` (`/stereo_vo/odometry`) | `nav_msgs/Odometry`: pose, and velocity in the camera frame |
| **Out** | TF | `odom_frame` → `camera_frame` |
| **Out** (for RViz) | `~/path`, `~/ground_truth_path` | `nav_msgs/Path` |
| **Out** (for RViz) | `~/landmarks` | `sensor_msgs/PointCloud2`: the window's landmarks, blue if seen in this frame |
| **Out** (for RViz) | `~/window` | `visualization_msgs/MarkerArray`: the window's cameras as frustums |
| **Out** (for RViz) | `~/features` | `sensor_msgs/Image`: the left image, features coloured by stereo depth (log scale, red near, blue far), hollow grey without depth |

The RViz topics cost nothing while nobody subscribes.

| Parameter | Default | Meaning |
|---|---|---|
| `calibration_path` | — | Camera config, e.g. `config/kitti.yaml` |
| `kitti_calib_path` | `""` | A KITTI `calib.txt`: its `P0`/`P1` replace the intrinsics and baseline. The launch file sets it to the sequence's own |
| `compressed` | `true` | Image message type |
| `odom_frame`, `camera_frame` | `odom`, `camera_optical` | TF frame names |
| `publish_tf` | `true` | Broadcast the transform |
| `queue_size` | `5` | Stereo pairs waiting to be processed; older ones are dropped with a warning |
| `display` | `true` | OpenCV windows |
| `trajectory_output` | `""` | Also write the poses to a file |

> [!NOTE]
> The odometry frame is the first camera pose, in the optical convention (x right, y down,
> z forward). To use it on a vehicle, publish a static transform from the body frame to
> `camera_optical`.

<details>
<summary><b>About the pose covariance</b>: it is overconfident on its own; read before using it in a filter</summary>
<br/>

The pose covariance is the bundle adjustment's marginal covariance of the newest pose, about the
axes of `odom_frame`. Like the drift, it grows with distance, and it shrinks again when the path
returns towards the start. On its own it is overconfident: on KITTI 00 and 08 the real position
error is up to 16 times the 1-sigma bundle adjustment reports, because the model assumes independent 1-pixel
errors and marginalization makes the window overconfident. `covariance_scale` multiplies it to
compensate. The 50 in `kitti.yaml` (sigma × 7) was fitted on sequences 00 and 08: it puts 11 of
their 19 checkpoints within 1 sigma, as expected for a 3-D Gaussian, and 18 within 2 sigma. It is
fitted on those same sequences, so check it on your own data before you trust it in a filter.
The covariance is zero when bundle adjustment is off. The twist covariance is not filled in.

</details>

## ⚙️ Configuration

[config/kitti.yaml](twin_vo/config/kitti.yaml):

```yaml
projection_parameters: { fx: 718.856, fy: 718.856, cx: 607.1928, cy: 185.2157 }
features_min: 300               # re-detect below this many tracked features
features_max: 700

stereo_baseline: 0.537165       # metres; KITTI: -P1[0,3] / fx from calib.txt
stereo_max_depth: 80.0          # metres; farther points are not used
smoother_lag_frames: 10         # bundle adjustment window
pnp_min_inliers: 30
max_stereo_factors: 150         # stereo observations added per frame (bounds the smoother's cost)
landmark_gate_px: 5.0           # retire a landmark that projects farther than this from a new sighting
covariance_scale: 50.0          # multiplies the reported pose covariance (1 = raw bundle adjustment)
pnp_only_ransac_px: 0.5         # PnP's RANSAC threshold without bundle adjustment (with it: 2 px)

trajectory_background: "osm_kitti00.yaml"   # map behind the trajectory window
trajectory_background_sequence: "00"        # the KITTI sequence it is for; others get no map
```

For another camera, copy the file and set its intrinsics and baseline. **The images must be
rectified**: non-zero `distortion_parameters` are refused. Remove the two `trajectory_background`
lines, or build your own map.

### Use the core in your own program

`twin_vo_core` does not depend on ROS:

```cpp
#include "twin_vo/stereo_odometry.hpp"

twin_vo::StereoOdometry vo(twin_vo::StereoConfig::load("kitti.yaml"));
for (...) {
    twin_vo::FrameResult r = vo.process(left, right);   // grayscale, rectified
    gtsam::Pose3 pose = r.pose;                          // camera-to-world, metres
}
```

`StereoOdometry` never draws or writes files. `TrajectoryView` and `TrajectoryWriter` do that
from the `FrameResult`.

## 🛠️ Tools

| Tool | Purpose |
|---|---|
| [`evaluate_kitti.py`](twin_vo/python/evaluate_kitti.py) | ATE, relative pose error and KITTI drift against ground truth |
| [`build_osm_background.py`](twin_vo/python/build_osm_background.py) | Map background for the trajectory window. Sequences have no GPS, so it places the map by matching the ground-truth path to roads. Needs internet once |
| `kitti_reader` | Publishes a KITTI sequence as ROS topics (left, right, ground truth) |

## 💾 Data

`./run.sh` downloads the KITTI odometry data into `doc/data/KITTI/`. Stereo needs `image_0/` (left)
and `image_1/` (right) of each sequence; both are in the grayscale download.

> [!TIP]
> **Only doing the course?** The labs read the first 1 200 frames of sequence 00. This fetches
> just those (about 600 MB instead of 22 GB), straight from KITTI's server, into the same folders:
>
> ```bash
> python3 course/tools/fetch_kitti.py                            # sequence 00, frames 0-1199
> python3 course/tools/fetch_kitti.py --seq 08 --frames 0-4070   # any other range
> ```

<details>
<summary>Download the full dataset by hand</summary>
<br/>

```bash
mkdir -p doc/data/KITTI && cd doc/data/KITTI
for name in data_odometry_gray data_odometry_poses; do
    wget https://s3.eu-central-1.amazonaws.com/avg-kitti/$name.zip
    unzip -q $name.zip -d $name && rm $name.zip
done
```

</details>

> [!IMPORTANT]
> KITTI is for non-commercial use only; see [its website](https://www.cvlibs.net/datasets/kitti/eval_odometry.php).

## 📁 Project layout

```
twin_vo/
├── include/twin_vo/                 one header per stage, each explained at the top
│   ├── frontend/feature_tracker     1. FAST corners, KLT tracking with a round-trip check
│   ├── frontend/stereo_matcher      2. left → right matching, depth = fx · baseline / disparity
│   ├── motion/pnp_motion            3. PnP RANSAC: camera motion in metres
│   ├── backend/sliding_window_ba    4. GTSAM stereo factors, fixed-lag smoother
│   ├── stereo_odometry              5. the pipeline: connects stages 1–4
│   ├── stereo_config                camera and tuning parameters (YAML)
│   ├── trajectory_view              features and top-down trajectory images
│   └── trajectory_writer            poses to a file, for evaluate_kitti.py
├── src/                             the matching .cpp files, plus:
│   ├── kitti_runner.cpp             offline runner (no ROS)
│   ├── stereo_vo_node.cpp           ROS 2 node
│   └── kitti_reader_node.cpp        KITTI → ROS topics
├── config/                          camera config, map background
├── launch/                          kitti_stereo_vo.launch.py
├── rviz/                            twin_vo.rviz: the 3D view
└── python/                          evaluation, map builder
course/                              lessons, labs and simulators: see course/README.md
```

## 🩺 Troubleshooting

<details>
<summary><code>c++: fatal error: Killed signal terminated program cc1plus</code></summary>
<br/>

The compiler ran out of memory. Build with `MAKEFLAGS=-j2` (or `-j1`).

</details>

<details>
<summary><code>bundle adjustment restarted (indeterminant linear system near ...)</code></summary>
<br/>

GTSAM's Cholesky factorization failed on the window. The VO restarts the window from the current
pose and keeps the last covariance, so the trajectory stays continuous. It no longer happens on
KITTI 00 to 10, except once on 01, where tracking fails. Without `landmark_gate_px` it still
happens on 00 (<!--r kitti00.ba_nogate.restarts-->1<!--/r--> restart; an early version had 11), for this reason: a landmark
tracked for much longer than the window keeps, in its marginalized prior, the poor depth it had
when first seen far away; new sightings cannot correct it, and it drifts onto a camera's image
plane, where its Jacobians blow up. Together with distant landmarks, whose depth is barely
constrained, this made the window too ill-conditioned for Cholesky (condition number around
10^12). `landmark_gate_px` retires such landmarks. If you see the message on your own data, lower
`landmark_gate_px` or `stereo_max_depth`.

</details>

<details>
<summary><code>VO is falling behind: N frames dropped</code> (ROS)</summary>
<br/>

Frames arrive faster than they are processed. Dropped frames make tracking harder and accuracy
worse. Lower `fps`, or reduce `max_stereo_factors` or `features_max`.

</details>

<details>
<summary>No windows</summary>
<br/>

The container needs the host's X display (`DISPLAY`, `/tmp/.X11-unix`), which the dev container
passes through. Use `display:=false`, or run `kitti_runner` without `--display`, on a headless
machine.

</details>

## 📄 License

MIT, for the code and the course text, see [LICENSE](LICENSE). Files derived from [KITTI](https://www.cvlibs.net/datasets/kitti/) (Geiger et al.) stay under its CC BY-NC-SA 3.0 license (non-commercial use, same license for derived work): the images and animations made from KITTI frames or poses in `course/assets/img/` (listed in [its README](course/assets/img/README.md)) and lab 9's two calibration files in `course/labs/lab09_ros_camera/calibration/`. Map data © OpenStreetMap contributors (ODbL).
