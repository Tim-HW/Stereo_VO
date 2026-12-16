# Stereo VO with twin_vo: the course

Eleven 30-minute modules (0 to 10) for robotics students, from the pinhole camera to stereo visual odometry
with bundle adjustment, built on the real twin_vo code and KITTI.

**Read it online:** <https://tim-hw.github.io/Stereo_VO/> (published from this folder by
[.github/workflows/course.yml](../.github/workflows/course.yml)). Locally, open
[index.html](index.html) in a browser.

| Folder | Contents |
|---|---|
| [lessons/](lessons/) | One HTML page per module |
| [reference/](reference/) | Notation, glossary and cheat sheets |
| [labs/](labs/) | C++ exercises (ROS 2 package `twin_vo_labs`): students edit `exercise.cpp` only |
| [assets/](assets/) | Shared stylesheet, quiz widget, simulators, images |
| [next-steps.html](next-steps.html) | After the course: what real systems add, and where to read about it |

## Labs

```bash
cd /root/ros2_ws
MAKEFLAGS=-j2 colcon build --packages-select twin_vo twin_vo_labs
source install/setup.bash
ros2 run twin_vo_labs lab00_poses          # then lab01_stereo_depth, ...
```

Each lab prints `[PASS]` / `[FAIL]` per check and exits with 0 when everything passes. The data
comes from `doc/data/KITTI` (or `$KITTI_DIR`).

Instructors: build with the reference solutions in [labs/solutions/](labs/solutions/) to check
that every lab passes:

```bash
colcon build --packages-select twin_vo_labs --cmake-args -DLAB_SOLUTIONS=ON
```

## For the course author

[MISSION.md](MISSION.md) (goal and audience), [RESOURCES.md](RESOURCES.md) (vetted sources),
[NOTES.md](NOTES.md), [learning-records/](learning-records/) (design decisions).
