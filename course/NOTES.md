# Notes

- The user (Tim) is the course author, not the learner: he knows stereo VO already. Lessons are
  written for robotics students.
- 30 minutes per module.
- Emphasis requested: front-end feature matching, optical flow, PnP, factor graphs.
- Course lives in course/ inside the twin_vo repo (public on GitHub).
- Published on GitHub Pages from course/ (.github/workflows/course.yml): every link and image
  must stay inside course/; link source files as https://github.com/Tim-HW/Stereo_VO/blob/main/...
- Labs: C++ only, package twin_vo_labs in course/labs; students edit exercise.cpp only; checks
  test physical facts (not a copy of the solution); solutions via -DLAB_SOLUTIONS=ON.
- Quiz options: same word count, correct position varied.
- Quoted results: mark each number from a run as <!--r kitti00.ba.drift_pct-->0.96<!--/r--> (key:1 for one
  decimal); values live in tools/results.json, derived ones in tools/check_course.py. After a new
  measurement, edit the JSON and run python3 course/tools/check_course.py --fix.
- A source link with a line anchor (#L10-L20) carries data-first="..." and, for a range,
  data-last="...": text those lines must contain. check_course.py fails when the code moves.
- CI (.github/workflows/checks.yml) runs check_course.py, compiles the exercises, and runs every
  lab against the solutions on the KITTI frames tools/fetch_kitti.py downloads (00, 0-1199). A
  lab that needs other frames must widen that range and the cache key.
- A number a lesson quotes from a lab's output is recorded by that lab with
  lab::record("labNN.key", value) and stored in tools/results.json; CI fails when the lab's
  output moves more than 1 % from it. Keep lab output lines under about 74 characters: wider
  ones scroll sideways in the lesson's code box.
