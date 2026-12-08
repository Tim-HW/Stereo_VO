#!/usr/bin/env bash
# Run every built lab and print one line each; exit 1 if any lab fails.
# Instructors: build with -DLAB_SOLUTIONS=ON first, source the workspace, then
#   course/tools/run_labs.sh            # all labs
#   course/tools/run_labs.sh lab06_metrics lab08_bundle_adjustment
# KITTI comes from $KITTI_DIR, or doc/data/KITTI (course/tools/fetch_kitti.py fills it).
set -u
prefix=$(ros2 pkg prefix twin_vo_labs) || exit 1
labs=("$@")
[ ${#labs[@]} -eq 0 ] && labs=($(ls "$prefix/lib/twin_vo_labs"))

failed=0
for lab in "${labs[@]}"; do
  start=$SECONDS
  out=$(timeout 1200 "$prefix/lib/twin_vo_labs/$lab" 2>&1); rc=$?
  printf '%-26s exit %d  %3d pass  %d fail  %4d s\n' "$lab" $rc \
    "$(grep -c '\[PASS\]' <<<"$out")" "$(grep -c '\[FAIL\]' <<<"$out")" $((SECONDS - start))
  if [ $rc -ne 0 ]; then
    failed=1
    grep -E '\[FAIL\]|rror|what\(\)' <<<"$out" | head -20 | sed 's/^/    /'
  fi
done
exit $failed
