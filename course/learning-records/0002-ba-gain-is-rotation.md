# Over a short window, bundle adjustment buys rotation, not translation

While building lab 8, a correct bundle adjustment over 20-frame KITTI windows did **not** beat
the PnP chain on the translation of the last pose (27.0 cm vs 26.6 cm mean over 12 windows), but
cut its rotation error in 10 of 12 windows (0.34° vs 0.39°). Lab 6 shows the matching picture
over 1 200 frames: with BA, the KITTI drift falls from 1.80 % to 1.24 % while the 1-frame RPE
stays at 0.022 m and the 50-frame RPE barely moves (0.580 m to 0.561 m). The long-run gain comes
from heading, which compounds with distance, not from better individual steps.

The first frames of sequence 00 are also unusual: twin_vo's PnP underestimates the first steps
(0.67 m vs 0.86 m of ground truth), so lab 8's windows start at frame 50.

**Implications:** lab 8 checks "rotation error down by at least 5 %, translation within 10 %",
and lessons 6 and 8 teach the rotation story explicitly rather than "BA makes every pose better".
If twin_vo's back-end changes (keyframes, longer lag), re-run lab 8 with the solutions and
revisit both the check and the lesson text.

**Update (2026-12-08):** lab 6 used to show BA with a *higher* 1-frame RPE (0.035 m vs 0.022 m)
and 1.33 % drift, and lessons 6 and 8 built a puzzle on it, explained as "each pose is reported
from a freshly re-solved window". That explanation was wrong. The higher RPE came from
long-tracked landmarks pinned to a bad early depth by stale marginal priors, which fight the
new sightings. On all of sequence 00 they also made the window fail and restart 11 times, but
none of those restarts is in lab 6's 1 200 frames: the fight alone raises the step error. With
the landmark gate (`landmark_gate_px`) the 1-frame RPE is 0.022 m. Disable the gate (set it to
1e9) and it goes back to 0.035 m, with no restart in those frames. The puzzle is now
"why does BA cut the drift by a third but barely change the RPE?", and module 8 has a "going further"
section on the failure.

**Update (2026-12-08, later):** PnP-only mode now uses its own RANSAC threshold,
`pnp_only_ransac_px: 0.5` (it was 2 px, like the BA mode). A sweep of 0.5–4 px with BA showed
no trend on sequences 00 and 08, so BA keeps 2 px; without BA, 0.5 px cuts the drift from
2.37 % to 1.70 % (00) and 1.83 % to 1.69 % (08). So the PnP-only baseline is stronger, and the
course no longer says BA "halves" the drift: on all of 00 it cuts it by 44 % (1.70 → 0.96 %),
in lab 6 by 31 % (1.80 → 1.24 %).
