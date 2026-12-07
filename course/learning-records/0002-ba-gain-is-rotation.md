# Over a short window, bundle adjustment buys rotation, not translation

While building lab 8, a correct bundle adjustment over 20-frame KITTI windows did **not** beat
the PnP chain on the translation of the last pose (27.0 cm vs 26.6 cm mean over 12 windows), but
cut its rotation error in 10 of 12 windows (0.34° vs 0.39°). Lab 6 shows the matching picture
over 1 200 frames: with BA, the KITTI drift falls from 2.25 % to 1.33 % while the 1-frame RPE
rises from 0.022 m to 0.035 m. The long-run gain comes from heading, which compounds with
distance, not from better individual steps.

The first frames of sequence 00 are also unusual: twin_vo's PnP underestimates the first steps
(0.67 m vs 0.86 m of ground truth), so lab 8's windows start at frame 50.

**Implications:** lab 8 checks "rotation error down by at least 5 %, translation within 10 %",
and lessons 6 and 8 teach the rotation story explicitly rather than "BA makes every pose better".
If twin_vo's back-end changes (keyframes, longer lag), re-run lab 8 with the solutions and
revisit both the check and the lesson text. The explanation given for the higher 1-frame RPE
(each pose is reported from a freshly re-solved window) is a likely cause, not a measured one.
