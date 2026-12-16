#!/usr/bin/env python3
"""Evaluate an estimated trajectory against KITTI ground truth.

The estimate may be in plain KITTI format (12 numbers per line, one line per frame
from frame 0) or with the frame index first (13 numbers per line), as written by the
stereo VO node. Frames missing from the estimate are skipped.

Reports
  * ATE: RMSE of positions after a rigid (SE3) alignment; no scale correction,
    so a scale error shows up here. Also without any alignment (both trajectories start
    at their first evaluated frame), as the course's lab 6 computes it: alignment
    forgives an early heading error, so the two can differ several times over.
  * RPE: relative pose error over 1 frame and over 10 frames.
  * KITTI drift: translational error (%) and rotational error (deg/100 m) averaged
    over all sub-sequences of 100, 200, ..., 800 m, as in the KITTI benchmark.

Usage:
  python3 evaluate_kitti.py --gt .../poses/00.txt --est ~/ros2_ws/results/stereo_00.txt
"""
import argparse
import sys

import numpy as np


def load_poses(path):
    data = np.loadtxt(path, ndmin=2)
    if data.shape[1] == 13:
        idx = data[:, 0].astype(int)
        mats = data[:, 1:]
    elif data.shape[1] == 12:
        idx = np.arange(len(data))
        mats = data
    else:
        sys.exit(f"{path}: expected 12 or 13 columns, got {data.shape[1]}")
    poses = np.tile(np.eye(4), (len(data), 1, 1))
    poses[:, :3, :] = mats.reshape(-1, 3, 4)
    return idx, poses


def umeyama_se3(src, dst):
    """Rotation R and translation t minimising |R src + t - dst| (no scale)."""
    mu_s, mu_d = src.mean(0), dst.mean(0)
    cov = (dst - mu_d).T @ (src - mu_s) / len(src)
    U, _, Vt = np.linalg.svd(cov)
    S = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        S[2, 2] = -1
    R = U @ S @ Vt
    return R, mu_d - R @ mu_s


def rotation_angle(R):
    return np.arccos(np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0))


def rpe(gt, est, step):
    t_err, r_err = [], []
    for i in range(len(gt) - step):
        d_gt = np.linalg.inv(gt[i]) @ gt[i + step]
        d_est = np.linalg.inv(est[i]) @ est[i + step]
        e = np.linalg.inv(d_gt) @ d_est
        t_err.append(np.linalg.norm(e[:3, 3]))
        r_err.append(rotation_angle(e[:3, :3]))
    return np.sqrt(np.mean(np.square(t_err))), np.degrees(np.sqrt(np.mean(np.square(r_err))))


def kitti_drift(gt, est, lengths=(100, 200, 300, 400, 500, 600, 700, 800), step=10):
    """KITTI odometry benchmark metric (devkit evaluate_odometry.cpp)."""
    dist = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(gt[:, :3, 3], axis=0), axis=1))])
    t_errs, r_errs = [], []
    for first in range(0, len(gt), step):
        for length in lengths:
            last = np.searchsorted(dist, dist[first] + length)
            if last >= len(gt):
                continue
            d_gt = np.linalg.inv(gt[first]) @ gt[last]
            d_est = np.linalg.inv(est[first]) @ est[last]
            e = np.linalg.inv(d_est) @ d_gt
            t_errs.append(np.linalg.norm(e[:3, 3]) / length)
            r_errs.append(rotation_angle(e[:3, :3]) / length)
    if not t_errs:
        return float("nan"), float("nan")
    return 100.0 * np.mean(t_errs), np.degrees(np.mean(r_errs)) * 100.0


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--gt", required=True, help="KITTI ground-truth poses file")
    ap.add_argument("--est", required=True, help="estimated poses (12 or 13 columns)")
    args = ap.parse_args()

    _, gt_all = load_poses(args.gt)
    idx, est = load_poses(args.est)
    keep = idx < len(gt_all)
    idx, est = idx[keep], est[keep]
    gt = gt_all[idx]
    if len(gt) < 2:
        sys.exit("not enough matching frames")

    # Express both trajectories relative to their first evaluated frame
    gt = np.linalg.inv(gt[0]) @ gt
    est = np.linalg.inv(est[0]) @ est

    R, t = umeyama_se3(est[:, :3, 3], gt[:, :3, 3])
    aligned = (R @ est[:, :3, 3].T).T + t
    ate = np.sqrt(np.mean(np.sum((aligned - gt[:, :3, 3]) ** 2, axis=1)))
    ate_raw = np.sqrt(np.mean(np.sum((est[:, :3, 3] - gt[:, :3, 3]) ** 2, axis=1)))

    length = np.sum(np.linalg.norm(np.diff(gt[:, :3, 3], axis=0), axis=1))
    est_length = np.sum(np.linalg.norm(np.diff(est[:, :3, 3], axis=0), axis=1))
    rpe1_t, rpe1_r = rpe(gt, est, 1)
    rpe10_t, rpe10_r = rpe(gt, est, 10)
    drift_t, drift_r = kitti_drift(gt, est)
    end_err = np.linalg.norm(est[-1, :3, 3] - gt[-1, :3, 3])

    print(f"Frames evaluated : {len(idx)} (frames {idx[0]}..{idx[-1]}, "
          f"{idx[-1] - idx[0] + 1 - len(idx)} skipped)")
    print(f"Path length      : {length:.1f} m ground truth, {est_length:.1f} m estimated "
          f"(scale {est_length / length:.3f})")
    print(f"ATE RMSE (SE3)   : {ate:.2f} m")
    print(f"ATE RMSE (none)  : {ate_raw:.2f} m, without alignment")
    print(f"End-point error  : {end_err:.2f} m ({100 * end_err / length:.2f} % of path)")
    print(f"RPE 1 frame      : {rpe1_t:.3f} m, {rpe1_r:.3f} deg")
    print(f"RPE 10 frames    : {rpe10_t:.3f} m, {rpe10_r:.3f} deg")
    print(f"KITTI drift      : {drift_t:.2f} % translation, {drift_r:.3f} deg/100 m rotation")


if __name__ == "__main__":
    main()
