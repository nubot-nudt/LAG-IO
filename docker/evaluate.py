#!/usr/bin/env python3
"""Score a LAG-IO Body trajectory against the processed GT (evo-style APE, no scale)."""

import argparse
import json
import sys
from pathlib import Path

import numpy as np


def load_gt(path):
    data = np.loadtxt(path, ndmin=2)
    times, first, counts = np.unique(data[:, 0], return_index=True, return_counts=True)
    # Exported GT can repeat a rounded timestamp; average those rows (as plot_trajectory.py does).
    positions = np.add.reduceat(data[:, 1:4], first, axis=0) / counts[:, None]
    return times, positions


def umeyama_se3(source, target):
    mu_s, mu_t = source.mean(0), target.mean(0)
    cov = (target - mu_t).T @ (source - mu_s) / len(source)
    u, _, vt = np.linalg.svd(cov)
    sign = np.eye(3)
    sign[2, 2] = np.sign(np.linalg.det(u @ vt))
    rotation = u @ sign @ vt
    return (rotation @ source.T).T + (mu_t - rotation @ mu_s)


def pad(xy):
    return np.column_stack([xy, np.zeros(len(xy))])


def rmse(error):
    return float(np.sqrt(np.mean(np.sum(error ** 2, axis=1))))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("estimate", type=Path, help="Body_traj.txt from lag_io")
    parser.add_argument("--gt", type=Path, help="gt_tum_*.txt (omit when unavailable)")
    parser.add_argument("--name", default="sequence")
    args = parser.parse_args()

    est = np.loadtxt(args.estimate, ndmin=2)
    if est.shape[0] < 2 or not np.isfinite(est).all():
        print(f"[eval] {args.name}: invalid estimate", file=sys.stderr)
        return 1
    t_est, p_est = est[:, 0], est[:, 1:4]
    result = {
        "sequence": args.name,
        "poses": int(len(t_est)),
        "duration_s": round(float(t_est[-1] - t_est[0]), 2),
        "path_length_m": round(float(np.linalg.norm(np.diff(p_est, axis=0), axis=1).sum()), 2),
        "start_end_gap_m": round(float(np.linalg.norm(p_est[-1] - p_est[0])), 3),
        "start_end_gap_xy_m": round(float(np.linalg.norm(p_est[-1, :2] - p_est[0, :2])), 3),
    }
    if args.gt:
        t_gt, p_gt = load_gt(args.gt)
        common = (t_est >= t_gt[0]) & (t_est <= t_gt[-1])
        est_c = p_est[common]
        ref = np.column_stack([np.interp(t_est[common], t_gt, p_gt[:, k]) for k in range(3)])
        est_o, ref_o = est_c - est_c[0], ref - ref[0]
        aligned = umeyama_se3(est_c, ref)
        gt_len = float(np.linalg.norm(np.diff(ref, axis=0), axis=1).sum())
        result.update({
            "matched_poses": int(common.sum()),
            "gt_path_length_m": round(gt_len, 2),
            "ape3d_rmse_origin_m": round(rmse(est_o - ref_o), 3),
            "apexy_rmse_origin_m": round(rmse((est_o - ref_o)[:, :2]), 3),
            "ape3d_rmse_se3_m": round(rmse(aligned - ref), 3),
            "apexy_rmse_se3_m": round(rmse((aligned - ref)[:, :2]), 3),
            "apexy_rmse_se2_m": round(rmse(umeyama_se3(pad(est_c[:, :2]), pad(ref[:, :2]))[:, :2]
                                           - ref[:, :2]), 3),
            "final_err_xy_origin_m": round(float(np.linalg.norm((est_o - ref_o)[-1, :2])), 3),
            "final_err_xy_pct": round(100 * float(np.linalg.norm((est_o - ref_o)[-1, :2])) / gt_len, 2),
            "z_err_final_m": round(float((est_o - ref_o)[-1, 2]), 3),
        })
    print("[eval] " + json.dumps(result))
    return 0


if __name__ == "__main__":
    sys.exit(main())
