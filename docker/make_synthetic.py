#!/usr/bin/env python3
"""Write a short stationary synthetic recording in the LAG-IO binary format (smoke test only)."""

import argparse
from pathlib import Path

import numpy as np

GRAVITY = 9.782940329221166


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("outdir", type=Path)
    parser.add_argument("--seconds", type=float, default=20.0)
    parser.add_argument("--rate", type=int, default=200)
    parser.add_argument("--start", type=float, default=1000.0)
    args = parser.parse_args()
    rng = np.random.default_rng(0)
    n = int(args.seconds * args.rate) + 1
    t = args.start + np.arange(n) / args.rate

    def imu():
        rows = np.zeros((n, 7))
        rows[:, 0] = t
        rows[:, 1:4] = rng.normal(0.0, 1e-3, (n, 3))
        rows[:, 4:7] = rng.normal(0.0, 1e-2, (n, 3)) + [0.0, 0.0, -GRAVITY]
        return rows

    for leg in ("FL", "FR", "RL", "RR"):
        (args.outdir / leg).mkdir(parents=True, exist_ok=True)
        imu().astype("<f8").tofile(args.outdir / leg / "Mean_imu_synced_align.bin")
    (args.outdir / "gins").mkdir(parents=True, exist_ok=True)
    imu().astype("<f8").tofile(args.outdir / "gins" / "body_imu.bin")
    robot = np.zeros((n, 29))
    robot[:, 0] = t
    robot[:, 1:13] = np.tile([0.0, 0.8, -1.5], 4)  # Go2 standing pose
    robot[:, 25:29] = 40.0
    (args.outdir / "robot").mkdir(parents=True, exist_ok=True)
    robot.astype("<f8").tofile(args.outdir / "robot" / "go2_sensor_synced_align.bin")


if __name__ == "__main__":
    main()
