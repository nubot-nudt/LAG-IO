---
venue: IROS
year: 2026
repo: nubot-nudt__LAG-IO
url: https://github.com/nubot-nudt/LAG-IO
commit: eea2679
paper: "LAG-IO: Multi-IMU State Estimation for Legged Robots Using Factor Graphs"
languages: C++, Python
ros: none
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/evaluate.py, docker/make_synthetic.py
base_image: ubuntu:22.04
gpu_required: "no"
data: downloaded authors' Go2 dataset from Google Drive (4 recordings, 299 MB)
demo: runs lag_io on all five paper sequences (Parkinglots, asphalt road, Grass, Construction site, Offroad), scores Body trajectory vs PPK GT (APE RMSE) and plots it; synthetic stationary smoke test without data
run_command: docker build -t osrr/nubot-nudt__lag-io:demo . && docker run --rm --cpus=3 -v <data>:/opt/lag_io/data:ro -v <out>:/out osrr/nubot-nudt__lag-io:demo all
result: success
result_detail: "All 5 sequences run (13-53 s each on 3 CPUs); planar APE RMSE (SE(2)-aligned) Parkinglots 0.87 m, asphalt 0.93 m, construction 0.26 m, offroad 1.17 m vs paper Table II 0.88/0.91/0.24/1.03; Grass loop-closure XY gap 0.047 m vs paper 0.04 m"
fixes: none needed in upstream code; Dockerfile builds only the lag_io target with -j3; run_demo.sh rewrites sequence manifests with absolute paths so outputs go to a mounted dir; own APE evaluator added (repo ships plotting only)
image_size: 1.47 GB
build_minutes: 10
work_minutes: 50
date: "2026-12-16"
---

## Summary

LAG-IO is an offline C++17 factor-graph estimator (GTSAM fixed-lag smoother) for a Unitree Go2 that fuses a body
IMU, four leg-mounted IMUs and joint encoders. It builds cleanly from the vendored GTSAM 4.2 / yaml-cpp / Abseil on
Ubuntu 22.04 and runs on all five sequences of the authors' public dataset. Planar errors after SE(2) alignment
match the paper's Table II to within a few centimetres on three sequences (Offroad 1.17 m vs 1.03 m), and the Grass
loop-closure error matches (0.047 m vs 0.04 m). CPU only, no ROS.

## Repository

- `src/` (~1.9 k lines): `graph/system.cpp` (keyframes, ZUPT factors, leg kinematic relative-position factors),
  `graph/IMUTrack.cpp` (per-IMU preintegration, KDE contact detection), `graph/GraphRunner.cpp` (smoother).
- `config/estimator.yaml` + one manifest per sequence; `scripts/plot_trajectory.py` (plot only, no metrics).
- `ThirdParty/` vendored GTSAM 4.2.0, yaml-cpp 0.7.0, Abseil 20220623.1. No Dockerfile upstream; a CI workflow
  builds on ubuntu-22.04 and runs `lag_io --help`.
- Dataset on Google Drive (link in README): `20250211` (asphalt road), `20250218-1` (Parkinglots), `20250218-2`
  (Grass, no GT), `20250219` (Construction site and Offroad), with processed `gt_tum_*.txt` GT. 299 MB total.

## Steps

1. Read README, CMakeLists, `docs/data-format.md`, `configuration.cpp`: sequence manifest paths are resolved
   relative to the manifest file, absolute paths are allowed, output dir is created automatically.
2. Wrote `Dockerfile` (`ubuntu:22.04`, `build-essential cmake libboost-all-dev python3-numpy python3-matplotlib`),
   building only `--target lag_io` with `-j3` (`JOBS` build arg); non-root `USER lagio`. Build: ~5 min apt (slow
   mirror) + 4 min compile; ~800 deprecation warnings from GTSAM, no errors. Image 1.47 GB.
3. Downloaded the dataset with `gdown` (public folder, `--no-cookies`), 299 MB, all files present.
4. `docker/run_demo.sh`: writes a temp copy of each sequence manifest with absolute data/estimator/output paths,
   runs `lag_io`, then `docker/evaluate.py` and the upstream `plot_trajectory.py --sync --origin --swap-xy`.
   Without the dataset it generates a 20 s stationary synthetic recording (`docker/make_synthetic.py`) and checks
   the estimate stays put (361 keyframes, 0.0 m drift -> PASS).
5. `docker/evaluate.py` (the repo has no metrics code): timestamp-sync to GT (merging duplicate GT timestamps like
   the plot script), APE RMSE 3D/XY origin-aligned (no rotation), SE(3) Umeyama-aligned, and XY SE(2)-aligned;
   path length, final XY error, start-end gap (loop closure for Grass).
6. First metric pass showed origin-only APE much larger than the paper (Parkinglots 12.3 m): the plot shows a
   heading offset/yaw drift (initial yaw is fixed to 0, GT is in its own frame). With SE(2) alignment of the
   planar track the numbers match Table II, so the paper evidently uses an aligned evo APE.
7. All runs with `--cpus=3 -e NVIDIA_VISIBLE_DEVICES=void`; containers `--rm`, none left running.

## Result

```
[demo] === Parkinglots ===
Keyframes with contact: 12823; inertial-only keyframes: 1334
LAG-IO finished in 52.421 s
[eval] {"sequence": "Parkinglots", "poses": 14158, "duration_s": 347.0, "path_length_m": 397.94, "gt_path_length_m": 396.09, "ape3d_rmse_origin_m": 12.285, "ape3d_rmse_se3_m": 1.054, "apexy_rmse_se2_m": 0.872, "final_err_xy_pct": 1.89, ...}
[eval] {"sequence": "asphalt road", ... "ape3d_rmse_se3_m": 1.052, "apexy_rmse_se2_m": 0.932, ...}
[eval] {"sequence": "Grass", "poses": 4082, "duration_s": 93.0, "path_length_m": 71.8, "start_end_gap_m": 0.77, "start_end_gap_xy_m": 0.047}
[eval] {"sequence": "Construction site", ... "ape3d_rmse_se3_m": 0.258, "apexy_rmse_se2_m": 0.257, ...}
[eval] {"sequence": "Offroad", ... "ape3d_rmse_se3_m": 1.267, "apexy_rmse_se2_m": 1.173, "z_err_final_m": -2.037}
[demo] RESULT: PASS
```

| Sequence | Planar APE (ours, SE(2)-aligned) | Paper Table II (LAG-IO) | 3D APE (ours, SE(3)-aligned) | Paper Table I |
|---|---|---|---|---|
| Parking lots | 0.87 m | 0.88 m | 1.05 m | 2.80 m |
| Asphalt road | 0.93 m | 0.91 m | 1.05 m | 1.93 m |
| Construction site | 0.26 m | 0.24 m | 0.26 m | 0.34 m |
| Offroad | 1.17 m | 1.03 m | 1.27 m | 1.23 m |
| Grass (loop gap XY) | 0.047 m | 0.04 m | - | - |

Estimated path lengths agree with GT within 0.5-1 % (e.g. 397.9 m vs 396.1 m). Runtime 13-53 s per sequence on
3 CPU cores (faster than real time). The run is deterministic (two runs gave identical numbers).

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/nubot-nudt__LAG-IO.git
cd nubot-nudt__LAG-IO
docker build -t osrr/nubot-nudt__lag-io:demo .
docker run --rm osrr/nubot-nudt__lag-io:demo            # synthetic smoke test only
# download the dataset folder linked in README.md (e.g. pip install gdown; gdown --folder <url> -O <data>/)
# so that <data>/20250218-1/gins/... exists, then:
mkdir -p <out> && chmod 777 <out>
docker run --rm --cpus=3 -v <data>:/opt/lag_io/data:ro -v <out>:/out osrr/nubot-nudt__lag-io:demo all
# or a single sequence: ... osrr/nubot-nudt__lag-io:demo "Construction site"
```

Outputs in `<out>/<sequence>/`: `*_traj.txt`, `*_imuerror.txt`, `estimator.yaml`, `trajectory.png`.

## Limitations / notes

- The paper does not state its evo alignment; the SE(2)-aligned planar APE reproduces Table II, but our
  SE(3)-aligned 3D APE is lower than Table I for Parkinglots/asphalt (1.05 vs 2.80/1.93 m), so Table I probably uses
  a different alignment (e.g. origin plus yaw, which keeps vertical drift). Origin-only (no rotation) APE is much
  larger (12.3 / 4.6 / 2.2 / 2.2 m) because of the initial-heading offset and yaw drift.
- RPE (%) and attitude RMSE (Tables I and III) were not recomputed; baselines (LegOdom, Foot-INS, DogLegs) are not
  in the repo.
- Output files written into a mounted dir belong to uid 1000 (container user `lagio`).

## Reviewer note (main session, 2026-12-16)

Kept as success. The upstream estimator ran unmodified on the authors' public dataset (all 5 sequences, deterministic). With SE(2) alignment, the planar APE RMSE matches paper Table II to within about 0.1 m (0.87/0.93/0.26/1.17 against 0.88/0.91/0.24/1.03 m). The grass loop-closure gap also matches (0.047 against 0.04 m).
Caveats:
- The repo has no evaluation code. The metric script is ours (standard APE), and the paper does not state its alignment, so SE(2) was chosen as the one that reproduces Table II.
- Table I 3D errors do not match for Parkinglots and asphalt (ours lower), which points to a different alignment in the paper.
- RPE, the attitude table and the baselines were not reproduced.
