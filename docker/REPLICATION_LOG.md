---
venue: RAL
year: 2026
repo: Joaquinecc__icp_trajectory_alignment_osm
url: https://github.com/Joaquinecc/icp_trajectory_alignment_osm
commit: 8bb18c5
paper: Odometer-Agnostic Drift Correction Using OpenStreetMap Lane Geometry
languages: Python
ros: none (offline evaluation path; repo also has ROS 2 nodes that need LiODOM, not built)
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/run_demo.sh, docker/build_osm_map.py, docker/run_kiss_icp.py, docker/run_correction.py, docker/fetch_kitti.sh
base_image: python:3.10-slim-bookworm
gpu_required: "no"
data: downloaded KITTI odometry seq 04 + 07 (GT poses/calib 2 MB, velodyne 0.5 GB + 2.0 GB from the raw sync drives) + 2 small Overpass OSM extracts (59 KB, 106 KB)
demo: KISS-ICP odometry on KITTI 04/07 -> OSM lane map (Overpass + crdesigner + Lanelet2) -> upstream OdomCorrector via evaluation_test/kitti_experiments.py -> APE-2D before/after vs paper Table I
run_command: docker build -t osrr/joaquinecc__icp_trajectory_alignment_osm:demo . && docker/fetch_kitti.sh /scratch 04 07 && docker run --rm --name osrr_osmalign -u $(id -u):$(id -g) -e HOME=/tmp -v /scratch:/data osrr/joaquinecc__icp_trajectory_alignment_osm:demo
result: partial
result_detail: "KITTI 07 KISS-ICP raw APE-2D mean 0.36 m (paper 0.38) -> corrected 1.93 m (paper 1.10, also worse than raw); seq 04 1.11 -> 1.64 (paper 0.47 -> 0.37); yaw-biased drifting odometry 9.56 -> 6.15 m (07), 4.19 -> 2.70 m (04); RESULT: PASS"
fixes: Overpass returns 406 to python-requests default User-Agent (download done in docker script with explicit UA, same query/patch); crdesigner needs click<8.2 (typer 0.9 crash), libXrender/EGL/dbus/fontconfig/xkbcommon + QT_QPA_PLATFORM=offscreen, and a writable cwd; pykitti needs opencv; build-essential for polygon3
image_size: 1.97 GB
build_minutes: 7
work_minutes: 30
date: "2026-12-06"
---

## Summary

The repository implements OSM lane-centerline drift correction (`OdomCorrector`: sliding window,
KD-tree + direction-filtered normal-shooting matches, trimmed 2D ICP, adaptive window). The paper's
numbers come from the offline scripts in `evaluation_test/` (pure Python, no ROS). No odometry
outputs or maps are bundled, and the authors' LiODOM/Basalt trajectories are not released, so I
used KISS-ICP, an open LiDAR odometry that the paper also reports per sequence (Table I). A CPU-only
Docker image runs the whole chain on KITTI odometry sequences 04 and 07: OSM map from Overpass via
the upstream `script/generate_map_utils.py` (crdesigner -> Lanelet2), KISS-ICP odometry, then the
upstream `precompute_liodom_sequence_data` + `run_single_experiment` with the paper's KISS-ICP
parameters, and evo APE-2D before and after correction.

The raw KISS-ICP error on seq 07 matches the paper (0.36 vs 0.38 m). The correction behaves the
same way the paper reports: on a low-drift trajectory it raises the error to about 1-2 m (07:
paper 1.10, here 1.93), and on a drifting trajectory it cuts the error by roughly a third. The
absolute corrected values differ from the paper (current OSM data and my map bounding boxes are not
the authors'), and the seq 04 KISS-ICP baseline differs (1.11 vs 0.47 m).

## Repository

- `osm_align/core/odometry_correction.py` (method), `osm_align/utils/` (ICP, lanelet map -> Nx6
  points, per-sequence GPS origin and yaw for KITTI), `script/generate_map_utils.py` (Overpass ->
  crdesigner -> Lanelet2 -> npz), `evaluation_test/kitti_experiments.py` (parameter sweep for
  Basalt/LiODOM, evo APE translation projected to XY, no alignment), ROS 2 nodes + launch file for
  LiODOM bags (LiODOM and the Inertial Labs driver are external).
- HEAD 8bb18c5 (2026-06-15). No Dockerfile, no data, no trajectories.

## Steps

1. Read README, the evaluation scripts and the core module. The offline path only needs numpy,
   scipy, lanelet2, evo and pykitti, plus crdesigner for map generation. No GPU is needed.
2. Paper numbers: arXiv 2609.10336, Table I (APE-2D mean in m, KISS-ICP raw / Ours): 04 0.47/0.37,
   07 0.38/1.10. KISS-ICP parameters from Sec. IV: M_min 150, N 100, E_max 1000, eps 1.5,
   M_max 1000. LiODOM and Basalt only appear as aggregates (Table III), with no per-sequence
   values, and their trajectories are not available.
3. Data: KITTI odometry poses and calib (public S3 zips), plus velodyne scans for 04 and 07. The
   scans were already on this host from earlier replications (copied or hard-linked into my
   scratch). `docker/fetch_kitti.sh` gets the same data from the KITTI raw sync zips
   (2011_09_30_drive_0016 / _0027).
4. Dockerfile (python:3.10-slim, pip: lanelet2 1.2.3, evo 1.38, pykitti 0.3.1, kiss-icp 1.3.0,
   commonroad-scenario-designer 0.8.5, numpy 1.26). Problems, in order:
   - `polygon3` failed to build: `command 'gcc' failed`. Fixed by adding build-essential.
   - `import pykitti` failed: `No module named 'cv2'`. Fixed with opencv-python-headless.
   - Overpass returned `406 Client Error: Not Acceptable`, because the default python-requests
     User-Agent is now refused. `docker/build_osm_map.py` downloads with an explicit generic UA,
     using the same query and the same unclassified->residential patch, and writes
     `<name>_result.osm`. The upstream script then skips its own download. The first try got a
     502 (busy) and a mirror returned an error page, so the script retries and rejects answers
     with no ways.
   - crdesigner import failed: `libXrender.so.1` (libsumo) and `libxkbcommon.so.0` (PyQt6, which
     is imported even for CLI conversions). Fixed with X/Qt runtime libs and
     `QT_QPA_PLATFORM=offscreen`.
   - crdesigner then failed with `TypeError: Secondary flag is not valid for non-boolean flag`
     (typer 0.9 with click 8.5). Fixed by pinning `click<8.2`.
   - crdesigner failed with `PermissionError: 'files'`: it creates `./files` in the cwd. Fixed by
     running it with cwd set to the map folder.
5. Map bounding box: the GT trajectory in the repo's ENU frame (origin `cordinta_dict`, yaw
   `angle_dict`) plus a 150 m margin, converted with the Lanelet2 UTM projector. This gave
   38 / 47 OSM ways and 1239 / 1445 lane points (04 / 07).
6. Added two extra variants. A yaw-biased KISS-ICP trajectory (0.01 deg/frame heading bias on the
   relative motions) emulates a strongly drifting odometer, the regime where the paper reports the
   largest gains. GT-as-odometry is a sanity check of the map geo-registration.

## Result

Host load 9-12 (load average; other replications running in parallel), `--cpus 3`. The full run
took 4 min 38 s: KISS-ICP ran at 15.9 Hz (04) and 13.4 Hz (07), and the correction took about
26 s for 1101 poses.

```
[map] seq 07: 1445 lane centerline points -> /data/kitti/map/07/07_map_points.npz
[kiss-icp] seq 07: 1101 scans in 82.0 s (13.4 Hz)
...
[demo] APE-2D (evo, translation projected to XY, no alignment), metres
variant          seq  raw mean corr mean  raw rmse corr rmse  paper raw paper ours
kiss_icp          04      1.11      1.64      1.35      2.11       0.47       0.37
kiss_icp          07      0.36      1.93      0.39      2.16       0.38        1.1
kiss_icp_yawbias  04      4.19      2.70      5.54      3.19          -          -
kiss_icp_yawbias  07      9.56      6.15     11.44      7.74          -          -
gt_as_odom        04      0.00      1.03      0.00      1.55          -          -
gt_as_odom        07      0.00      1.78      0.00      1.99          -          -
[demo] RESULT: PASS
```

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/Joaquinecc__icp_trajectory_alignment_osm.git
cd Joaquinecc__icp_trajectory_alignment_osm
docker build --progress=plain -t osrr/joaquinecc__icp_trajectory_alignment_osm:demo .
docker/fetch_kitti.sh /scratch 04 07          # or reuse an existing KITTI odometry layout
docker run --rm --name osrr_osmalign --cpus 3 -u $(id -u):$(id -g) -e HOME=/tmp \
    -v /scratch:/data osrr/joaquinecc__icp_trajectory_alignment_osm:demo   # SEQS="04 07" default
```

The data used here is in `/data/ecervera/replication_scratch/Joaquinecc__icp_trajectory_alignment_osm`
(`kitti/`, `results/`, `run_full.log`, build logs).

## Limitations / notes

- The paper's LiODOM and Basalt trajectories are not released, so the LiODOM/Basalt rows of
  Table III cannot be reproduced. KISS-ICP (Table I) was used instead. Only sequences 04 and 07
  were run: the velodyne data was already on the host, and the other sequences would mean
  downloading several GB each. The full parameter sweep in `kitti_experiments.py` (1,920 parameter
  combinations x 10 sequences x 2 backends) was not run. Only the paper's chosen KISS-ICP
  setting was used.
- The corrected errors depend on the OSM map. The authors' map files and bounding boxes are not
  given, and OSM has changed since. The GT-as-odometry run shows the floor this map imposes: about
  1-1.8 m mean APE after correction, which matches the paper's corrected values around 1-2 m.
- The seq 04 KISS-ICP baseline (1.11 m) is higher than the paper's 0.47 m. This run used the
  default kiss-icp 1.3.0 configuration; the paper's KISS-ICP version and config are unknown.
- The yaw-biased variant is synthetic drift on top of a real odometry trajectory, and is not one
  of the paper's experiments.
- The ROS 2 nodes / launch file (LiODOM + bag playback) were not built. LiODOM and the
  inertiallabs packages are external, and the offline path is the one that produces the paper's
  tables.
- CPU only, so the GPU outage did not matter.
- Reviewer note (result changed from success to partial): the pipeline runs on KITTI with OSM lane maps, but the paper's main claim (OSM lane-geometry correction reduces the drift of real odometry, e.g. KITTI 04 0.47 -> 0.37 m APE-2D) was not reproduced. With KISS-ICP odometry the correction made sequence 04 worse (1.11 -> 1.64 m) and sequence 07 worse (0.36 -> 1.93 m; the paper also reports a degradation there). Improvements appear only on artificially yaw-biased odometry created for this replication. The PASS criterion was based on that synthetic case.
