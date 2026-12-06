# CLAUDE.md

## What this is

`osm_align` (repo `icp_trajectory_alignment_osm`): code for the RAL 2026 paper "Odometer-Agnostic
Drift Correction Using OpenStreetMap Lane Geometry" (Caballero, Garcia-Fidalgo, Ortiz, Ralli;
arXiv 2609.10336). Any odometry trajectory is corrected online by aligning a sliding window of
recent poses (2D) to OpenStreetMap lane centerlines with a trimmed ICP; the accumulated 2D rigid
correction is applied to every new pose. No dense prior map is needed.

## Layout / architecture

- `osm_align/core/odometry_correction.py` — `OdomCorrector`: the whole method, dataset-agnostic.
  `apply(pose4x4) -> (corrected_pose, message)`. Sliding window (`min_segment_size`..
  `max_segment_size`), KD-tree lane candidate query (`knn_neighbors`), tangent direction filter
  (dot >= 0.95), normal-shooting projection onto the lane segment, match cache, trimmed ICP
  (`utils.solve_trimmed_icp_2d`, `trimming_ratio`), accept if error < `icp_error_threshold`,
  reset after `max_error_consecutive` failures.
- `osm_align/utils/utils.py` — ICP/Kabsch 2D, `lanelet_points_and_neighbour` (lanelet2 map ->
  Nx6 array: point, next point, unit tangent; 3 m thinning), `get_map_points` (re-origin a map
  npz to a sequence's GPS origin via lanelet2 UTM projector), Basalt CSV reader.
- `osm_align/utils/kitti_utils.py` — per-sequence GPS origin (`cordinta_dict`) and initial yaw
  (`angle_dict`) for KITTI odometry 00-10 (no 03) and KITTI-360.
- `script/generate_map_utils.py` — Overpass query (highway ways) -> patch `unclassified` ->
  `crdesigner osmcr` (CommonRoad) -> `crdesigner crlanelet2` -> lanelet2 -> `<name>_map_points.npz`
  (origin = bbox south-west corner).
- `evaluation_test/kitti_experiments.py` / `kitti_360_experiments.py` — offline parameter sweeps
  used for the paper tables (Basalt CSV / LiODOM KITTI-format poses, evo APE translation projected
  to XY, no alignment). `utils_exp.py` = evo APE + writers.
- `osm_align/nodes/*`, `launch/liodom_velodyne.launch.py` — ROS 2 nodes (lane correction,
  odom->GPS, ENU correction) that run with LiODOM and a bag; LiODOM and the Inertial Labs driver
  are external and not included.

No odometry trajectories or maps are bundled; the paper's LiODOM/Basalt outputs are not released.

## Build / run (native)

```bash
pip install numpy scipy lanelet2 evo pykitti opencv-python-headless commonroad-scenario-designer
python script/generate_map_utils.py --name 07 --folder_output <kitti>/map/07 --bbox S W N E
python evaluation_test/kitti_experiments.py ...   # full grid sweep, very long
colcon build --packages-select osm_align          # ROS 2 nodes (not needed offline)
```

## Docker (replication)

`Dockerfile` (python:3.10-slim, CPU only, no ROS) + `docker/`:

- `docker/fetch_kitti.sh <dest> 04 07` — public KITTI odometry poses/calib + raw sync drives
  (velodyne only) arranged as `<dest>/kitti/sequences/<SEQ>/velodyne`.
- `docker/build_osm_map.py` — bbox from the GT trajectory (+150 m) -> upstream
  `generate_map_utils.py` -> `<kitti>/map/<SEQ>/<SEQ>_map_points.npz` (one Overpass request).
- `docker/run_kiss_icp.py` — KISS-ICP (open LiDAR odometry, paper Table I backend) -> KITTI
  format velodyne poses; also writes a yaw-rate-biased variant to emulate a strongly drifting
  odometer, and the GT trajectory itself (`gt_as_odom`, a map geo-registration sanity check).
- `docker/run_correction.py` — upstream `kitti_experiments.precompute_liodom_sequence_data` +
  `run_single_experiment` with the paper's KISS-ICP parameters (150/100/1000/1.5/1000); prints a
  raw vs corrected APE-2D table with paper Table I values and `[demo] RESULT: PASS|FAIL`.
- `docker/run_demo.sh` — default CMD; env `SEQS` (default `04 07`), `BIAS`.
- Rot fixed in the image: Overpass returns 406 to the default python-requests User-Agent (download
  done in `build_osm_map.py` with an explicit UA, same query/patch); crdesigner needs `click<8.2`,
  X/Qt runtime libs and `QT_QPA_PLATFORM=offscreen`, and writes `./files` in the cwd.

```bash
docker build --progress=plain -t osrr/joaquinecc__icp_trajectory_alignment_osm:demo .
docker/fetch_kitti.sh /scratch 04 07
docker run --rm --name osrr_osmalign -u $(id -u):$(id -g) -e HOME=/tmp -v /scratch:/data \
    osrr/joaquinecc__icp_trajectory_alignment_osm:demo
```
